#pragma once
// =============================================================================
// 包围框表示规范化（离散表示问题，必须在进入 EKF / 因子图之前解决）
//
// 检测器（KITTI PointPillars / CenterPoint）偶尔会把同一辆车的 length/width
// 互换，同时把 yaw 旋转约 90°。几何上 (l,w,yaw) 与 (w,l,yaw±90°) 描述完全
// 相同的有向矩形；但如果把这种"等价但表示不同"的框直接喂给 EKF 的连续状态
// 更新，yaw 残差会瞬间出现 ±90° 的阶跃，尺寸残差也同时跳变，滤波器要么拒绝
// 观测、要么被拉偏，于是框突然旋转、长宽倒置闪一下。
//
// 本模块用上一帧 EKF 后验的 [l, w, yaw] 及其协方差，对 4 种等价表示：
//   (l, w, yaw), (l, w, yaw+180°), (w, l, yaw+90°), (w, l, yaw-90°)
// 计算马氏距离，选与历史预测最一致的一种。yaw 按最短弧处理周期性；180° 的
// 前后方向歧义作为独立候选，避免车头/车尾定义差异造成 180° 跳变。
//
// 输出直接写回 LidarSLAMObject 的 optimize_t[2] / measure_lwh /
// pose_inLidar[2] / rotation_zyx[0]，保证 EKF 观测、B_obs、可视化和后端
// Object Observation Factor 看到的是【同一个规范化后的框】。
//
// 设计原则：这是离散选择，不交给 GN/LM 去求解连续优化里的 90° 翻转。
// =============================================================================
#include <ekf_object.h>
#include <structs.h>
#include <Eigen/Core>
#include <Eigen/Dense>
#include <cmath>
#include <algorithm>

namespace bbox_norm {

struct Config {
  bool   enable = true;
  double dim_obs_sigma = 0.25;      // m，尺寸观测标准差（构造马氏距离的 R）
  double yaw_obs_sigma = 0.20;      // rad，yaw 观测标准差
  double mahalanobis_gate = 40.0;   // 3 自由度卡方门限；所有候选都超门限则不改
  double ambiguous_margin = 1.0;    // 次优-最优差小于此值时保持更简单的原始表示
  bool   allow_180_flip = true;     // 是否把 180° 前后歧义纳入候选
};

namespace detail {
  inline double Wrap(double a) { return limot_ekf::WrapPi(a); }

  // r = [l_c - l_pred, w_c - w_pred, wrap(yaw_c - yaw_pred)]
  inline double Mahalanobis(const Eigen::Matrix<double, 3, 3>& Sinv,
                            double l, double w, double yaw,
                            const limot_ekf::ObjectEKF& ekf) {
    Eigen::Matrix<double, 3, 1> r;
    r << l - ekf.x[limot_ekf::ObjectEKF::L],
         w - ekf.x[limot_ekf::ObjectEKF::W],
         Wrap(yaw - ekf.x[limot_ekf::ObjectEKF::YAW]);
    return static_cast<double>(r.transpose() * Sinv * r);
  }
}

// 用 EKF 预测/后验状态规范化一个关联成功的检测框。
// 返回 true 表示实际改写了框表示。
inline bool NormalizeWithEKF(const limot_ekf::ObjectEKF& ekf,
                             const Config& cfg,
                             LidarSLAMObject& ob) {
  ob.bbox_norm_applied = false;
  ob.bbox_norm_swap = 0;
  ob.bbox_norm_flip = 0;
  if (!cfg.enable || !ekf.initialized || ob.measure_lwh.size() < 3 ||
      ob.optimize_t.size() < 6)
    return false;

  const double l_raw = static_cast<double>(ob.measure_lwh[0]);
  const double w_raw = static_cast<double>(ob.measure_lwh[1]);
  const double h_raw = static_cast<double>(ob.measure_lwh[2]);
  const double yaw_raw = static_cast<double>(ob.optimize_t[2]);
  if (!(l_raw > 0.1) || !(w_raw > 0.1) || !(h_raw > 0.1))
    return false;

  // S = P([l,w,yaw]) + R。协方差用 EKF 后验，越确定越倾向于坚持历史表示。
  const int idx[3] = { limot_ekf::ObjectEKF::L,
                       limot_ekf::ObjectEKF::W,
                       limot_ekf::ObjectEKF::YAW };
  Eigen::Matrix<double, 3, 3> S = Eigen::Matrix<double, 3, 3>::Zero();
  for (int i = 0; i < 3; ++i)
    for (int j = 0; j < 3; ++j)
      S(i, j) = ekf.P(idx[i], idx[j]);
  S(0, 0) += cfg.dim_obs_sigma * cfg.dim_obs_sigma;
  S(1, 1) += cfg.dim_obs_sigma * cfg.dim_obs_sigma;
  S(2, 2) += cfg.yaw_obs_sigma * cfg.yaw_obs_sigma;
  // 防止协方差奇异 / 数值异常
  for (int i = 0; i < 3; ++i)
    if (!(S(i, i) > 1e-9)) S(i, i) = 1e-3;
  Eigen::Matrix<double, 3, 3> Sinv = S.inverse();

  struct Candidate { int swap; int flip; double l, w, yaw, d; };
  Candidate cand[4];
  int nc = 0;
  for (int swap = 0; swap <= 1; ++swap) {
    const double l = swap ? w_raw : l_raw;
    const double w = swap ? l_raw : w_raw;
    // yaw±90° 两种；+180° 相当于另一种 +90° 再翻 180°，合起来覆盖 4 个等价表示
    for (int flip = 0; flip <= (cfg.allow_180_flip ? 1 : 0); ++flip) {
      if (swap == 0 && flip == 0) {
        cand[nc++] = Candidate{0, 0, l, w, yaw_raw,
                               detail::Mahalanobis(Sinv, l, w, yaw_raw, ekf)};
        continue;
      }
      double yaw = yaw_raw;
      if (swap) yaw += M_PI * 0.5;
      if (flip) yaw += M_PI;
      yaw = detail::Wrap(yaw);
      cand[nc++] = Candidate{swap, flip, l, w, yaw,
                             detail::Mahalanobis(Sinv, l, w, yaw, ekf)};
    }
  }

  int best = 0;
  for (int i = 1; i < nc; ++i)
    if (cand[i].d < cand[best].d) best = i;

  // 所有候选都远离历史：说明是误关联或目标机动过猛，不冒险改表示。
  if (cand[best].d > cfg.mahalanobis_gate) return false;

  // 距离差很小的时间点（例如目标近似正方形 l≈w）不要来回换表示，避免引入
  // 新的离散抖动；此时保持 swap=0/flip=0 的原始表示。
  for (int i = 0; i < nc; ++i) {
    if (i == best) continue;
    if (cand[i].swap == 0 && cand[i].flip == 0 &&
        cand[i].d - cand[best].d < cfg.ambiguous_margin) {
      best = i;
      break;
    }
  }

  const Candidate& sel = cand[best];
  const bool changed_swap = (sel.swap != 0);
  const bool changed_yaw  = (std::fabs(detail::Wrap(sel.yaw - yaw_raw)) > 1e-6);
  const bool changed_dim  = (std::fabs(sel.l - l_raw) > 1e-6 ||
                             std::fabs(sel.w - w_raw) > 1e-6);

  // 以旧 map 系 yaw 与 lidar 系 yaw 之差反推当前 ego 航向，保证改完 map 系
  // yaw 后，pose_inLidar 仍是同一时间戳、同一坐标系下的正确相对朝向。
  const double ego_yaw = detail::Wrap(
      static_cast<double>(ob.optimize_t[2]) - static_cast<double>(ob.pose_inLidar[2]));

  ob.measure_lwh[0] = static_cast<float>(sel.l);
  ob.measure_lwh[1] = static_cast<float>(sel.w);
  ob.measure_lwh[2] = static_cast<float>(h_raw);
  ob.optimize_t[2]  = static_cast<float>(sel.yaw);
  ob.pose_inLidar[2] = static_cast<float>(detail::Wrap(sel.yaw - ego_yaw));
  ob.rotation_zyx[0] = ob.pose_inLidar[2];

  ob.bbox_norm_applied = (changed_swap || changed_yaw || changed_dim);
  ob.bbox_norm_swap = sel.swap;
  ob.bbox_norm_flip = sel.flip;
  ob.bbox_norm_yaw = static_cast<float>(sel.yaw);
  ob.bbox_norm_lwh = { static_cast<float>(sel.l), static_cast<float>(sel.w),
                       static_cast<float>(h_raw) };
  return ob.bbox_norm_applied;
}

}  // namespace bbox_norm
