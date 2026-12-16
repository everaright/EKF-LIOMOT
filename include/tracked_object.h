#pragma once
#include <structs.h>
#include <curve_fit_gtsam.h>
#include <ekf_object.h>
#include <bbox_normalization.h>
#include <successive_shortest_path.h>
#include <utility>
#include <cmath>
#include <algorithm>
void DataAssociationBySSP(std::vector<std::vector<double>> _matrix, std::vector<int>& _order, std::vector<int>& _reverse_order) {
  std::unordered_map<int, int> direct_assignment;
  std::unordered_map<int, int> reverse_assignment;
  assignment_problem::MaximizeLinearAssignment(_matrix, &direct_assignment, &reverse_assignment);
  for (int i = 0; i < _order.size(); i++) {
    if (direct_assignment.find(i) != direct_assignment.end())
      _order[i] = direct_assignment[i];
  }
  for (int i = 0; i < _reverse_order.size(); i++) {
    if (reverse_assignment.find(i) != reverse_assignment.end())
      _reverse_order[i] = reverse_assignment[i];
  }
}

// 统一的框帮助函数：map 系 [x,y,z,yaw,l,w,h]
namespace bbox_util {
  inline std::vector<float> MakeBox(const std::vector<float>& optimize_t,
                                    const std::vector<float>& lwh) {
    std::vector<float> b(7, 0.0f);
    if (optimize_t.size() >= 6 && lwh.size() >= 3) {
      b[0] = optimize_t[3]; b[1] = optimize_t[4]; b[2] = optimize_t[5];
      b[3] = optimize_t[2];
      b[4] = lwh[0]; b[5] = lwh[1]; b[6] = lwh[2];
    }
    return b;
  }
  inline std::vector<float> MakeBox(const limot_ekf::ObjectEKF& ekf) {
    std::vector<float> b(7, 0.0f);
    Eigen::Vector3d p, v, a, lwh;
    double yaw = 0.0, yr = 0.0;
    ekf.GetState(p, v, a, yaw, yr, lwh);
    b[0] = static_cast<float>(p[0]); b[1] = static_cast<float>(p[1]); b[2] = static_cast<float>(p[2]);
    b[3] = static_cast<float>(yaw);
    b[4] = static_cast<float>(lwh[0]); b[5] = static_cast<float>(lwh[1]); b[6] = static_cast<float>(lwh[2]);
    return b;
  }
  inline bool Valid(const std::vector<float>& b) {
    return b.size() >= 7 && b[4] > 0.2f && b[5] > 0.2f && b[6] > 0.2f;
  }
  inline float CenterDist(const std::vector<float>& a, const std::vector<float>& b) {
    float dx = a[0]-b[0], dy = a[1]-b[1], dz = a[2]-b[2];
    return std::sqrt(dx*dx + dy*dy + dz*dz);
  }
  inline bool Inside2D(const std::vector<float>& box, float px, float py) {
    float dx = px - box[0], dy = py - box[1];
    float c = std::cos(box[3]), s = std::sin(box[3]);
    float lx =  c*dx + s*dy;   // 沿车长方向
    float ly = -s*dx + c*dy;   // 沿车宽方向
    return std::fabs(lx) <= 0.5f*box[4] && std::fabs(ly) <= 0.5f*box[5];
  }
  // 两个有向框在 x-y 平面的 IoU（网格采样近似）。yaw 相近时足够用作一致性判据。
  inline float IoU2D(const std::vector<float>& a, const std::vector<float>& b) {
    if (!Valid(a) || !Valid(b)) return 0.0f;
    float rad = 0.6f * std::max(std::max(a[4], a[5]), std::max(b[4], b[5]));
    float minx = std::min(a[0], b[0]) - rad, maxx = std::max(a[0], b[0]) + rad;
    float miny = std::min(a[1], b[1]) - rad, maxy = std::max(a[1], b[1]) + rad;
    const int G = 7;
    int na = 0, nb = 0, both = 0;
    for (int i = 0; i < G; ++i) {
      for (int j = 0; j < G; ++j) {
        float px = minx + (maxx-minx)*(i+0.5f)/G;
        float py = miny + (maxy-miny)*(j+0.5f)/G;
        bool ia = Inside2D(a, px, py), ib = Inside2D(b, px, py);
        if (ia) ++na;
        if (ib) ++nb;
        if (ia && ib) ++both;
      }
    }
    int uni = na + nb - both;
    return uni > 0 ? static_cast<float>(both) / static_cast<float>(uni) : 0.0f;
  }

  inline float WrapAngle(float a) {
    while (a > static_cast<float>(M_PI)) a -= 2.0f * static_cast<float>(M_PI);
    while (a < -static_cast<float>(M_PI)) a += 2.0f * static_cast<float>(M_PI);
    return a;
  }

  // Evaluate equivalent box parameterizations before association. The same rectangle
  // can be represented by (l,w,yaw), (l,w,yaw+pi), or (w,l,yaw +/- pi/2).
  inline float AssociationScore(const std::vector<float>& pred,
                                const std::vector<float>& obs,
                                int missed) {
    if (!Valid(pred) || !Valid(obs)) return 0.0f;

    const float dx = pred[0] - obs[0];
    const float dy = pred[1] - obs[1];
    const float dz = pred[2] - obs[2];
    const float dist = std::sqrt(dx*dx + dy*dy + 0.25f*dz*dz);
    const float max_dim = std::max(std::max(pred[4], pred[5]),
                                   std::max(obs[4], obs[5]));
    const float dist_gate = std::min(6.0f, std::max(2.0f, 0.65f * max_dim)
                                           + 0.35f * std::min(missed, 6));
    if (dist > dist_gate) return 0.0f;

    std::vector<float> aligned = obs;
    float best_yaw = 1e6f;
    float best_dim = 1e6f;
    float best_cost = 1e6f;
    for (int sw = 0; sw <= 1; ++sw) {
      for (int flip = 0; flip <= 1; ++flip) {
        std::vector<float> c = obs;
        if (sw) { std::swap(c[4], c[5]); c[3] += 0.5f * static_cast<float>(M_PI); }
        if (flip) c[3] += static_cast<float>(M_PI);
        c[3] = WrapAngle(c[3]);
        const float yd = std::fabs(WrapAngle(c[3] - pred[3]));
        const float de = std::fabs(std::log(std::max(0.1f, c[4]) / std::max(0.1f, pred[4])))
                       + std::fabs(std::log(std::max(0.1f, c[5]) / std::max(0.1f, pred[5])));
        const float cost = yd / 0.85f + 0.65f * de;
        if (cost < best_cost) {
          best_cost = cost; best_yaw = yd; best_dim = de; aligned = c;
        }
      }
    }

    // Reject implausible shape/orientation matches even if their centers are close.
    if (best_dim > 1.25f) return 0.0f;
    const float iou = IoU2D(pred, aligned);
    if (best_yaw > 1.15f && iou < 0.03f) return 0.0f;
    if (iou < 0.005f && dist > 0.45f * dist_gate) return 0.0f;

    const float nd = dist / std::max(0.1f, dist_gate);
    const float ny = best_yaw / 0.85f;
    const float ns = best_dim / 0.75f;
    const float score = std::exp(-0.5f * nd * nd)
                      * std::exp(-0.5f * ny * ny)
                      * std::exp(-0.5f * ns * ns)
                      * (0.35f + 0.65f * iou);
    return score >= 0.035f ? score : 0.0f;
  }
}

class TrackedObstacle {
private:
  std::vector<double> track_time;

  CurveFit x_t_fit;   // 原始三次拟合保留（开关关闭时使用）
  CurveFit y_t_fit;
  int kk;

public:
  // 改进：EKF 状态估计器（与曲线拟合并存，通过 use_ekf 切换）
  limot_ekf::ObjectEKF ekf;
  limot_ekf::EKFConfig ekf_cfg;
  bool use_ekf = true;
  bool use_union_filter = true;
  double last_predict_frame = -1.0;

  // ---- 稳定性状态 ----
  // 框一致性滞回：避免 B_pred/B_obs 并集 与 B_post 在门限附近逐帧硬切换
  // （切换 -> CropBox 区域跳 -> 被滤点集跳 -> scan-to-map 配准抖 -> ego 抖）
  bool last_consistent = true;
  // 动态分类滞回：避免速度在阈值附近波动时红框/蓝框逐帧切换。
  bool dynamic_state = false;
  int dynamic_enter_count = 0;
  int dynamic_exit_count = 0;
  // RViz 显示一阶低通：只平滑可视化，绝不回写 EKF/后端/点滤波，零风险消抖
  bool disp_initialized = false;
  std::vector<double> disp_pos;   // legacy [x, y, z, yaw] map 系
  std::vector<double> disp_box;   // stable [x,y,z,yaw,l,w,h] map 系
  double disp_last_time = -1.0;

  std::vector<double> track_utm_x;
  std::vector<double> track_utm_y;
  int missed;
  int num_observations;
  std::pair<int, int> last_obs;
  int obj_id = -2;

  TrackedObstacle() {
    num_observations = 0;
    missed = 0;
  }

  void SetConfig(bool _use_ekf, bool _use_union, const limot_ekf::EKFConfig& cfg) {
    use_ekf = _use_ekf;
    use_union_filter = _use_union;
    ekf_cfg = cfg;
  }

  // 预测到指定 LiDAR 时间戳（秒）。EKF 路径幂等：同一时间戳只推进一次。
  // 同时生成预测框 B_pred（在观测更新之前，未被当前检测污染）。
  bool Predict(double time, std::vector<double>& predict_pos) {
    predict_pos.clear();
    if (use_ekf && ekf.initialized) {
      if (time > ekf.last_frame)
        ekf.Predict(time, ekf_cfg);
      Eigen::Vector3d p, v, a;
      double yaw = 0.0, yr = 0.0;
      Eigen::Vector3d lwh;
      ekf.GetState(p, v, a, yaw, yr, lwh);
      predict_pos.push_back(p[0]);
      predict_pos.push_back(p[1]);
      return num_observations >= 2;
    }
    // ---- 原始三次拟合路径 ----
    if (num_observations >= 5) {
      predict_pos.push_back(x_t_fit.Predict(time));
      predict_pos.push_back(y_t_fit.Predict(time));
      return true;
    }
    else {
      if (track_utm_x.empty() || track_utm_y.empty()) return false;
      predict_pos.push_back(track_utm_x.back());
      predict_pos.push_back(track_utm_y.back());
      return false;
    }
  }

  // 非破坏性外推到任意帧（供显示速度估计用），不推进 EKF 状态。
  bool PredictPos(double frame, double& px, double& py) {
    if (use_ekf && ekf.initialized) {
      double dt = frame - ekf.last_frame;
      px = ekf.x[limot_ekf::ObjectEKF::PX] + ekf.x[limot_ekf::ObjectEKF::VX] * dt;
      py = ekf.x[limot_ekf::ObjectEKF::PY] + ekf.x[limot_ekf::ObjectEKF::VY] * dt;
      return true;
    }
    if (num_observations >= 4 && track_time.size() >= 4) {
      px = x_t_fit.Predict(frame);
      py = y_t_fit.Predict(frame);
      return true;
    }
    return false;
  }

  // frame_num 是 LiDAR 时间戳（秒）。is_observation=false 表示漏检补位帧：只用预测，绝不把预测框当观测喂给 EKF，
  // 否则会人为把速度拉向 0、并让协方差虚假收缩。
  void Add(double frame_num, LidarSLAMObject& object, bool is_observation = true) {
    track_time.push_back(frame_num);
    track_utm_x.push_back(object.optimize_t[3]);
    track_utm_y.push_back(object.optimize_t[4]);
    if (obj_id == -2)
      obj_id = object.object_id;
    else if (obj_id != object.object_id) {
      obj_id = object.object_id;
    }

    if (use_ekf) {
      if (!ekf.initialized) {
        ekf.Init(frame_num, object);
      } else {
        if (frame_num > ekf.last_frame)
          ekf.Predict(frame_num, ekf_cfg);
        if (is_observation) {
          // 距离用雷达系下的观测距离（local_xyz 的模长）
          double dist = std::sqrt(object.local_xyz[0]*object.local_xyz[0] +
                                  object.local_xyz[1]*object.local_xyz[1] +
                                  object.local_xyz[2]*object.local_xyz[2]);
          ekf.Update(object, ekf_cfg, dist, -1);  // 点数未知，由置信度代理
        } else {
          ekf.MarkMissed();
        }
      }
    }

    // 原始曲线拟合同步维护（开关关闭时生效；开启时保留以便对比与回退）
    if (num_observations >= 4) {
      int num = num_observations > 10 ? 10 : num_observations;
      x_t_fit.Fitting(
        std::vector<double>(track_time.end() - num, track_time.end()),
        std::vector<double>(track_utm_x.end() - num, track_utm_x.end()));
      y_t_fit.Fitting(
        std::vector<double>(track_time.end() - num, track_time.end()),
        std::vector<double>(track_utm_y.end() - num, track_utm_y.end()));
    }
  }

  // 统一的显示状态更新：检测帧、漏检预测帧都走同一条路径。
  // 只修改 RViz 字段，不回写 EKF、动态点过滤或图优化状态。
  void UpdateDisplayState(LidarSLAMObject& object, double frame_time) {
    std::vector<float> raw;
    if (use_ekf && ekf.initialized) {
      raw = bbox_util::MakeBox(ekf);
    } else if (object.bbox_post_valid && object.bbox_post.size() >= 7) {
      raw = object.bbox_post;
    } else {
      raw = bbox_util::MakeBox(object.optimize_t, object.measure_lwh);
    }
    if (!bbox_util::Valid(raw)) return;

    // 检测结果存在正延迟时，用 EKF 速度/角速度外推到当前 LiDAR 时刻；
    // 外推仅用于显示，不参与滤波和后端优化。
    if (use_ekf && ekf.initialized && object.obj_status != 2) {
      const double delay = std::max(-0.3, std::min(0.3,
          static_cast<double>(object.detect_delay)));
      double sx = ekf.x[limot_ekf::ObjectEKF::VX] * delay;
      double sy = ekf.x[limot_ekf::ObjectEKF::VY] * delay;
      const double sn = std::sqrt(sx*sx + sy*sy);
      if (sn > 1.5) { sx *= 1.5/sn; sy *= 1.5/sn; }
      raw[0] += static_cast<float>(sx);
      raw[1] += static_cast<float>(sy);
      raw[3] = bbox_util::WrapAngle(raw[3] + static_cast<float>(
          std::max(-0.5, std::min(0.5, ekf.x[limot_ekf::ObjectEKF::YR] * delay))));
    }

    // 选择与上一显示框最接近的等价参数化，消除 l/w 互换及 90/180 度跳变。
    if (disp_initialized && disp_box.size() >= 7) {
      std::vector<float> best = raw;
      double best_cost = 1e30;
      for (int sw = 0; sw <= 1; ++sw) {
        for (int flip = 0; flip <= 1; ++flip) {
          std::vector<float> c = raw;
          if (sw) {
            std::swap(c[4], c[5]);
            c[3] += 0.5f * static_cast<float>(M_PI);
          }
          if (flip) c[3] += static_cast<float>(M_PI);
          c[3] = bbox_util::WrapAngle(c[3]);
          const double yaw_err = std::fabs(limot_ekf::WrapPi(
              static_cast<double>(c[3]) - disp_box[3]));
          const double dim_err = std::fabs(std::log(std::max(0.1f, c[4]) /
                                      std::max(0.1, disp_box[4])))
                                    + std::fabs(std::log(std::max(0.1f, c[5]) /
                                      std::max(0.1, disp_box[5])));
          const double cost = 1.8 * yaw_err + 0.8 * dim_err;
          if (cost < best_cost) { best_cost = cost; best = c; }
        }
      }
      raw.swap(best);
    }

    if (!disp_initialized || disp_box.size() < 7 || disp_last_time < 0.0 ||
        frame_time <= disp_last_time || frame_time - disp_last_time > 1.0) {
      disp_box.assign(raw.begin(), raw.begin() + 7);
      disp_initialized = true;
      disp_last_time = frame_time;
    } else {
      const double dt = std::max(1e-3, frame_time - disp_last_time);
      const double alpha_pos = std::max(0.05, std::min(0.75, ekf_cfg.disp_alpha));
      const double alpha_yaw = std::max(0.05, std::min(0.75, ekf_cfg.disp_yaw_alpha));
      const double alpha_dim = std::max(0.02, std::min(0.50, ekf_cfg.disp_size_alpha));

      // 限制单帧显示位移，防止误关联/异常观测让框瞬间飞走。
      double dx = static_cast<double>(raw[0]) - disp_box[0];
      double dy = static_cast<double>(raw[1]) - disp_box[1];
      double dz = static_cast<double>(raw[2]) - disp_box[2];
      const double dn = std::sqrt(dx*dx + dy*dy + dz*dz);
      const double max_step = std::max(0.35, ekf_cfg.disp_max_speed * dt + 0.15);
      if (dn > max_step && dn > 1e-9) {
        const double scale = max_step / dn;
        dx *= scale; dy *= scale; dz *= scale;
      }
      disp_box[0] += alpha_pos * dx;
      disp_box[1] += alpha_pos * dy;
      disp_box[2] += alpha_pos * dz;

      double dyaw = limot_ekf::WrapPi(static_cast<double>(raw[3]) - disp_box[3]);
      const double max_yaw_step = ekf_cfg.disp_max_yaw_rate * dt + 0.08;
      dyaw = std::max(-max_yaw_step, std::min(max_yaw_step, dyaw));
      disp_box[3] = limot_ekf::WrapPi(disp_box[3] + alpha_yaw * dyaw);

      for (int k = 4; k < 7; ++k) {
        double delta = static_cast<double>(raw[k]) - disp_box[k];
        delta = std::max(-ekf_cfg.disp_max_dim_step,
                         std::min(ekf_cfg.disp_max_dim_step, delta));
        disp_box[k] += alpha_dim * delta;
        disp_box[k] = std::max(0.2, disp_box[k]);
      }
      disp_last_time = frame_time;
    }

    object.disp_t.assign(6, 0.0f);
    object.disp_t[2] = static_cast<float>(disp_box[3]);
    object.disp_t[3] = static_cast<float>(disp_box[0]);
    object.disp_t[4] = static_cast<float>(disp_box[1]);
    object.disp_t[5] = static_cast<float>(disp_box[2]);
    object.disp_lwh = { static_cast<float>(disp_box[4]),
                        static_cast<float>(disp_box[5]),
                        static_cast<float>(disp_box[6]) };
    if (use_ekf && ekf.initialized) {
      object.disp_vx = static_cast<float>(ekf.x[limot_ekf::ObjectEKF::VX]);
      object.disp_vy = static_cast<float>(ekf.x[limot_ekf::ObjectEKF::VY]);
    }
  }

  void CopyDisplayState(LidarSLAMObject& object) const {
    if (!disp_initialized || disp_box.size() < 7) return;
    object.disp_t.assign(6, 0.0f);
    object.disp_t[2] = static_cast<float>(disp_box[3]);
    object.disp_t[3] = static_cast<float>(disp_box[0]);
    object.disp_t[4] = static_cast<float>(disp_box[1]);
    object.disp_t[5] = static_cast<float>(disp_box[2]);
    object.disp_lwh = { static_cast<float>(disp_box[4]),
                        static_cast<float>(disp_box[5]),
                        static_cast<float>(disp_box[6]) };
    if (use_ekf && ekf.initialized) {
      object.disp_vx = static_cast<float>(ekf.x[limot_ekf::ObjectEKF::VX]);
      object.disp_vy = static_cast<float>(ekf.x[limot_ekf::ObjectEKF::VY]);
    }
  }

  // 后端反馈：修复原 Update_TrackUtmXY 的拷贝 bug（原实现对副本赋值，不生效）
  void UpdateFromBackend(int id, const std::vector<float>& t,
                         const std::vector<float>& vt, double frame) {
    if (id != obj_id) return;
    if (!track_utm_x.empty()) {
      track_utm_x.back() = t.size() >= 6 ? t[3] : track_utm_x.back();
      track_utm_y.back() = t.size() >= 6 ? t[4] : track_utm_y.back();
    }
    if (use_ekf && ekf.initialized) {
      double pose[4] = {0,0,0,0}, vel[3] = {0,0,0};
      if (t.size() >= 6) { pose[0]=t[2]; pose[1]=t[3]; pose[2]=t[4]; pose[3]=t[5]; }
      if (vt.size() >= 6) { vel[0]=vt[3]; vel[1]=vt[4]; vel[2]=vt[5]; }
      ekf.FeedbackFromBackend(frame, pose, vel, ekf_cfg);
    }
  }

  // 判定动态并生成三个框 + 滤波框集合。
  // is_observation: 当前帧是否有真实检测（false=漏检补位帧）。
  bool IsDynamic(float vel_threshold, std::queue<std::vector<double>>& dynamBoxBuf,
                 double frame_time, LidarSLAMObject& object, Eigen::Affine3f ego_T,
                 bool is_observation = true) {
    // ---- 速度：EKF 后验 vs 原始多项式差分 ----
    double vel = 0.0;
    if (use_ekf && ekf.initialized) {
      vel = ekf.Speed2D();
    } else {
      const size_t n_hist = track_time.size();
      const size_t span = std::min<size_t>(5, n_hist);
      if (span >= 2 && track_utm_x.size() >= span && track_utm_y.size() >= span) {
        const double dt_hist = track_time.back() - track_time[n_hist - span];
        const double dx = track_utm_x.back() - track_utm_x[n_hist - span];
        const double dy = track_utm_y.back() - track_utm_y[n_hist - span];
        if (dt_hist > 1e-3) vel = std::sqrt(dx * dx + dy * dy) / dt_hist;
      }
    }

    // ---- 统一到 map 系、当前激光帧时间戳 ----
    // B_pred：优先使用 Add() 观测更新前缓存的预测框；否则由当前 EKF 预测状态生成。
    std::vector<float> B_pred;
    if (object.bbox_pred_valid && std::fabs(object.bbox_stamp - frame_time) < 1e-6) {
      B_pred = object.bbox_pred;
    } else if (use_ekf && ekf.initialized) {
      B_pred = bbox_util::MakeBox(ekf);
    } else {
      double pre_x = 0.0, pre_y = 0.0;
      if (num_observations >= 4) {
        const double dt_pred = std::max(0.01, ekf_cfg.dt);
        pre_x = x_t_fit.Predict(frame_time + dt_pred);
        pre_y = y_t_fit.Predict(frame_time + dt_pred);
      } else {
        pre_x = object.optimize_t[3]; pre_y = object.optimize_t[4];
      }
      B_pred = bbox_util::MakeBox(object.optimize_t, object.measure_lwh);
      B_pred[0] = static_cast<float>(pre_x);
      B_pred[1] = static_cast<float>(pre_y);
    }
    object.bbox_pred = B_pred;
    object.bbox_pred_valid = bbox_util::Valid(B_pred);
    object.bbox_stamp = frame_time;

    // B_obs：当前帧真实检测框
    std::vector<float> B_obs;
    if (is_observation) {
      B_obs = bbox_util::MakeBox(object.optimize_t, object.measure_lwh);
      object.bbox_obs = B_obs;
      object.bbox_obs_valid = bbox_util::Valid(B_obs);
    } else {
      object.bbox_obs_valid = false;
    }

    // B_post：EKF 后验框（下一帧预测的基础）
    if (use_ekf && ekf.initialized) {
      object.bbox_post = bbox_util::MakeBox(ekf);
      object.bbox_post_valid = bbox_util::Valid(object.bbox_post);
      // 把后验位姿/尺寸/速度写回物体，供后端作为初值
      std::vector<double> st(14);
      for (int i = 0; i < 14; ++i) st[i] = ekf.x[i];
      object.ekf_state = st;
      object.ekf_speed = static_cast<float>(vel);
    } else {
      object.bbox_post = object.optimize_t;
      object.bbox_post_valid = bbox_util::Valid(B_obs.empty() ? object.optimize_t : B_obs);
    }
    object.disp_vx = static_cast<float>(use_ekf && ekf.initialized ? ekf.x[limot_ekf::ObjectEKF::VX] : 0.0);
    object.disp_vy = static_cast<float>(use_ekf && ekf.initialized ? ekf.x[limot_ekf::ObjectEKF::VY] : 0.0);

    // ---- 动态/静态分类滞回 ----
    // 进入动态状态需要连续 2 帧超过阈值+余量；退出需要连续 3 帧低于阈值-余量。
    // 中间带保持上一状态，降低速度估计噪声导致的红/蓝框闪烁。
    const double hysteresis = std::max(0.15, 0.25 * static_cast<double>(vel_threshold));
    const double enter_threshold = static_cast<double>(vel_threshold) + hysteresis;
    const double exit_threshold = std::max(0.0, static_cast<double>(vel_threshold) - hysteresis);
    if (num_observations >= 2 && vel > enter_threshold) {
      ++dynamic_enter_count;
      dynamic_exit_count = 0;
      if (dynamic_enter_count >= 2) dynamic_state = true;
    } else if (vel < exit_threshold || missed > 4) {
      ++dynamic_exit_count;
      dynamic_enter_count = 0;
      if (dynamic_exit_count >= 3) dynamic_state = false;
    } else {
      dynamic_enter_count = 0;
      dynamic_exit_count = 0;
    }

    // ---- 计算滤波框集合 ----
    object.bbox_filter_set.clear();
    if (dynamic_state && num_observations >= 2) {
      if (!use_union_filter) {
        // 原始算法：只用一个预测框
        PushBox(dynamBoxBuf, B_pred, object);
      } else if (!is_observation || !object.bbox_obs_valid) {
        // 漏检：使用可靠的预测框（missed 太多则协方差已放大，可靠性下降）
        if (object.bbox_pred_valid && missedReliable())
          PushBox(dynamBoxBuf, B_pred, object);
      } else {
        // 一致性检验：中心距离 + IoU + yaw 差
        float dc = bbox_util::CenterDist(B_pred, B_obs);
        float yaw_diff = std::fabs(limot_ekf::WrapPi(B_pred[3] - B_obs[3]));
        float iou = bbox_util::IoU2D(B_pred, B_obs);
        float size = std::max(B_obs[4], B_obs[5]);
        float dist_gate = std::max(2.5f, 0.6f * size) + 0.4f * float(ekf.missed);
        // 滞回：上一帧一致时放宽"退出"阈值。否则框在门限附近逐帧翻转，
        // 滤波框集合在 {B_pred,B_obs} 与 {B_post} 之间硬切，表现为框闪、
        // 动态点被滤/不被滤跳变，进而带动配准结果抖。
        float d_gate_eff = last_consistent ? dist_gate * 1.5f : dist_gate;
        float y_gate_eff = last_consistent ? 0.90f : 0.60f;
        float i_gate_eff = last_consistent ? 0.08f : 0.15f;
        bool consistent = (dc < d_gate_eff) && (yaw_diff < y_gate_eff) && (iou > i_gate_eff);
        last_consistent = consistent;

        if (consistent) {
          // 真实空间并集：两个有向框各自独立裁点（不是外接大框）
          object.bbox_filter_set.push_back(B_pred);
          object.bbox_filter_set.push_back(B_obs);
          PushBox(dynamBoxBuf, B_pred, object);
          PushBox(dynamBoxBuf, B_obs, object);
        } else {
          // 严重不一致：不盲目取并集。用后验框（融合结果）保守处理；
          // 若后验也明显偏离观测（疑似误关联），只保留后验，避免误删静态点。
          std::vector<float>& safe = object.bbox_post_valid ? object.bbox_post : B_obs;
          object.bbox_filter_set.push_back(safe);
          PushBox(dynamBoxBuf, safe, object);
        }
      }
      return true;
    }
    return false;
  }

private:
  bool missedReliable() const {
    return use_ekf ? (ekf.missed <= 6) : (missed <= 6);
  }
  void PushBox(std::queue<std::vector<double>>& q, const std::vector<float>& b,
               const LidarSLAMObject& object) {
    if (!bbox_util::Valid(b)) return;
    // 兼容现有格式 [x,y,z,yaw_local,l,w,h,global_yaw,score]
    std::vector<double> v(9, 0.0);
    v[0] = b[0]; v[1] = b[1]; v[2] = b[2];
    v[3] = object.rotation_zyx[0];
    v[4] = b[4]; v[5] = b[5]; v[6] = b[6];
    v[7] = b[3];
    v[8] = object.score;
    q.push(v);
  }
};

class Tracker {
private:
  std::vector<TrackedObstacle> tracked_object;
  int id;

public:
  // 改进：全局配置（EKF 开关 / 并集滤波开关 / 后端联合优化开关）
  bool use_ekf = true;
  bool use_union_filter = true;
  bool use_graph_fusion = true;
  limot_ekf::EKFConfig ekf_cfg;
  // 包围框表示规范化：离散 90°/180° 翻转必须在 EKF 与因子图之前解决
  bool use_bbox_norm = true;
  bbox_norm::Config bbox_norm_cfg;

  Tracker() { id = 0; }

  void SetBBoxNormConfig(bool enable, const bbox_norm::Config& cfg) {
    use_bbox_norm = enable;
    bbox_norm_cfg = cfg;
  }

  void SetConfig(bool _use_ekf, bool _use_union, bool _use_graph,
                 const limot_ekf::EKFConfig& cfg) {
    use_ekf = _use_ekf;
    use_union_filter = _use_union;
    use_graph_fusion = _use_graph;
    ekf_cfg = cfg;
    for (auto& ob : tracked_object) ob.SetConfig(use_ekf, use_union_filter, ekf_cfg);
  }

  void Update_TrackUtmXY(int id, float In_x, float In_y) {
    for (auto& obj : tracked_object) {
      if (obj.obj_id == id) {
        obj.track_utm_x.back() = In_x;
        obj.track_utm_y.back() = In_y;
      }
    }
  }

  // 后端联合优化结果反馈到前端跟踪器（位姿 + 速度），保持时间戳一致
  void UpdateFromGraph(int id, const std::vector<float>& t,
                       const std::vector<float>& vt, double frame) {
    for (auto& obj : tracked_object) {
      if (obj.obj_id == id) {
        obj.UpdateFromBackend(id, t, vt, frame);
        break;
      }
    }
  }

  // Copy the track's smoothed visualization state into a per-scan/keyframe object copy.
  void CopyDisplayState(LidarSLAMObject& object) const {
    for (const auto& obj : tracked_object) {
      if (obj.obj_id == object.object_id) {
        obj.CopyDisplayState(object);
        return;
      }
    }
  }

  void AssociateObjects(std::vector<LidarSLAMFrame, Eigen::aligned_allocator<LidarSLAMFrame>>& frames, int flow, float vel_threshold, std::queue<std::vector<double>>& dynamBoxBuf) {
    if (dynamBoxBuf.size() != 0) {
      std::cout << "wrong! dynamBoxBuf != 0 , size is : " << dynamBoxBuf.size() << std::endl;
    }
    int tracked_size = tracked_object.size();
    int detected_size = frames[flow].objects.size();
    std::vector<int> reverse_order = std::vector<int>(detected_size, -1);
    std::vector<int> order = std::vector<int>(tracked_size, -1);
    std::cout << "tracked size: " << tracked_size << "      detected num:" << detected_size << std::endl;
    if (tracked_size != 0 && detected_size != 0) {
      std::vector<std::vector<double>> matrix(
          tracked_size, std::vector<double>(detected_size, 0.0));
      const double predict_time = frames[flow].timestamp;
      for (int n = 0; n < tracked_size; ++n) {
        std::vector<double> predict_pos;
        tracked_object[n].Predict(predict_time, predict_pos);
        if (predict_pos.size() < 2) continue;

        std::vector<float> pred_box;
        if (use_ekf && tracked_object[n].ekf.initialized) {
          pred_box = bbox_util::MakeBox(tracked_object[n].ekf);
        } else {
          const int pf = tracked_object[n].last_obs.first;
          const int pi = tracked_object[n].last_obs.second;
          if (pf < 0 || pf >= static_cast<int>(frames.size()) ||
              pi < 0 || pi >= static_cast<int>(frames[pf].objects.size()))
            continue;
          const LidarSLAMObject& last = frames[pf].objects[pi];
          pred_box = bbox_util::MakeBox(last.optimize_t, last.measure_lwh);
        }
        if (!bbox_util::Valid(pred_box)) continue;
        pred_box[0] = static_cast<float>(predict_pos[0]);
        pred_box[1] = static_cast<float>(predict_pos[1]);

        for (int m = 0; m < detected_size; ++m) {
          const std::vector<float> obs_box = bbox_util::MakeBox(
              frames[flow].objects[m].optimize_t,
              frames[flow].objects[m].measure_lwh);
          matrix[n][m] = bbox_util::AssociationScore(
              pred_box, obs_box, tracked_object[n].missed);
        }
      }
      DataAssociationBySSP(matrix, order, reverse_order);
    }
    for (int n = 0; n < order.size(); n++) {
      if (order[n] != -1 && order[n] >= 0 && order[n] < detected_size) {
        int de_index = order[n];
        int ob_frame = tracked_object[n].last_obs.first;
        int ob_index = tracked_object[n].last_obs.second;
        frames[flow].objects[de_index].object_id = frames[ob_frame].objects[ob_index].object_id;
        frames[flow].objects[de_index].associated = true;
        frames[flow].objects[de_index].associated_object_last = tracked_object[n].last_obs;
        if (frames[ob_frame].objects[ob_index].associated)
          frames[flow].objects[de_index].continuous_associated = true;
        else
          frames[flow].objects[de_index].continuous_associated = false;
        frames[ob_frame].objects[ob_index].associated_object_next = std::make_pair(flow, de_index);
        tracked_object[n].num_observations++;

        tracked_object[n].missed = 0;
        if (tracked_object[n].num_observations >= 5) {
          frames[flow].objects[de_index].initialized = true;
        }
        else
          frames[flow].objects[de_index].initialized = false;
        // ---- 缓存当前时刻的预测框：必须在 Add() 执行 EKF 观测更新之前 ----
        frames[flow].objects[de_index].bbox_pred_valid = false;
        if (use_ekf && tracked_object[n].ekf.initialized) {
          frames[flow].objects[de_index].bbox_pred = bbox_util::MakeBox(tracked_object[n].ekf);
          frames[flow].objects[de_index].bbox_pred_valid =
              bbox_util::Valid(frames[flow].objects[de_index].bbox_pred);
          frames[flow].objects[de_index].bbox_stamp = frames[flow].timestamp;
        }
        // ---- 包围框表示规范化（离散问题，先于 EKF 更新与后端因子构建）----
        // 检测框在 setFrame() 里已按当前 ego 位姿换算到 map 系；这里用上一帧
        // EKF 后验的 [l,w,yaw] + 协方差在 4 种等价表示中选马氏距离最小者，
        // 并同步改写 optimize_t[2] / measure_lwh / pose_inLidar[2]。
        // 这样 EKF 观测、B_obs、动态点滤波框和后端 Object Observation Factor
        // 看到的是同一个规范化后的框，不会把 ±90° 错误残差带进连续优化。
        if (use_bbox_norm && tracked_object[n].ekf.initialized) {
          const double dbg_yaw_raw  = static_cast<double>(frames[flow].objects[de_index].optimize_t[2]);
          const double dbg_ekf_yaw  = tracked_object[n].ekf.x[limot_ekf::ObjectEKF::YAW];
          bbox_norm::NormalizeWithEKF(tracked_object[n].ekf, bbox_norm_cfg,
                                      frames[flow].objects[de_index]);
          if (frames[flow].objects[de_index].bbox_norm_applied) {
            std::cout << "[bbox_norm] obj=" << frames[flow].objects[de_index].object_id
                      << " swap=" << frames[flow].objects[de_index].bbox_norm_swap
                      << " flip180=" << frames[flow].objects[de_index].bbox_norm_flip
                      << " yaw=" << frames[flow].objects[de_index].bbox_norm_yaw
                      << " lwh=" << frames[flow].objects[de_index].bbox_norm_lwh[0]
                      << "," << frames[flow].objects[de_index].bbox_norm_lwh[1]
                      << "," << frames[flow].objects[de_index].bbox_norm_lwh[2]
                      << " [DBG raw=" << dbg_yaw_raw << " ekf=" << dbg_ekf_yaw << "]"
                      << std::endl;
          }
        }
        tracked_object[n].Add(frames[flow].timestamp, frames[flow].objects[de_index], true);
        tracked_object[n].last_obs = std::make_pair(flow, de_index);
        Eigen::Affine3f ego_T = frames[flow].optimize_pose;
        frames[flow].objects[de_index].dynamic = tracked_object[n].IsDynamic(
            vel_threshold, dynamBoxBuf, frames[flow].timestamp, frames[flow].objects[de_index], ego_T, true);

        // 检测帧统一更新显示状态；位置、朝向和尺寸都使用同一套平滑器。
        tracked_object[n].UpdateDisplayState(
            frames[flow].objects[de_index], frames[flow].timestamp);
      }
      else {
        tracked_object[n].missed++;
      }
    }

    for (int n = 0; n < reverse_order.size(); n++) {
      if (reverse_order[n] == -1) {
        std::pair<int, int> cur_obj(flow, n);
        frames[flow].objects[n].object_id = id++;
        frames[flow].objects[n].associated = false;
        frames[flow].objects[n].continuous_associated = false;
        frames[flow].objects[n].initialized = false;
        TrackedObstacle ob;
        ob.SetConfig(use_ekf, use_union_filter, ekf_cfg);
        ob.num_observations++;
        std::vector<double> v(9, 0); // x,y,z,yaw_local,l,w,h,global_yaw，score
        v[0] = frames[flow].objects[n].optimize_t[3];
        v[1] = frames[flow].objects[n].optimize_t[4];
        v[2] = frames[flow].objects[n].optimize_t[5];
        v[7] = frames[flow].objects[n].optimize_t[2];
        v[8] = frames[flow].objects[n].score;
        v[3] = frames[flow].objects[n].rotation_zyx[0];
        for (int i = 0; i < 3; i++) {
          v[i + 4] = frames[flow].objects[n].measure_lwh[i];
        }
        dynamBoxBuf.push(v);
        ob.missed = 0;
        ob.Add(frames[flow].timestamp, frames[flow].objects[n], true);
        ob.UpdateDisplayState(frames[flow].objects[n], frames[flow].timestamp);
        ob.last_obs = cur_obj;
        tracked_object.push_back(ob);
        frames[flow].objects[n].dynamic = false;
      }
    }
    for (int k = tracked_object.size() - 1; k >= 0; k--) {
      int ob_frame = tracked_object[k].last_obs.first;
      int ob_index = tracked_object[k].last_obs.second;
      if ((frames[ob_frame].objects[ob_index].initialized && tracked_object[k].missed > 6) ||
        (!frames[ob_frame].objects[ob_index].initialized && tracked_object[k].missed > 4)) {
        tracked_object.erase(tracked_object.begin() + k);
      }
    }

    for (int k = 0; k < tracked_object.size(); k++) { // missing detection, so create temporary objects
      if (tracked_object[k].missed != 0) {
        int ob_frame = tracked_object[k].last_obs.first;
        int ob_index = tracked_object[k].last_obs.second;
        LidarSLAMObject temp_object;
        LidarSLAMObject latest_object = frames[ob_frame].objects[ob_index];
        temp_object.frame_id = frames[flow].frame_id;
        temp_object.obj_status = 2;
        temp_object.object_id = latest_object.object_id;
        temp_object.type = latest_object.type;
        temp_object.measure_lwh = latest_object.measure_lwh;
        temp_object.rotation_zyx = latest_object.rotation_zyx;
        temp_object.size_opt_lwh = latest_object.size_opt_lwh;
        temp_object.optimize_t[0] = latest_object.optimize_t[0];
        temp_object.optimize_t[1] = latest_object.optimize_t[1];
        temp_object.optimize_t[2] = latest_object.optimize_t[2];
        temp_object.pose_inLidar[0] = latest_object.pose_inLidar[0];
        temp_object.pose_inLidar[1] = latest_object.pose_inLidar[1];
        temp_object.pose_inLidar[2] = latest_object.pose_inLidar[2];
        temp_object.bbox_pred_valid = false;
        temp_object.bbox_obs_valid = false;
        std::vector<double> predict_pos;
        bool status = tracked_object[k].Predict(frames[flow].timestamp, predict_pos);
        if (predict_pos.size() < 2) {
          tracked_object[k].missed++;
          continue;
        }
        Eigen::Vector3f local_xyz = Eigen::Vector3f::Zero();
        local_xyz = frames[flow].optimize_pose.inverse() * Eigen::Vector3f(predict_pos[0], predict_pos[1], 0);
        for (int i = 0; i < 3; i++) {
          temp_object.local_xyz[i] = local_xyz(i);
          temp_object.pose_inLidar[3 + i] = local_xyz(i);
        }

        temp_object.local_xyz[2] = latest_object.local_xyz[2];
        local_xyz(2) = latest_object.local_xyz[2];
        temp_object.pose_inLidar[5] = latest_object.local_xyz[2];
        Eigen::Vector3f vv = frames[flow].optimize_pose * local_xyz;
        for (int i = 0; i < 3; i++)
          temp_object.optimize_t[i + 3] = vv(i);
        temp_object.score = latest_object.score;
        frames[flow].objects.push_back(temp_object);
        {
          auto& t = frames[flow].objects.back();
          t.disp_t = t.optimize_t;
          for (int i = 0; i < 3; ++i)
            t.disp_t[i] = latest_object.optimize_t[i];
        }
        frames[flow].objects[frames[flow].objects.size() - 1].associated = true;
        frames[flow].objects[frames[flow].objects.size() - 1].associated_object_last = std::make_pair(ob_frame, ob_index);
        if (frames[ob_frame].objects[ob_index].associated) {
          frames[flow].objects[frames[flow].objects.size() - 1].continuous_associated = true;
        }
        else {
          frames[flow].objects[frames[flow].objects.size() - 1].continuous_associated = false;
        }
        frames[ob_frame].objects[ob_index].associated_object_next = std::make_pair(flow, frames[flow].objects.size() - 1);
        // A predicted/missed frame is not a new detection observation. Do not
        // increment num_observations here; otherwise tracks become graph-initialized
        // merely by repeated predictions during detector dropouts.
        if (tracked_object[k].num_observations >= 5)
          frames[flow].objects[frames[flow].objects.size() - 1].initialized = true;
        else
          frames[flow].objects[frames[flow].objects.size() - 1].initialized = false;
        // 漏检补位：不把预测框当观测喂给 EKF
        tracked_object[k].Add(frames[flow].timestamp, frames[flow].objects.back(), false);
        tracked_object[k].last_obs = std::make_pair(flow, frames[flow].objects.size() - 1);
        Eigen::Affine3f ego_T = frames[flow].optimize_pose;
        frames[flow].objects[frames[flow].objects.size() - 1].dynamic = tracked_object[k].IsDynamic(
            vel_threshold, dynamBoxBuf, frames[flow].timestamp,
            frames[flow].objects[frames[flow].objects.size() - 1], ego_T, false);
        tracked_object[k].UpdateDisplayState(
            frames[flow].objects.back(), frames[flow].timestamp);
      }
    }
  }
};
