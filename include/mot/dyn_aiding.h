#pragma once
// ============================================================================
// 动态目标辅助观测（moving landmarks）：残差 + 数值雅可比
//
// 坐标约定：T_A_B 表示把 B 系点变换到 A 系
//   W = odom / camera_init（FAST-LIO state.pos/rot 所在系）
//   B = IMU body；L = LiDAR；O = 动态目标
//
// 观测构造（见 laserMapping.cpp）：
//   Z_B_O       : 检测框经时延补偿后，在当前 body 系下的目标位姿
//   T_W_O_tobs  : 目标 EKF 先验按速度/角速度回推到检测时刻的 map 系位姿
//   T_W_B       : 当前 IEKF 迭代中的 ego 位姿（优化变量）
//
// body 系平面残差（观测 - 预测）：
//   T_B_O_pred = T_W_B^-1 * T_W_O_tobs
//   r = [ p_xy(Z_B_O) - p_xy(T_B_O_pred), wrap(yaw(Z_B_O) - yaw(T_B_O_pred)) ]
// 默认只使用前两维 [dx, dy] 注入 IEKF；yaw 存在 180° 矩形歧义，可选开启。
//
// 雅可比按 FAST-LIO 的右扰动约定 T_W_B <- T_W_B * Exp(δξ)（δξ = [δp, δφ]），
// 用中央差分计算，行向量按 12 维状态 [pos(0..2), rot(3..5), offset_R(6..8),
// offset_T(9..11)] 排列；状态索引 6..11 为 LiDAR-IMU 外参。
// ============================================================================
#include <Eigen/Core>
#include <Eigen/Geometry>
#include <cmath>

namespace dyn_aid {

using Mat3 = Eigen::Matrix3d;
using Vec3 = Eigen::Vector3d;

inline Eigen::Matrix4d makeTransform(const Mat3& R, const Vec3& t) {
    Eigen::Matrix4d T = Eigen::Matrix4d::Identity();
    T.topLeftCorner<3,3>() = R;
    T.topRightCorner<3,1>() = t;
    return T;
}

inline Eigen::Matrix4d invertTransform(const Eigen::Matrix4d& T) {
    Eigen::Matrix4d inv = Eigen::Matrix4d::Identity();
    const Mat3 R = T.topLeftCorner<3,3>();
    const Vec3 t = T.topRightCorner<3,1>();
    inv.topLeftCorner<3,3>() = R.transpose();
    inv.topRightCorner<3,1>() = -R.transpose() * t;
    return inv;
}

inline double wrapAnglePi(double a) {
    const double kPi = 3.14159265358979323846;
    while (a >  kPi) a -= 2.0 * kPi;
    while (a < -kPi) a += 2.0 * kPi;
    return a;
}

// 对 (T_W_B, T_B_L) 施加第 idx 个状态分量的右扰动
// idx: 0-2 pos(vect), 3-5 rot(SO3), 6-8 offset_R(SO3), 9-11 offset_T(vect)
inline void applyStatePerturbation(int idx, double delta,
                                   Eigen::Matrix4d& T_W_B,
                                   Eigen::Matrix4d& T_B_L) {
    const bool is_rot = (idx >= 3 && idx <= 8);
    const int j = (idx < 3) ? idx : (idx < 6 ? idx - 3 : (idx < 9 ? idx - 6 : idx - 9));
    Eigen::Matrix4d& T = (idx < 6) ? T_W_B : T_B_L;
    if (!is_rot) {
        T(j, 3) += delta;
    } else {
        Vec3 axis = Vec3::Zero();
        axis(j) = 1.0;
        T.topLeftCorner<3,3>() =
            T.topLeftCorner<3,3>() * Eigen::AngleAxisd(delta, axis).toRotationMatrix();
    }
}

// body 系平面残差 [dx, dy, dyaw]
inline Eigen::Vector3d computeBodyResidual(const Eigen::Matrix4d& T_W_B,
                                           const Eigen::Matrix4d& Z_B_O,
                                           const Eigen::Matrix4d& T_W_O_pred) {
    const Eigen::Matrix4d T_B_O_pred = invertTransform(T_W_B) * T_W_O_pred;
    Eigen::Vector3d r;
    r[0] = Z_B_O(0, 3) - T_B_O_pred(0, 3);
    r[1] = Z_B_O(1, 3) - T_B_O_pred(1, 3);
    double dyaw = wrapAnglePi(std::atan2(Z_B_O(1, 0), Z_B_O(0, 0)) -
                              std::atan2(T_B_O_pred(1, 0), T_B_O_pred(0, 0)));
    // 目标框只有矩形几何意义：yaw 与 yaw+π 表示同一辆车，折叠到 [-π/2, π/2]
    if (dyaw >  1.5707963267948966) dyaw -= 3.14159265358979323846;
    if (dyaw < -1.5707963267948966) dyaw += 3.14159265358979323846;
    r[2] = dyaw;
    return r;
}

struct BodyObservation {
    Eigen::Vector3d r = Eigen::Vector3d::Zero();          // [dx, dy, dyaw]，body 系
    Eigen::Matrix<double, 3, 12> H = Eigen::Matrix<double, 3, 12>::Zero();  // ∂r/∂δx
    bool valid = false;
};

// 计算当前 ego 位姿下的残差与雅可比（仅 ego 位姿 6 列非零）
inline BodyObservation evaluateBodyObservation(const Eigen::Matrix4d& T_W_B,
                                               const Eigen::Matrix4d& Z_B_O,
                                               const Eigen::Matrix4d& T_W_O_pred) {
    BodyObservation obs;
    obs.r = computeBodyResidual(T_W_B, Z_B_O, T_W_O_pred);
    const double eps = 1e-6;
    Eigen::Matrix4d dummy = Eigen::Matrix4d::Identity();
    for (int idx = 0; idx < 6; ++idx) {   // ego pos(0..2) / rot(3..5)
        Eigen::Matrix4d Tp = T_W_B, Tm = T_W_B;
        applyStatePerturbation(idx,  eps, Tp, dummy);
        applyStatePerturbation(idx, -eps, Tm, dummy);
        const Eigen::Vector3d rp = computeBodyResidual(Tp, Z_B_O, T_W_O_pred);
        const Eigen::Vector3d rm = computeBodyResidual(Tm, Z_B_O, T_W_O_pred);
        Eigen::Vector3d d = rp - rm;
        d[2] = wrapAnglePi(rp[2] - rm[2]);   // 角度差分按最短弧
        obs.H.col(idx) = d / (2.0 * eps);
    }
    obs.valid = true;
    return obs;
}

} // namespace dyn_aid
