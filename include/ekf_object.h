#pragma once
// =============================================================================
// 基于 EKF 的单目标状态估计器（LIMOT 改进模块 1）
//
// 状态向量（map 系，14 维）：
//   [px,py,pz, vx,vy,vz, ax,ay,az, yaw, yaw_rate, l,w,h]
// 运动模型：恒加速度 + 恒角速度；尺寸为近刚体，过程噪声极小。
// 观测（7 维）：[px,py,pz, yaw, l,w,h]，来自当前帧关联成功的检测框。
// 观测噪声根据 置信度 / 目标点数 / 观测距离 / 预测-观测一致性(NIS) 自适应。
// 漏检时只做 Predict，协方差按过程噪声传播（不确定性增长）。
//
// 该头文件只依赖 Eigen，不依赖 gtsam，便于独立验证；与 LIMOT 的对接在
// tracked_object.h 中完成。原始三次曲线拟合代码保留，通过开关切换。
// =============================================================================
#include <Eigen/Core>
#include <Eigen/Geometry>
#include <cmath>
#include <algorithm>
#include <structs.h>

#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

namespace limot_ekf {

inline double WrapPi(double a) {
    while (a > M_PI) a -= 2.0 * M_PI;
    while (a < -M_PI) a += 2.0 * M_PI;
    return a;
}

struct EKFConfig {
    double dt = 0.1;              // 标称帧间隔（建图 10Hz）
    double sigma_jerk = 2.0;      // 加加速度过程噪声 (m/s^3)
    double sigma_yaw_rate = 0.5;  // 角加速度过程噪声 (rad/s^2)
    double sigma_dim_proc = 0.02; // 尺寸过程噪声 (m)，很小 => 尺寸稳定
    double sigma_pos = 0.30;      // 位置观测噪声基值 (m)
    double sigma_yaw = 0.15;      // yaw 观测噪声基值 (rad)
    double sigma_dim = 0.15;      // 尺寸观测噪声基值 (m)
    double score_ref = 0.8;       // 参考置信度
    double dist_ref = 30.0;       // 参考观测距离 (m)
    double pts_ref = 40.0;        // 参考目标点数
    double nis_gate = 35.0;       // 新息卡方门限（7 自由度，≈0.999 分位）
    bool   adaptive_R = true;     // 是否启用自适应观测噪声

    // ---- 稳定性参数：后端反馈阻尼 ----
    // 后端与 EKF 估计的是同一个目标状态，并非独立信息源。若把后端结果硬替换
    // 回 EKF 并收缩协方差，就构成 EKF->后端->EKF 正反馈，表现为框每帧锯齿抖。
    double feedback_gain = 0.15;    // 0 = 完全单向(最稳)；0.1~0.2 = 温和吸收后端修正
    double feedback_max_pos = 0.50; // m，位置偏差超过此值视为前端/后端不一致，忽略本次反馈
    double feedback_max_vel = 2.00; // m/s，速度反馈偏差限幅
    double disp_alpha = 0.28;       // RViz 位置显示低通系数（只影响可视化）
    double disp_yaw_alpha = 0.22;   // 朝向显示低通系数
    double disp_size_alpha = 0.12;  // 尺寸显示低通系数（车辆尺寸近似刚体）
    double disp_max_speed = 25.0;   // 显示状态异常位移门限对应的最大速度 m/s
    double disp_max_yaw_rate = 2.5; // 显示朝向最大变化率 rad/s
    double disp_max_dim_step = 0.30; // 每次更新允许的单维尺寸最大变化 m
};

class ObjectEKF {
public:
    static const int N = 14;
    enum Index {
        PX = 0, PY = 1, PZ = 2,
        VX = 3, VY = 4, VZ = 5,
        AX = 6, AY = 7, AZ = 8,
        YAW = 9, YR = 10,
        L = 11, W = 12, H = 13
    };
    typedef Eigen::Matrix<double, N, 1> Vec;
    typedef Eigen::Matrix<double, N, N> Mat;

    Vec x;             // 后验状态
    Mat P;             // 后验协方差
    double last_frame = -1.0;   // 上次状态对应的 LiDAR 时间戳（秒）
    int    missed = 0;          // 连续漏检次数
    bool   initialized = false;

    ObjectEKF() { x.setZero(); P.setIdentity(); }

    // ---- 用首次检测初始化状态 ----
    void Init(double frame, const LidarSLAMObject& ob) {
        x.setZero();
        x[PX] = ob.optimize_t[3];
        x[PY] = ob.optimize_t[4];
        x[PZ] = ob.optimize_t[5];
        x[YAW] = ob.optimize_t[2];
        x[L]   = ob.measure_lwh[0];
        x[W]   = ob.measure_lwh[1];
        x[H]   = ob.measure_lwh[2];
        P.setIdentity();
        P.block<3, 3>(PX, PX) *= 0.25;   // 位置初值不确定度 ~0.5m
        P.block<3, 3>(VX, VX) *= 4.0;    // 速度 ~2m/s
        P.block<3, 3>(AX, AX) *= 9.0;    // 加速度 ~3m/s^2
        P(YAW, YAW) = 0.10;
        P(YR, YR)   = 1.00;
        P.block<3, 3>(L, L) *= 0.01;     // 尺寸初值较可信
        last_frame = frame;
        missed = 0;
        initialized = true;
    }

    // ---- 恒加速度 + 恒角速度预测；传播协方差 ----
    // frame: 目标时刻的 LiDAR 时间戳（秒）；使用真实时间差，避免关键帧间隔
    // 不固定时仍按固定 0.1s 传播造成速度/位置预测逐渐偏离。
    void Predict(double frame, const EKFConfig& cfg) {
        if (!initialized) return;
        double dt = (last_frame < 0.0) ? cfg.dt : (frame - last_frame);
        if (!(dt > 1e-6)) return; // 同一时间戳不重复传播
        if (dt > 1.0) dt = 1.0;   // 防止长时间中断后 Q 的高阶项数值爆炸

        Mat F = Mat::Identity();
        for (int i = 0; i < 3; ++i) {
            const int p = PX + i, v = VX + i, a = AX + i;
            F(p, v) = dt;
            F(p, a) = 0.5 * dt * dt;
            F(v, a) = dt;
        }
        F(YAW, YR) = dt;   // 恒角速度

        Vec xn = F * x;
        xn[YAW] = WrapPi(xn[YAW]);

        // Q：连续白噪声 jerk（加加速度）离散积分
        Mat Q = Mat::Zero();
        const double q = cfg.sigma_jerk;
        const double dt2 = dt * dt, dt3 = dt2 * dt, dt4 = dt3 * dt, dt5 = dt4 * dt;
        for (int i = 0; i < 3; ++i) {
            const int p = PX + i, v = VX + i, a = AX + i;
            Q(p, p) = q * dt5 / 20.0;
            Q(p, v) = q * dt4 / 8.0;
            Q(p, a) = q * dt3 / 6.0;
            Q(v, p) = Q(p, v);
            Q(v, v) = q * dt3 / 3.0;
            Q(v, a) = q * dt2 / 2.0;
            Q(a, p) = Q(p, a);
            Q(a, v) = Q(v, a);
            Q(a, a) = q * dt;
        }
        // yaw / yaw_rate：角速度随机游走
        const double qy = cfg.sigma_yaw_rate;
        Q(YAW, YAW) = qy * dt3 / 3.0;
        Q(YAW, YR)  = qy * dt2 / 2.0;
        Q(YR, YAW)  = Q(YAW, YR);
        Q(YR, YR)   = qy * dt;
        // 尺寸：近刚体，过程噪声很小
        const double qd = cfg.sigma_dim_proc * cfg.sigma_dim_proc * dt;
        Q(L, L) = Q(W, W) = Q(H, H) = qd;

        x = xn;
        P = F * P * F.transpose() + Q;
        P = 0.5 * (P + P.transpose());   // 数值对称化
        last_frame = frame;
    }

    // ---- 用关联成功的检测框做观测更新 ----
    // obs_dist: 观测距离(m)；pts: 目标点云数量（<=0 表示未知，用 score 代理）
    // 返回 true 表示更新成功；false 表示新息过大被判为异常观测而拒绝。
    bool Update(const LidarSLAMObject& ob, const EKFConfig& cfg,
                double obs_dist = -1.0, int pts = -1) {
        if (!initialized) return false;

        static const int M = 7;
        typedef Eigen::Matrix<double, M, N> HMat;
        typedef Eigen::Matrix<double, M, 1> ZVec;
        typedef Eigen::Matrix<double, M, M> RMat;

        HMat Hmat = HMat::Zero();
        Hmat(0, PX) = Hmat(1, PY) = Hmat(2, PZ) = 1.0;
        Hmat(3, YAW) = 1.0;
        Hmat(4, L) = Hmat(5, W) = Hmat(6, H) = 1.0;

        ZVec z, hx;
        z << ob.optimize_t[3], ob.optimize_t[4], ob.optimize_t[5],
             ob.optimize_t[2],
             ob.measure_lwh[0], ob.measure_lwh[1], ob.measure_lwh[2];
        hx << x[PX], x[PY], x[PZ], x[YAW], x[L], x[W], x[H];
        ZVec y = z - hx;
        y[3] = WrapPi(y[3]);   // 角度残差按最短弧

        // ---- 自适应观测噪声 R ----
        double sp = cfg.sigma_pos, sy = cfg.sigma_yaw, sd = cfg.sigma_dim;
        if (cfg.adaptive_R) {
            double score = std::max(0.05, static_cast<double>(ob.score));
            double fscore = std::min(4.0, std::sqrt(cfg.score_ref / score));  // 置信度低 => R 大
            double fdist  = 1.0 + std::max(0.0, obs_dist) / cfg.dist_ref;     // 距离远 => R 大
            double fpts = 1.0;
            if (pts > 0)
                fpts = std::min(3.0, std::max(0.6, cfg.pts_ref / static_cast<double>(pts)));
            else
                fpts = std::min(3.0, std::max(0.6, std::sqrt(cfg.score_ref / score))); // 点数未知，用置信度代理
            double fdelay = 1.0 + std::fabs(static_cast<double>(ob.detect_delay)) * 3.0; // 框越旧越不可信

            sp *= fscore * fdist * fpts * fdelay;
            sy *= fscore * fdist * fdelay;
            sd *= fscore * fpts;
        }

        RMat R = RMat::Zero();
        R(0, 0) = R(1, 1) = R(2, 2) = sp * sp;
        R(3, 3) = sy * sy;
        R(4, 4) = R(5, 5) = R(6, 6) = sd * sd;

        Eigen::Matrix<double, M, M> S = Hmat * P * Hmat.transpose() + R;
        double nis = static_cast<double>(y.transpose() * S.inverse() * y);

        // ---- 预测与观测一致性检验：新息过大则拒绝（异常/误关联）----
        if (nis > cfg.nis_gate * 1.5)
            return false;
        if (nis > cfg.nis_gate) {
            // 轻度不一致：放大 R 做软降权，而不是完全丢弃
            double scale = nis / cfg.nis_gate;
            R *= scale;
            S = Hmat * P * Hmat.transpose() + R;
        }

        Eigen::Matrix<double, N, M> K = P * Hmat.transpose() * S.inverse();
        x = x + K * y;
        x[YAW] = WrapPi(x[YAW]);
        // Joseph 型协方差更新，数值更稳定
        Mat I = Mat::Identity();
        Mat A = I - K * Hmat;
        P = A * P * A.transpose() + K * R * K.transpose();
        P = 0.5 * (P + P.transpose());

        missed = 0;
        return true;
    }

    // ---- 漏检：仅预测 + 传播不确定性（由 Predict 完成），不喂观测 ----
    void MarkMissed() { ++missed; }

    // ---- 取后验位置/速度/加速度/朝向/尺寸 ----
    void GetState(Eigen::Vector3d& p, Eigen::Vector3d& v, Eigen::Vector3d& a,
                  double& yaw, double& yaw_rate, Eigen::Vector3d& lwh) const {
        p << x[PX], x[PY], x[PZ];
        v << x[VX], x[VY], x[VZ];
        a << x[AX], x[AY], x[AZ];
        yaw = x[YAW];
        yaw_rate = x[YR];
        lwh << x[L], x[W], x[H];
    }

    double Speed2D() const {
        return std::sqrt(x[VX] * x[VX] + x[VY] * x[VY]);
    }

    // 写入 optimize_t 格式 [roll,pitch,yaw,x,y,z]
    void WritePose(std::vector<float>& t) const {
        if (t.size() < 6) t.assign(6, 0.0f);
        t[0] = t[1] = 0.0f;
        t[2] = static_cast<float>(x[YAW]);
        t[3] = static_cast<float>(x[PX]);
        t[4] = static_cast<float>(x[PY]);
        t[5] = static_cast<float>(x[PZ]);
    }

    // ---- 后端联合优化结果反馈到前端（保持时间基准一致）----
    // 【稳定性关键】后端与 EKF 复用同一批检测信息，二者不是独立观测。
    // 旧实现直接 x = x_backend 且 P *= 0.8，每帧形成：
    //   EKF后验 -> 后端初值/先验 -> 后端结果 -> 覆盖EKF -> 下帧外推
    // 的正反馈闭环；同时 P 每帧乘 0.8，约 10 帧后 EKF 极度自信，
    // 检测一跳就被 NIS 拒绝、再突然大修正 —— 这正是"框抖/飘一下又回来"。
    // 新实现：只按 feedback_gain 吸收一小部分偏差，且异常偏差直接忽略，
    // P 完全不收缩（保住 EKF 对真值跳变的纠错能力）。
    void FeedbackFromBackend(double frame, const double* pose /*[yaw,x,y,z]*/,
                             const double* vel /*[vx,vy,vz]*/,
                             const EKFConfig& cfg = EKFConfig()) {
        if (!initialized) return;
        const double g = std::max(0.0, std::min(1.0, cfg.feedback_gain));
        if (g > 0.0) {
            if (pose) {
                const double dx = pose[1] - x[PX];
                const double dy = pose[2] - x[PY];
                const double dz = pose[3] - x[PZ];
                const double dev = std::sqrt(dx*dx + dy*dy + dz*dz);
                if (dev <= cfg.feedback_max_pos) {
                    x[PX] += g * dx;
                    x[PY] += g * dy;
                    x[PZ] += g * dz;
                    x[YAW] = WrapPi(x[YAW] + g * WrapPi(pose[0] - x[YAW]));
                }
            }
            if (vel) {
                const double dvx = vel[0] - x[VX];
                const double dvy = vel[1] - x[VY];
                const double dvz = vel[2] - x[VZ];
                const double dev = std::sqrt(dvx*dvx + dvy*dvy + dvz*dvz);
                if (dev <= cfg.feedback_max_vel) {
                    x[VX] += g * dvx;
                    x[VY] += g * dvy;
                    x[VZ] += g * dvz;
                }
            }
            // 故意不收缩 P：后端反馈不是新息，重复收缩会导致滤波器僵化。
        }
        if (frame > last_frame) last_frame = frame;
    }
};

}  // namespace limot_ekf
