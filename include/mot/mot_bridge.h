#pragma once
// ============================================================================
// MOT bridge: 把 LIMOT 的动态目标跟踪算法（检测框解析 / 关联 / EKF）封装成
// 一个可嵌入 FAST-LIO 进程的轻量模块。纯 Eigen + STL，无 GTSAM / PCL / ROS
// 图优化依赖。
//
// 坐标系（T_A_B = 把 B 系点变换到 A 系）：
//   W = odom/world（FAST-LIO 的 camera_init，state.pos/rot 所在系）
//   L = LiDAR 系（检测框原始坐标系，x 前向 / y 左 / z 上）
//   O = 目标自身系
// 本模块内：
//   pose_inLidar = T_L_O（LiDAR 系下目标位姿，[roll,pitch,yaw,x,y,z]）
//   optimize_t   = T_W_O（map 系下目标位姿），由 ego_T * pose_inLidar 得到
// ============================================================================
#include <tracked_object.h>
#include <structs.h>
#include <ekf_object.h>
#include <Eigen/Core>
#include <Eigen/Geometry>
#include <vector>
#include <deque>
#include <cmath>
#include <algorithm>
#include <cstdint>

class MotBridge {
public:
    Tracker tracker;
    // 逐扫描帧历史（关联需用 (frame_idx,obj_idx) 回溯历史对象）
    std::vector<LidarSLAMFrame, Eigen::aligned_allocator<LidarSLAMFrame>> frames;

    // 配置（对应 params 中 use_ekf / use_bbox_norm 等）
    bool use_ekf = true;
    bool use_union_filter = true;
    bool use_bbox_norm = true;
    float vel_threshold = 0.5f;
    double detect_max_age = 0.6;
    double detect_x_min = -30.0, detect_x_max = 100.0, detect_y_max = 50.0;
    double score_thre = 0.5;

    // ---- 前端动态点剔除用的世界系框（当前帧判定为动态的目标，供配准前滤点）----
    // 判定为动态的目标点不再参与
    // scan-to-map 配准与建图，避免动态点把自车位姿拖偏（自车偏了，所有静态目标
    // 在世界系里都像在动，动态判定就会连环出错）。
    struct DynFilterBox {
        float x = 0, y = 0, z = 0;      // 框中心（map 系，m）
        float yaw = 0;                  // 朝向（map 系）
        float l = 0, w = 0, h = 0;      // 尺寸（m）
        float vx = 0, vy = 0;           // 速度（map 系，m/s），外推到当前扫描时刻
        double stamp = 0.0;             // 该框对应的帧时间戳（秒）
    };
    std::vector<DynFilterBox> dyn_boxes;

    // 已消费的检测帧时间戳：同一帧检测只允许作为一次观测（漏检帧用预测补位），
    // 防止检测滞后又没有新消息时把同一批框重复喂给 EKF（会把速度估计打乱）。
    double last_obs_det_stamp = -1e9;

    // 最近若干帧的 ego 位姿历史 (时间戳, T_W_B)：用于把"检测帧时刻"的框
    // 正确变换到 map 系（检测延迟 > 0 时不能拿当前帧位姿去乘）。
    std::deque<std::pair<double, Eigen::Affine3f>> ego_hist;

    Eigen::Affine3f GetEgoPoseAt(double t) const {
        if (ego_hist.empty()) return Eigen::Affine3f::Identity();
        const std::pair<double, Eigen::Affine3f>* best = &ego_hist.front();
        double best_d = std::fabs(best->first - t);
        for (const auto& kv : ego_hist) {
            double d = std::fabs(kv.first - t);
            if (d < best_d) { best_d = d; best = &kv; }
        }
        return best->second;
    }

    MotBridge() {
        limot_ekf::EKFConfig cfg;
        tracker.SetConfig(true, true, cfg);
        bbox_norm::Config bncfg;
        tracker.SetBBoxNormConfig(true, bncfg);
    }

    void ConfigureTracking(bool _use_ekf, bool _use_union, bool _use_bn,
                   float _vel_thr, double _score_thre,
                   double _xmin, double _xmax, double _ymax, double _max_age,
                   double _sigma_jerk = -1.0) {
        use_ekf = _use_ekf; use_union_filter = _use_union; use_bbox_norm = _use_bn;
        vel_threshold = _vel_thr; score_thre = _score_thre;
        detect_x_min = _xmin; detect_x_max = _xmax; detect_y_max = _ymax;
        detect_max_age = _max_age;
        limot_ekf::EKFConfig cfg;
        if (_sigma_jerk > 0.0) cfg.sigma_jerk = _sigma_jerk;
        tracker.SetConfig(use_ekf, use_union_filter, cfg);
        tracker.SetBBoxNormConfig(use_bbox_norm, bbox_norm::Config());
    }

    // 解析 /detect3d 的 Float64MultiArray.data，生成 LiDAR 系检测框（对应 setFrame）
    // data: [stamp, (type,x,y,z,l,w,h,yaw,score)*N]
    // 返回检测时间戳；无有效框时返回 -1。
    double ParseDetectionArray(const std::vector<double>& data, double cur_stamp,
                           LidarSLAMFrame& out_frame) {
        out_frame = LidarSLAMFrame();
        if (data.empty()) return -1.0;
        double det_stamp = data[0];
        if (std::fabs(cur_stamp - det_stamp) > detect_max_age) return -1.0;

        out_frame.frame_id = static_cast<int>(frames.size());
        out_frame.timestamp = cur_stamp;
        out_frame.optimize_pose = Eigen::Affine3f::Identity(); // 由 ProcessTrackingFrame() 填充

        int ob_num = (static_cast<int>(data.size()) - 1) / 9;
        std::vector<LidarSLAMObject> objects;
        for (int i = 0; i < ob_num; ++i) {
            const double* d = &data[1 + 9 * i];
            int type = static_cast<int>(d[0]);
            float score = static_cast<float>(d[8]);
            if (type != 0) continue;                 // 只跟踪车
            if (score < score_thre) continue;
            float x = static_cast<float>(d[1]);
            float y = static_cast<float>(d[2]);
            float z = static_cast<float>(d[3]);
            if (!(x > detect_x_min && x < detect_x_max &&
                  std::fabs(y) < detect_y_max)) continue;
            float l = static_cast<float>(d[4]);
            float w = static_cast<float>(d[5]);
            float h = static_cast<float>(d[6]);
            if (l < 0.2f || w < 0.2f || h < 0.2f ||
                l > 20.0f || w > 10.0f || h > 10.0f) continue;
            float yaw = static_cast<float>(d[7]);

            LidarSLAMObject ob;
            ob.frame_id = out_frame.frame_id;
            ob.type = type;
            ob.score = score;
            ob.local_xyz[0] = x; ob.local_xyz[1] = y; ob.local_xyz[2] = z;
            ob.measure_lwh[0] = l; ob.measure_lwh[1] = w; ob.measure_lwh[2] = h;
            ob.rotation_zyx[0] = yaw;
            // pose_inLidar = T_L_O = [roll=0,pitch=0,yaw,x,y,z]
            ob.pose_inLidar[0] = 0.0f; ob.pose_inLidar[1] = 0.0f;
            ob.pose_inLidar[2] = yaw;
            ob.pose_inLidar[3] = x; ob.pose_inLidar[4] = y; ob.pose_inLidar[5] = z;
            double delay = cur_stamp - det_stamp;
            delay = std::max(-0.6, std::min(0.6, delay));
            ob.detect_delay = static_cast<float>(delay);
            objects.push_back(ob);
        }
        out_frame.objects = objects;
        return det_stamp;
    }

    // 用 ego 的 map 系位姿把本帧框转到 map 系，并跑关联/EKF（对应 2283-2291）
    // ego_T: T_W_B (map 系下 ego/body 位姿)
    void ProcessTrackingFrame(LidarSLAMFrame& frame, const Eigen::Affine3f& ego_T) {
        frame.optimize_pose = ego_T;
        ego_hist.emplace_back(frame.timestamp, ego_T);
        while (ego_hist.size() > 30) ego_hist.pop_front();
        // T_W_O = T_W_B * T_B_O ; 此处 pose_inLidar 视作 T_B_O（B/L 合一，外参单位）
        // 若检测滞后（detect_delay>0），框属于采集时刻的 LiDAR 帧，必须用采集时刻的
        // ego 位姿做变换；否则会把自车这段位移算成目标运动（静态目标被误判为动态）。
        for (auto& ob : frame.objects) {
            Eigen::Affine3f local_t = Eigen::Affine3f::Identity();
            // ⚠ 注意 Eigen 的组合顺序：T = R * T_mat 的平移分量是 R*t（先转后移），
            // 会把框中心绕 LiDAR 原点按目标自身 yaw 旋转一圈（例如 yaw≈π 的车会跑到
            // 自己身后对称位置，yaw 翻转时框瞬移 2 倍距离）。这里必须直接给出
            // linear=R(yaw)、translation=t，对应 T_B_O = [R(yaw) | t]。
            // （原版 LIMOT 用 pcl::getTransformation(x,y,z,0,0,yaw) 就是这种堆叠方式）
            local_t.linear() = Eigen::AngleAxisf(ob.pose_inLidar[2], Eigen::Vector3f::UnitZ())
                                   .toRotationMatrix();
            local_t.translation() = Eigen::Vector3f(ob.pose_inLidar[3], ob.pose_inLidar[4],
                                                    ob.pose_inLidar[5]);
            Eigen::Affine3f ego_use = ego_T;
            if (ob.detect_delay > 1e-3f) {
                const double t_obs = frame.timestamp - static_cast<double>(ob.detect_delay);
                ego_use = GetEgoPoseAt(t_obs);
            }
            Eigen::Affine3f global_t = ego_use * local_t;
            // Affine3ftovec6f: [roll,pitch,yaw,x,y,z]
            Eigen::Vector3f e = global_t.rotation().eulerAngles(0, 1, 2); // roll,pitch,yaw (ZYX)
            ob.optimize_t[0] = e[0]; ob.optimize_t[1] = e[1]; ob.optimize_t[2] = e[2];
            ob.optimize_t[3] = global_t.translation()[0];
            ob.optimize_t[4] = global_t.translation()[1];
            ob.optimize_t[5] = global_t.translation()[2];
        }
        frames.push_back(frame);
        int flow = static_cast<int>(frames.size()) - 1;
        tracker.AssociateObjects(frames, flow, vel_threshold);

        // 收集本帧判定为动态的目标（世界系 OBB + 速度），供配准前剔除动态点
        dyn_boxes.clear();
        for (const auto& ob : frames[flow].objects) {
            if (!ob.dynamic) continue;

            // ---- 并集模式：展开 ClassifyDynamic 构造的滤波框集合 ----
            // 一致帧：集合内是 B_pred 与 B_obs 两个有向框，各自独立裁点即几何并集
            // （而非取一个外接大框）；漏检/不一致帧：集合内是单个可靠框。
            // 每个框独立进 dyn_boxes，RemoveDynamicPoints 逐框裁点，效果等于对
            // 预测框 ∪ 检测框 的并集区域剔除动态点。
            if (use_union_filter && !ob.bbox_filter_set.empty()) {
                float vx = ob.disp_vx, vy = ob.disp_vy;
                if (ob.ekf_state.size() >= 14) {
                    vx = static_cast<float>(ob.ekf_state[3]);
                    vy = static_cast<float>(ob.ekf_state[4]);
                }
                // bbox_filter_set 内每个框均为 [x,y,z,yaw,l,w,h]，map 系、当前帧时间戳
                for (const auto& bb : ob.bbox_filter_set) {
                    if (bb.size() < 7) continue;
                    DynFilterBox b;
                    b.x = bb[0]; b.y = bb[1]; b.z = bb[2];
                    b.yaw = bb[3];
                    b.l = bb[4]; b.w = bb[5]; b.h = bb[6];
                    if (!(b.l > 0.2f && b.w > 0.2f && b.h > 0.2f)) continue;
                    b.vx = vx; b.vy = vy;
                    b.stamp = frames[flow].timestamp;
                    dyn_boxes.push_back(b);
                }
                continue;
            }

            // ---- 回退：未启用并集或集合为空，沿用原来的 EKF 后验单框 ----
            DynFilterBox b;
            if (ob.ekf_state.size() >= 14) {
                b.x = static_cast<float>(ob.ekf_state[0]);
                b.y = static_cast<float>(ob.ekf_state[1]);
                b.z = static_cast<float>(ob.ekf_state[2]);
                b.vx = static_cast<float>(ob.ekf_state[3]);
                b.vy = static_cast<float>(ob.ekf_state[4]);
                b.yaw = static_cast<float>(ob.ekf_state[9]);
                b.l = static_cast<float>(ob.ekf_state[11]);
                b.w = static_cast<float>(ob.ekf_state[12]);
                b.h = static_cast<float>(ob.ekf_state[13]);
            } else if (ob.bbox_post_valid) {
                b.x = ob.bbox_post[0]; b.y = ob.bbox_post[1]; b.z = ob.bbox_post[2];
                b.yaw = ob.bbox_post[3]; b.l = ob.bbox_post[4]; b.w = ob.bbox_post[5]; b.h = ob.bbox_post[6];
                b.vx = ob.disp_vx; b.vy = ob.disp_vy;
            } else {
                b.x = ob.optimize_t[3]; b.y = ob.optimize_t[4]; b.z = ob.optimize_t[5];
                b.yaw = ob.optimize_t[2];
                b.l = ob.measure_lwh[0]; b.w = ob.measure_lwh[1]; b.h = ob.measure_lwh[2];
                b.vx = ob.disp_vx; b.vy = ob.disp_vy;
            }
            if (!(b.l > 0.2f && b.w > 0.2f && b.h > 0.2f)) continue;
            b.stamp = frames[flow].timestamp;
            dyn_boxes.push_back(b);
        }
    }

    // 无检测帧：仍推进帧序列（漏检预测由 AssociateObjects 处理）
    void ProcessEmptyFrame(double cur_stamp, const Eigen::Affine3f& ego_T) {
        LidarSLAMFrame f;
        f.frame_id = static_cast<int>(frames.size());
        f.timestamp = cur_stamp;
        ProcessTrackingFrame(f, ego_T);
    }

    // 取某目标更新前的预测先验（供辅助观测）
    bool GetPredictionPrior(int id, double& stamp, Eigen::Matrix<double,14,1>& x,
                  Eigen::Matrix<double,14,14>& P) const {
        return tracker.GetPredictionPrior(id, stamp, x, P);
    }
    std::vector<int> GetValidPriorTrackIds() const { return tracker.GetValidPriorTrackIds(); }
};
