#pragma once
#include <iostream>
#include <vector>
#include <Eigen/Core>
#include <Eigen/Geometry>
#include <string>
#include <utility>

struct LidarSLAMObject {
public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

    int flag1 = -1;// whether to add a pose prior
  int flag2 = -1;// whether to add a pose change prior

  int object_id = -1;
  int frame_id = -1;
  int obj_status = -1;
  int type = -1;
  std::vector<float> local_xyz{ 0,0,0 };
  std::vector<float> rotation_zyx{ 0,0,0 };
  std::vector<float> measure_lwh{ 0,0,0 };
  float pose_inLidar[6] = { 0,0,0,0,0,0 }; //roll pitch yaw x y z
  int dynamic = false;
  bool initialized = false;
  float score = 0;
  std::vector<float> optimize_t{ 0,0,0,0,0,0 };//roll pitch yaw x y z
  // 该检测框的时间戳与当前激光帧时间戳之差（秒）。>0 表示框是"过去"的观测，
  // 显示时需要按延迟补偿外推，否则 RViz 里的框会明显落在目标后面。
  float detect_delay = 0.0f;
  // 补偿延迟后的显示位姿（roll pitch yaw x y z，全局 map 系）。
  // 由 AssociateObjects() 用跟踪速度外推得到，仅用于可视化，不参与优化。
  std::vector<float> disp_t{ 0,0,0,0,0,0 };
  std::vector<float> disp_lwh{ 0,0,0 }; // RViz display-smoothed dimensions [l,w,h]
  // 跟踪估计的平面速度（m/s，map 系）。用于"检测帧率低于建图帧率"时，
  // 在没有新检测的激光帧上把框外推到当前时刻再画。
  float disp_vx = 0.0f;
  float disp_vy = 0.0f;
  std::vector<float> v_t{ 0,0,0,0,0,0 };
  double velocity = 0;
  int vertex_id = -1;

  // ---------------- 改进模块新增字段 ----------------
  // 统一的框表示：[x, y, z, yaw, l, w, h]，全部在 map 系、当前激光帧时间戳下。
  //   B_pred : 由上一帧后验状态（EKF/曲线）预测到当前帧的框
  //   B_obs  : 当前帧关联成功的实际检测框（若漏检则无效）
  //   B_post : EKF 观测更新后的后验框（下一帧预测的基础）
  //   B_filter: 实际用于动态点剔除的区域（pred ∪ obs 的真实空间并集，
  //              实现为多个独立有向框，见 filterDynamicpoints）
  bool  bbox_pred_valid = false, bbox_obs_valid = false, bbox_post_valid = false;
  std::vector<float> bbox_pred{ 0,0,0,0,0,0,0 };
  std::vector<float> bbox_obs { 0,0,0,0,0,0,0 };
  std::vector<float> bbox_post{ 0,0,0,0,0,0,0 };
  // 滤波框集合：一组 [x,y,z,yaw,l,w,h] 有向框，取空间并集逐个裁点。
  std::vector<std::vector<float>> bbox_filter_set;
  double bbox_stamp = 0.0;      // 框统一到的时间戳（当前激光帧）
  // EKF 状态（前端估计，供后端作为初值使用）
  std::vector<double> ekf_state;   // 14 维 [p(3),v(3),a(3),yaw,yr,lwh(3)]
  float  ekf_speed = 0.0f;         // EKF 水平速度 m/s
  // 后端联合优化后的速度（显式优化变量），反馈给前端用
  std::vector<double> graph_velocity;  // [vx,vy,vz]
  int vertex_id_velocity = -1;   // 速度显式变量节点 id
  int edge_id_link_2velocity = -1;
  int edge_id_link_velocity_smooth = -1;

  // ---- 几何一致性改进（本轮）----
  int vertex_id_size = -1;        // 跨帧共享尺寸变量 S=[l,w,h] 的节点 id
  int edge_id_size_obs = -1;      // 本帧尺寸观测因子 id（滑窗删除时配对移除）
  std::vector<float> bbox_norm_lwh;  // 前端规范化后的检测 [l,w,h]（原始观测，不回写）
  std::vector<float> size_opt_lwh;   // 后端跨帧共享尺寸变量的优化结果 [l,w,h]
  float bbox_norm_yaw = 0.0f;        // 规范化后的 map 系 yaw
  bool  bbox_norm_applied = false;   // 本帧是否发生了表示规范化
  int   bbox_norm_swap = 0;          // 0/1：是否交换了 l/w（并转 ±90°）
  int   bbox_norm_flip = 0;          // 0/1：是否修正了 180° 前后方向歧义

  int edge_id_link_frame_pose = -1;
  bool associated = false;
  std::pair<int, int> associated_object_last = std::make_pair(-1, -1);
  std::pair<int, int> associated_object_next = std::make_pair(-1, -1);
  int vertex_id_pose_change = -1;
  int edge_id_link_2object_with_pose_change = -1;
  bool continuous_associated = false; // Whether continuously associated (three frames and more)
  int edge_id_link_2pose_change = -1;

};

struct LidarSLAMFrame {
public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
    int frame_id = -1;                 // monotonically increasing processed-scan id
    double timestamp = 0.0;             // LiDAR timestamp in seconds
  Eigen::Affine3f optimize_pose = Eigen::Affine3f::Identity();
  int vertex_local_id = -1;
  int vertex_global_id = -1;
  int edge_local_id = -1;
  std::vector<LidarSLAMObject> objects;
};

struct LidarPoint {
  float x;
  float y;
  float z;
  float intensity;
  int32_t time_offset;
  LidarPoint() {
    x = 0;
    y = 0;
    z = 0;
    intensity = 0;
    time_offset = 0;
  }
  LidarPoint(float _x, float _y, float _z, float _intensity) {
    x = _x;
    y = _y;
    z = _z;
    intensity = _intensity;
    time_offset = 0;
  }
  LidarPoint(float _x, float _y, float _z, float _intensity,
    int32_t _time_offset) {
    x = _x;
    y = _y;
    z = _z;
    intensity = _intensity;
    time_offset = _time_offset;
  }
};

struct OneFrame {
  int64_t timestamp;
  std::vector<LidarPoint> frame_data;
};

