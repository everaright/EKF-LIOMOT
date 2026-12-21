#pragma once
#include <iostream>
#include <vector>
#include <Eigen/Core>
#include <Eigen/Geometry>
#include <string>
#include <utility>

// 单个检测/跟踪目标（MOT 前端数据结构）
struct LidarSLAMObject {
public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW

  int object_id = -1;
  int frame_id = -1;
  int type = -1;
  std::vector<float> local_xyz{ 0,0,0 };        // LiDAR 系检测中心
  std::vector<float> rotation_zyx{ 0,0,0 };     // LiDAR 系检测框 yaw（rpy 占位）
  std::vector<float> measure_lwh{ 0,0,0 };      // 检测框尺寸 [l,w,h]
  float pose_inLidar[6] = { 0,0,0,0,0,0 };      // T_L_O = [roll,pitch,yaw,x,y,z]
  int dynamic = false;                          // 动态/静态判定（滞回后）
  bool initialized = false;                     // 跟踪是否已初始化
  float score = 0;

  std::vector<float> optimize_t{ 0,0,0,0,0,0 }; // map 系位姿 [roll,pitch,yaw,x,y,z]

  // 检测框相对当前激光帧的时间戳滞后（秒）。>0 表示框来自"过去"的观测。
  float detect_delay = 0.0f;

  // 补偿延迟后的显示位姿（roll pitch yaw x y z，map 系），仅用于可视化。
  std::vector<float> disp_t{ 0,0,0,0,0,0 };
  std::vector<float> disp_lwh{ 0,0,0 };         // RViz 平滑后的尺寸 [l,w,h]
  // 跟踪估计的平面速度（m/s，map 系），用于无新检测帧外推显示框。
  float disp_vx = 0.0f;
  float disp_vy = 0.0f;
  double velocity = 0;

  // 统一的框表示 [x,y,z,yaw,l,w,h]，map 系、当前激光帧时间戳下：
  //   bbox_pred : 上一帧后验预测到当前帧的框
  //   bbox_obs  : 当前帧实际关联到的检测框
  //   bbox_post : EKF 观测更新后的后验框
  bool  bbox_pred_valid = false, bbox_obs_valid = false, bbox_post_valid = false;
  std::vector<float> bbox_pred{ 0,0,0,0,0,0,0 };
  std::vector<float> bbox_obs { 0,0,0,0,0,0,0 };
  std::vector<float> bbox_post{ 0,0,0,0,0,0,0 };
  // 动态点剔除用的有向框集合（预测/观测/后验决定的保守并集）
  std::vector<std::vector<float>> bbox_filter_set;
  double bbox_stamp = 0.0;

  // EKF 状态快照（供动态点剔除与显示使用）
  std::vector<double> ekf_state;   // 14 维 [p(3),v(3),a(3),yaw,yr,lwh(3)]
  float ekf_speed = 0.0f;          // EKF 水平速度 m/s

  // 包围框表示规范化记录（解决 180°/90° 表示歧义）
  std::vector<float> bbox_norm_lwh;  // 规范化后的检测 [l,w,h]
  float bbox_norm_yaw = 0.0f;        // 规范化后的 map 系 yaw
  bool  bbox_norm_applied = false;
  int   bbox_norm_swap = 0;          // 0/1：是否交换 l/w（并转 ±90°）
  int   bbox_norm_flip = 0;          // 0/1：是否修正 180° 前后方向歧义

  bool associated = false;
  std::pair<int, int> associated_object_last = std::make_pair(-1, -1);
  std::pair<int, int> associated_object_next = std::make_pair(-1, -1);
  bool continuous_associated = false; // 是否连续 3 帧以上关联
};

struct LidarSLAMFrame {
public:
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
  int frame_id = -1;                          // 递增的已处理扫描帧号
  double timestamp = 0.0;                     // LiDAR 时间戳（秒）
  Eigen::Affine3f optimize_pose = Eigen::Affine3f::Identity();
  std::vector<LidarSLAMObject> objects;
};
