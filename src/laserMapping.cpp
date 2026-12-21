// This is an advanced implementation of the algorithm described in the
// following paper:
//   J. Zhang and S. Singh. LOAM: Lidar Odometry and Mapping in Real-time.
//     Robotics: Science and Systems Conference (RSS). Berkeley, CA, July 2014.

// Modifier: Livox               dev@livoxtech.com

// Copyright 2013, Ji Zhang, Carnegie Mellon University
// Further contributions copyright (c) 2016, Southwest Research Institute
// All rights reserved.
//
// Redistribution and use in source and binary forms, with or without
// modification, are permitted provided that the following conditions are met:
//
// 1. Redistributions of source code must retain the above copyright notice,
//    this list of conditions and the following disclaimer.
// 2. Redistributions in binary form must reproduce the above copyright notice,
//    this list of conditions and the following disclaimer in the documentation
//    and/or other materials provided with the distribution.
// 3. Neither the name of the copyright holder nor the names of its
//    contributors may be used to endorse or promote products derived from this
//    software without specific prior written permission.
//
// THIS SOFTWARE IS PROVIDED BY THE COPYRIGHT HOLDERS AND CONTRIBUTORS "AS IS"
// AND ANY EXPRESS OR IMPLIED WARRANTIES, INCLUDING, BUT NOT LIMITED TO, THE
// IMPLIED WARRANTIES OF MERCHANTABILITY AND FITNESS FOR A PARTICULAR PURPOSE
// ARE DISCLAIMED. IN NO EVENT SHALL THE COPYRIGHT HOLDER OR CONTRIBUTORS BE
// LIABLE FOR ANY DIRECT, INDIRECT, INCIDENTAL, SPECIAL, EXEMPLARY, OR
// CONSEQUENTIAL DAMAGES (INCLUDING, BUT NOT LIMITED TO, PROCUREMENT OF
// SUBSTITUTE GOODS OR SERVICES; LOSS OF USE, DATA, OR PROFITS; OR BUSINESS
// INTERRUPTION) HOWEVER CAUSED AND ON ANY THEORY OF LIABILITY, WHETHER IN
// CONTRACT, STRICT LIABILITY, OR TORT (INCLUDING NEGLIGENCE OR OTHERWISE)
// ARISING IN ANY WAY OUT OF THE USE OF THIS SOFTWARE, EVEN IF ADVISED OF THE
// POSSIBILITY OF SUCH DAMAGE.
#include <omp.h>
#include <mutex>
#include <math.h>
#include <thread>
#include <fstream>
#include <csignal>
#include <unistd.h>
#include <so3_math.h>
#include <ros/ros.h>
#include <Eigen/Core>
#include "IMU_Processing.hpp"
#include <nav_msgs/Odometry.h>
#include <nav_msgs/Path.h>
#include <visualization_msgs/Marker.h>
#include <visualization_msgs/MarkerArray.h>
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/io/pcd_io.h>
#include <sensor_msgs/PointCloud2.h>
#include <tf/transform_datatypes.h>
#include <tf/transform_broadcaster.h>
#include <geometry_msgs/Vector3.h>
#include "preprocess.h"
#include <ikd-Tree/ikd_Tree.h>
#include <mot/mot_bridge.h>
#include <mot/dyn_aiding.h>
#include <std_msgs/Float64MultiArray.h>

#define INIT_TIME           (0.1)
#define LASER_POINT_COV     (0.001)
#define MAXN                (720000)
#define PUBFRAME_PERIOD     (20)

/*** Time Log Variables ***/
double kdtree_incremental_time = 0.0, kdtree_search_time = 0.0, kdtree_delete_time = 0.0;
double T1[MAXN], s_plot[MAXN], s_plot2[MAXN], s_plot3[MAXN], s_plot4[MAXN], s_plot5[MAXN], s_plot6[MAXN], s_plot7[MAXN], s_plot8[MAXN], s_plot9[MAXN], s_plot10[MAXN], s_plot11[MAXN];
double match_time = 0, solve_time = 0, solve_const_H_time = 0;
int    kdtree_size_st = 0, kdtree_size_end = 0, add_point_size = 0, kdtree_delete_counter = 0;
bool   runtime_pos_log = false, pcd_save_en = false, time_sync_en = false;
/**************************/

float res_last[100000] = {0.0};
float DET_RANGE = 300.0f;
const float MOV_THRESHOLD = 1.5f;

mutex mtx_buffer;
condition_variable sig_buffer;

string root_dir = ROOT_DIR;
string map_file_path, lid_topic, imu_topic;

double res_mean_last = 0.05, total_residual = 0.0;
double last_timestamp_lidar = 0, last_timestamp_imu = -1.0;
double gyr_cov = 0.1, acc_cov = 0.1, b_gyr_cov = 0.0001, b_acc_cov = 0.0001;
double filter_size_corner_min = 0, filter_size_surf_min = 0, filter_size_map_min = 0, fov_deg = 0;
double cube_len = 0, HALF_FOV_COS = 0, FOV_DEG = 0, total_distance = 0, lidar_end_time = 0, first_lidar_time = 0.0;
int    effct_feat_num = 0, time_log_counter = 0, scan_count = 0, publish_count = 0;
int    iterCount = 0, feats_down_size = 0, NUM_MAX_ITERATIONS = 0, laserCloudValidNum = 0;
bool   point_selected_surf[100000] = {0};
bool   lidar_pushed, flg_reset, flg_exit = false, flg_EKF_inited;
bool   scan_pub_en = false, dense_pub_en = false, scan_body_pub_en = false;
double viz_voxel_size = 0.0;   // 发布给 RViz 的 /cloud_registered 额外体素降采样边长(m)，0=不降采样

vector<vector<int>>  pointSearchInd_surf; 
vector<BoxPointType> cub_needrm;
vector<PointVector>  Nearest_Points; 
vector<double>       extrinT(3, 0.0);
vector<double>       extrinR(9, 0.0);
deque<double>                     time_buffer;
deque<PointCloudXYZI::Ptr>        lidar_buffer;
deque<sensor_msgs::Imu::ConstPtr> imu_buffer;

PointCloudXYZI::Ptr featsFromMap(new PointCloudXYZI());
PointCloudXYZI::Ptr feats_undistort(new PointCloudXYZI());
PointCloudXYZI::Ptr feats_down_body(new PointCloudXYZI());
PointCloudXYZI::Ptr feats_down_world(new PointCloudXYZI());
PointCloudXYZI::Ptr normvec(new PointCloudXYZI(100000, 1));
PointCloudXYZI::Ptr laserCloudOri(new PointCloudXYZI(100000, 1));
PointCloudXYZI::Ptr corr_normvect(new PointCloudXYZI(100000, 1));
PointCloudXYZI::Ptr _featsArray;

pcl::VoxelGrid<PointType> downSizeFilterSurf;
pcl::VoxelGrid<PointType> downSizeFilterMap;
pcl::VoxelGrid<PointType> vizFilter;

KD_TREE<PointType> ikdtree;

// ---- 动态目标跟踪模块（轻量、纯 Eigen，无图优化）----
MotBridge g_mot;
bool g_mot_enable = true;
// ---- 纯前端动态点剔除（配准前把动态目标框内的点剔掉，不参与 scan-to-map 与建图）----
// 对应原版 LIMOT 的 dynamBoxBuf 回路。不滤点时移动物体会把自车位姿拖偏，
// 进而让所有静态目标在世界系里看起来在动（动态误判的连锁根源）。
bool   g_dyn_filter_enable = true;
double g_dyn_filter_margin = 0.45;   // 框平面外扩(m)，吸收检测框中心/朝向与位姿误差
double g_dyn_filter_zmargin = 0.35;  // 垂直外扩(m)
bool   g_det_dedup = true;           // 同一帧检测只消费一次（漏检帧走预测）
int    g_dyn_filter_total = 0;
// ============================================================================
// 动态目标反哺 ego 里程计（moving landmarks，默认开启）
//   MOT 持有的目标状态（带世界系速度/加速度/角速度的运动模型）与当前检测框
//   构成一条相对位姿观测：ego 位姿必须让"检测框在 body 系的位置/朝向"与
//   "目标先验回推到检测时刻的世界位姿" 一致。与静态点面残差一起进入同一
//   IEKF 迭代更新（同一测量向量联合更新），而非事后修正。
// 安全设计：
//   * 只用当前帧关联成功、已确认（initialized）且 NIS 通过门控的目标；
//   * 观测噪声 R = 检测噪声(随置信度/距离/时延放大) + 目标先验协方差 P_t
//     （位置/朝向预测越不确定，权重越低；速度/转弯机动大时自动降权）；
//   * 权重随静态有效特征数自适应：静态约束充足时温和参与，周围全是车、
//     静态特征稀少时自动提高动态观测权重（最多 g_dyn_aid_w_max 倍）；
//   * 时延补偿：检测框按 ego 预测相对运动 + 目标速度/角速度回推到同一时刻。
// ============================================================================
struct DynAidMeas {
    Eigen::Matrix4d Z_B_O = Eigen::Matrix4d::Identity();      // 当前 body 系检测框（已做相对运动补偿）
    Eigen::Matrix4d T_W_O_tobs = Eigen::Matrix4d::Identity(); // 目标先验回推到检测时刻 t_obs
    Eigen::Vector3d R = Eigen::Vector3d(0.1, 0.1, 0.05);      // [Rx,Ry,Ryaw] 有效测量方差
    double nis = 0.0;                                         // 预测位姿处新息卡方
    int id = -1;
    float score = 0.0f;
};
std::vector<DynAidMeas> g_dyn_meas;        // 本帧实际注入 IEKF 的观测（已过门控/排序/限流）
int    g_dyn_cand_last = 0;                // 本帧通过门控的候选数
int    g_dyn_used_last = 0;                // 本帧注入目标数
int    g_dyn_rows_last = 0;                // 本次迭代拼入的残差行数
int    g_dyn_reject_total = 0;             // 累计被 NIS 拒绝的候选
long   g_dyn_used_total = 0;               // 累计注入的目标观测数
double g_dyn_w_last = 1.0;                 // 本帧静态稀缺度权重
double g_dyn_nis_mean_last = 0.0;          // 本帧入选观测平均 NIS

bool   g_dyn_aid_enable = true;            // 默认开启（与设计理念一致：动态目标反哺里程计）
int    g_dyn_aid_max_targets = 6;          // 单帧最多使用的目标数（每个 3 行：x,y,yaw）
double g_dyn_aid_sigma_pos = 0.25;         // 检测框位置噪声基值(m)
double g_dyn_aid_sigma_yaw = 0.12;         // 检测框朝向噪声基值(rad)
double g_dyn_aid_nis_gate = 13.82;         // 2 自由度卡方门限（99.9%）；启用 yaw 时为 16.27(3dof)
double g_dyn_aid_nis_soft = 6.25;          // 2 自由度软门限（90%）；NIS 超过后按 nis/soft 放大 R（鲁棒降权）
double g_dyn_aid_static_ref = 120.0;       // 静态有效特征参考数：低于它时动态权重>1
double g_dyn_aid_static_exp = 0.5;         // 静态稀缺度指数
double g_dyn_aid_w_min = 0.60;             // 动态观测最小权重（静态特征很多时）
double g_dyn_aid_w_max = 2.50;             // 动态观测最大权重（静态特征很少时）
double g_dyn_aid_cov_scale = 1.0;          // 目标先验协方差计入 R 的比例(0~1)
double g_dyn_aid_min_score = 0.5;          // 参与反哺的最低检测置信度
double g_dyn_aid_min_dist = 2.0;           // 近处极小框(噪声大)过滤:m
double g_dyn_aid_max_dist = 70.0;          // 太远的目标位姿误差大:m
// 默认只用位置约束 [dx,dy]（2 行/目标）：目标 yaw 框存在 180° 前后歧义、远距朝向
// 噪声大，强行约束会把 ego 航向整体拧偏（实测 dev 2° / 红框世界位置偏 ~1m）；
// 多个不同方位的目标位置约束通过力臂雅可比已经能约束 ego 朝向，故 yaw 默认关闭。
bool   g_dyn_aid_use_yaw = false;
bool   g_dyn_dbg_obs = false;              // 调试：逐条打印选中的反哺观测（默认关）
// 是否允许动态观测直接修正 ego 旋转（默认 false）。
// 实测：目标先验存在 Along/Cross-track 系统新息（机动/弯道模型误差），而 FAST-LIO 的
// 位置协方差远小于航向协方差（Ppos ~1e-5 vs Pyaw ~1e-3），若保留旋转雅可比，IEKF 会
// 用"转车头"来吸收目标新息，30s 累积 ~3~4° 航向漂移（静态点仍把位置拉住，ATE 看着正常
// 但目标世界位置偏 ~1m）。因此动态目标只反哺平移（H 旋转列置零），航向仍由静态点面/
// IMU 约束；等静态特征真的稀缺时可通过参数显式打开。
bool   g_dyn_aid_update_yaw = false;
// 检测框单槽缓存 + 锁（异步检测器 /detect3d）
std::mutex g_det_mtx;
std::vector<double> g_det_data;
double g_det_stamp = -1.0;
ros::Subscriber g_sub_det;

void DetectionCallback(const std_msgs::Float64MultiArray::ConstPtr& msg) {
    if (!g_mot_enable) return;
    std::lock_guard<std::mutex> lk(g_det_mtx);
    g_det_data = msg->data;
    g_det_stamp = ros::Time::now().toSec();
}

// state_ikfom -> SE(3) 变换矩阵 T_W_B（IMU body）
inline Eigen::Matrix4d StateToWorldTransform(const state_ikfom& s) {
    Eigen::Matrix4d T = Eigen::Matrix4d::Identity();
    T.topLeftCorner<3,3>() = s.rot.toRotationMatrix().cast<double>();
    T.topRightCorner<3,1>() << s.pos(0), s.pos(1), s.pos(2);
    return T;
}

// ---- 动态目标框可视化（RViz MarkerArray；替代原 LIMOT visualizeDynamicBoxes）----
// 话题沿用 /limot/mapping/dynamic_boxes；红色=已判定动态，蓝灰=已跟踪但未过速度阈值。
// 检测框在 map 系（optimize_t / disp_t 均为 map 系 [roll,pitch,yaw,x,y,z]）。
ros::Publisher g_pub_dyn_boxes;
std::vector<LidarSLAMObject> g_disp_objs;
double g_disp_t = -1.0;

void PublishDynamicBoxes(const std::vector<LidarSLAMObject>& src, double now_ts,
                         const ros::Time& stamp) {
    if (!g_pub_dyn_boxes) return;
    if (!src.empty()) {
        g_disp_objs = src;
        g_disp_t = now_ts;
    }
    double elapsed = (g_disp_t >= 0.0) ? (now_ts - g_disp_t) : 1e9;
    if (elapsed < 0.0) elapsed = 0.0;
    const bool holding = elapsed > 1e-3;
    if (elapsed > 0.8) { g_disp_objs.clear(); g_disp_t = -1.0; }

    visualization_msgs::MarkerArray arr;
    visualization_msgs::Marker del;
    del.header.frame_id = "camera_init";
    del.header.stamp = stamp;
    del.action = visualization_msgs::Marker::DELETEALL;
    arr.markers.push_back(del);

    for (const auto& ob : g_disp_objs) {
        if (ob.object_id < 0 || ob.optimize_t.size() < 6) continue;
        // 只显示红框：跳过未判定为动态的框（静止/未达速度阈值），避免蓝灰框干扰
        if (!ob.dynamic) continue;
        const std::vector<float>& dims =
            (ob.disp_lwh.size() >= 3 && ob.disp_lwh[0] > 0.2f &&
             ob.disp_lwh[1] > 0.2f && ob.disp_lwh[2] > 0.2f)
                ? ob.disp_lwh : ob.measure_lwh;
        if (dims.size() < 3) continue;
        const float l = dims[0], w = dims[1], h = dims[2];
        if (l < 0.2f || w < 0.2f || h < 0.2f || l > 20.f || w > 10.f || h > 10.f) continue;

        const std::vector<float>& show = (ob.disp_t.size() >= 6) ? ob.disp_t : ob.optimize_t;
        float px = show[3], py = show[4], pz = show[5];
        const float yaw = show[2];
        if (holding) {
            float sx = ob.disp_vx * static_cast<float>(elapsed);
            float sy = ob.disp_vy * static_cast<float>(elapsed);
            const float sn = std::sqrt(sx * sx + sy * sy);
            if (sn > 1.5f) { sx *= 1.5f / sn; sy *= 1.5f / sn; }
            px += sx; py += sy;
        }

        visualization_msgs::Marker box;
        box.header.frame_id = "camera_init";
        box.header.stamp = stamp;
        box.ns = ob.dynamic ? "dynamic_boxes" : "static_boxes";
        box.id = ob.object_id;
        box.action = visualization_msgs::Marker::ADD;
        box.type = visualization_msgs::Marker::CUBE;
        box.lifetime = ros::Duration(0.7);
        box.pose.position.x = px;
        box.pose.position.y = py;
        box.pose.position.z = pz;
        box.pose.orientation.x = 0.0;
        box.pose.orientation.y = 0.0;
        box.pose.orientation.z = std::sin(yaw / 2.0f);
        box.pose.orientation.w = std::cos(yaw / 2.0f);
        box.scale.x = l; box.scale.y = w; box.scale.z = h;
        if (ob.dynamic) { box.color.r = 0.95f; box.color.g = 0.15f; box.color.b = 0.15f; }
        else            { box.color.r = 0.55f; box.color.g = 0.65f; box.color.b = 0.75f; }
        box.color.a = 0.55f;
        arr.markers.push_back(box);
    }
    g_pub_dyn_boxes.publish(arr);
}

V3F XAxisPoint_body(LIDAR_SP_LEN, 0.0, 0.0);
V3F XAxisPoint_world(LIDAR_SP_LEN, 0.0, 0.0);
V3D euler_cur;
V3D position_last(Zero3d);
V3D Lidar_T_wrt_IMU(Zero3d);
M3D Lidar_R_wrt_IMU(Eye3d);

/*** EKF inputs and output ***/
MeasureGroup Measures;
esekfom::esekf<state_ikfom, 12, input_ikfom> kf;
state_ikfom state_point;
vect3 pos_lid;

nav_msgs::Path path;
nav_msgs::Odometry odomAftMapped;
geometry_msgs::Quaternion geoQuat;
geometry_msgs::PoseStamped msg_body_pose;

shared_ptr<Preprocess> p_pre(new Preprocess());
shared_ptr<ImuProcess> p_imu(new ImuProcess());

void SigHandle(int sig)
{
    flg_exit = true;
    ROS_WARN("catch sig %d", sig);
    sig_buffer.notify_all();
}

inline void dump_lio_state_to_log(FILE *fp)  
{
    V3D rot_ang(Log(state_point.rot.toRotationMatrix()));
    fprintf(fp, "%lf ", Measures.lidar_beg_time - first_lidar_time);
    fprintf(fp, "%lf %lf %lf ", rot_ang(0), rot_ang(1), rot_ang(2));                   // Angle
    fprintf(fp, "%lf %lf %lf ", state_point.pos(0), state_point.pos(1), state_point.pos(2)); // Pos  
    fprintf(fp, "%lf %lf %lf ", 0.0, 0.0, 0.0);                                        // omega  
    fprintf(fp, "%lf %lf %lf ", state_point.vel(0), state_point.vel(1), state_point.vel(2)); // Vel  
    fprintf(fp, "%lf %lf %lf ", 0.0, 0.0, 0.0);                                        // Acc  
    fprintf(fp, "%lf %lf %lf ", state_point.bg(0), state_point.bg(1), state_point.bg(2));    // Bias_g  
    fprintf(fp, "%lf %lf %lf ", state_point.ba(0), state_point.ba(1), state_point.ba(2));    // Bias_a  
    fprintf(fp, "%lf %lf %lf ", state_point.grav[0], state_point.grav[1], state_point.grav[2]); // Bias_a  
    fprintf(fp, "\r\n");  
    fflush(fp);
}

void pointBodyToWorld_ikfom(PointType const * const pi, PointType * const po, state_ikfom &s)
{
    V3D p_body(pi->x, pi->y, pi->z);
    V3D p_global(s.rot * (s.offset_R_L_I*p_body + s.offset_T_L_I) + s.pos);

    po->x = p_global(0);
    po->y = p_global(1);
    po->z = p_global(2);
    po->intensity = pi->intensity;
}


void pointBodyToWorld(PointType const * const pi, PointType * const po)
{
    V3D p_body(pi->x, pi->y, pi->z);
    V3D p_global(state_point.rot * (state_point.offset_R_L_I*p_body + state_point.offset_T_L_I) + state_point.pos);

    po->x = p_global(0);
    po->y = p_global(1);
    po->z = p_global(2);
    po->intensity = pi->intensity;
}

template<typename T>
void pointBodyToWorld(const Matrix<T, 3, 1> &pi, Matrix<T, 3, 1> &po)
{
    V3D p_body(pi[0], pi[1], pi[2]);
    V3D p_global(state_point.rot * (state_point.offset_R_L_I*p_body + state_point.offset_T_L_I) + state_point.pos);

    po[0] = p_global(0);
    po[1] = p_global(1);
    po[2] = p_global(2);
}

void RGBpointBodyToWorld(PointType const * const pi, PointType * const po)
{
    V3D p_body(pi->x, pi->y, pi->z);
    V3D p_global(state_point.rot * (state_point.offset_R_L_I*p_body + state_point.offset_T_L_I) + state_point.pos);

    po->x = p_global(0);
    po->y = p_global(1);
    po->z = p_global(2);
    po->intensity = pi->intensity;
}

void RGBpointBodyLidarToIMU(PointType const * const pi, PointType * const po)
{
    V3D p_body_lidar(pi->x, pi->y, pi->z);
    V3D p_body_imu(state_point.offset_R_L_I*p_body_lidar + state_point.offset_T_L_I);

    po->x = p_body_imu(0);
    po->y = p_body_imu(1);
    po->z = p_body_imu(2);
    po->intensity = pi->intensity;
}

void points_cache_collect()
{
    PointVector points_history;
    ikdtree.acquire_removed_points(points_history);
    for (int i = 0; i < points_history.size(); i++) _featsArray->push_back(points_history[i]);
}

BoxPointType LocalMap_Points;
bool Localmap_Initialized = false;
void lasermap_fov_segment()
{
    cub_needrm.clear();
    kdtree_delete_counter = 0;
    kdtree_delete_time = 0.0;    
    pointBodyToWorld(XAxisPoint_body, XAxisPoint_world);
    V3D pos_LiD = pos_lid;
    if (!Localmap_Initialized){
        for (int i = 0; i < 3; i++){
            LocalMap_Points.vertex_min[i] = pos_LiD(i) - cube_len / 2.0;
            LocalMap_Points.vertex_max[i] = pos_LiD(i) + cube_len / 2.0;
        }
        Localmap_Initialized = true;
        return;
    }
    float dist_to_map_edge[3][2];
    bool need_move = false;
    for (int i = 0; i < 3; i++){
        dist_to_map_edge[i][0] = fabs(pos_LiD(i) - LocalMap_Points.vertex_min[i]);
        dist_to_map_edge[i][1] = fabs(pos_LiD(i) - LocalMap_Points.vertex_max[i]);
        if (dist_to_map_edge[i][0] <= MOV_THRESHOLD * DET_RANGE || dist_to_map_edge[i][1] <= MOV_THRESHOLD * DET_RANGE) need_move = true;
    }
    if (!need_move) return;
    BoxPointType New_LocalMap_Points, tmp_boxpoints;
    New_LocalMap_Points = LocalMap_Points;
    float mov_dist = max((cube_len - 2.0 * MOV_THRESHOLD * DET_RANGE) * 0.5 * 0.9, double(DET_RANGE * (MOV_THRESHOLD -1)));
    for (int i = 0; i < 3; i++){
        tmp_boxpoints = LocalMap_Points;
        if (dist_to_map_edge[i][0] <= MOV_THRESHOLD * DET_RANGE){
            New_LocalMap_Points.vertex_max[i] -= mov_dist;
            New_LocalMap_Points.vertex_min[i] -= mov_dist;
            tmp_boxpoints.vertex_min[i] = LocalMap_Points.vertex_max[i] - mov_dist;
            cub_needrm.push_back(tmp_boxpoints);
        } else if (dist_to_map_edge[i][1] <= MOV_THRESHOLD * DET_RANGE){
            New_LocalMap_Points.vertex_max[i] += mov_dist;
            New_LocalMap_Points.vertex_min[i] += mov_dist;
            tmp_boxpoints.vertex_max[i] = LocalMap_Points.vertex_min[i] + mov_dist;
            cub_needrm.push_back(tmp_boxpoints);
        }
    }
    LocalMap_Points = New_LocalMap_Points;

    points_cache_collect();
    double delete_begin = omp_get_wtime();
    if(cub_needrm.size() > 0) kdtree_delete_counter = ikdtree.Delete_Point_Boxes(cub_needrm);
    kdtree_delete_time = omp_get_wtime() - delete_begin;
}

void standard_pcl_cbk(const sensor_msgs::PointCloud2::ConstPtr &msg) 
{
    mtx_buffer.lock();
    scan_count ++;
    double preprocess_start_time = omp_get_wtime();
    if (msg->header.stamp.toSec() < last_timestamp_lidar)
    {
        ROS_ERROR("lidar loop back, clear buffer");
        lidar_buffer.clear();
    }

    PointCloudXYZI::Ptr  ptr(new PointCloudXYZI());
    p_pre->process(msg, ptr);
    lidar_buffer.push_back(ptr);
    time_buffer.push_back(msg->header.stamp.toSec());
    last_timestamp_lidar = msg->header.stamp.toSec();
    s_plot11[scan_count] = omp_get_wtime() - preprocess_start_time;
    mtx_buffer.unlock();
    sig_buffer.notify_all();
}

double timediff_lidar_wrt_imu = 0.0;
bool   timediff_set_flg = false;
void imu_cbk(const sensor_msgs::Imu::ConstPtr &msg_in) 
{
    publish_count ++;
    // cout<<"IMU got at: "<<msg_in->header.stamp.toSec()<<endl;
    sensor_msgs::Imu::Ptr msg(new sensor_msgs::Imu(*msg_in));

    if (abs(timediff_lidar_wrt_imu) > 0.1 && time_sync_en)
    {
        msg->header.stamp = \
        ros::Time().fromSec(timediff_lidar_wrt_imu + msg_in->header.stamp.toSec());
    }

    double timestamp = msg->header.stamp.toSec();

    mtx_buffer.lock();

    if (timestamp < last_timestamp_imu)
    {
        ROS_WARN("imu loop back, clear buffer");
        imu_buffer.clear();
    }

    last_timestamp_imu = timestamp;

    imu_buffer.push_back(msg);
    mtx_buffer.unlock();
    sig_buffer.notify_all();
}

bool sync_packages(MeasureGroup &meas)
{
    if (lidar_buffer.empty() || imu_buffer.empty()) {
        return false;
    }

    /*** push a lidar scan ***/
    if(!lidar_pushed)
    {
        meas.lidar = lidar_buffer.front();
        if(meas.lidar->points.size() <= 1)
        {
            lidar_buffer.pop_front();
            return false;
        }
        meas.lidar_beg_time = time_buffer.front();
        lidar_end_time = meas.lidar_beg_time + meas.lidar->points.back().curvature / double(1000);
        lidar_pushed = true;
    }

    if (last_timestamp_imu < lidar_end_time)
    {
        return false;
    }

    /*** push imu data, and pop from imu buffer ***/
    double imu_time = imu_buffer.front()->header.stamp.toSec();
    meas.imu.clear();
    while ((!imu_buffer.empty()) && (imu_time < lidar_end_time))
    {
        imu_time = imu_buffer.front()->header.stamp.toSec();
        if(imu_time > lidar_end_time) break;
        meas.imu.push_back(imu_buffer.front());
        imu_buffer.pop_front();
    }

    lidar_buffer.pop_front();
    time_buffer.pop_front();
    lidar_pushed = false;
    return true;
}

int process_increments = 0;
void map_incremental()
{
    PointVector PointToAdd;
    PointVector PointNoNeedDownsample;
    PointToAdd.reserve(feats_down_size);
    PointNoNeedDownsample.reserve(feats_down_size);
    for (int i = 0; i < feats_down_size; i++)
    {
        /* transform to world frame */
        pointBodyToWorld(&(feats_down_body->points[i]), &(feats_down_world->points[i]));
        /* decide if need add to map */
        if (!Nearest_Points[i].empty() && flg_EKF_inited)
        {
            const PointVector &points_near = Nearest_Points[i];
            bool need_add = true;
            BoxPointType Box_of_Point;
            PointType downsample_result, mid_point; 
            mid_point.x = floor(feats_down_world->points[i].x/filter_size_map_min)*filter_size_map_min + 0.5 * filter_size_map_min;
            mid_point.y = floor(feats_down_world->points[i].y/filter_size_map_min)*filter_size_map_min + 0.5 * filter_size_map_min;
            mid_point.z = floor(feats_down_world->points[i].z/filter_size_map_min)*filter_size_map_min + 0.5 * filter_size_map_min;
            float dist  = calc_dist(feats_down_world->points[i],mid_point);
            if (fabs(points_near[0].x - mid_point.x) > 0.5 * filter_size_map_min && fabs(points_near[0].y - mid_point.y) > 0.5 * filter_size_map_min && fabs(points_near[0].z - mid_point.z) > 0.5 * filter_size_map_min){
                PointNoNeedDownsample.push_back(feats_down_world->points[i]);
                continue;
            }
            for (int readd_i = 0; readd_i < NUM_MATCH_POINTS; readd_i ++)
            {
                if (points_near.size() < NUM_MATCH_POINTS) break;
                if (calc_dist(points_near[readd_i], mid_point) < dist)
                {
                    need_add = false;
                    break;
                }
            }
            if (need_add) PointToAdd.push_back(feats_down_world->points[i]);
        }
        else
        {
            PointToAdd.push_back(feats_down_world->points[i]);
        }
    }

    double st_time = omp_get_wtime();
    add_point_size = ikdtree.Add_Points(PointToAdd, true);
    ikdtree.Add_Points(PointNoNeedDownsample, false); 
    add_point_size = PointToAdd.size() + PointNoNeedDownsample.size();
    kdtree_incremental_time = omp_get_wtime() - st_time;
}

PointCloudXYZI::Ptr pcl_wait_pub(new PointCloudXYZI(500000, 1));
PointCloudXYZI::Ptr pcl_wait_save(new PointCloudXYZI());
void publish_frame_world(const ros::Publisher & pubLaserCloudFull)
{
    if(scan_pub_en)
    {
        PointCloudXYZI::Ptr laserCloudFullRes(dense_pub_en ? feats_undistort : feats_down_body);
        int size = laserCloudFullRes->points.size();
        PointCloudXYZI::Ptr laserCloudWorld( \
                        new PointCloudXYZI(size, 1));

        for (int i = 0; i < size; i++)
        {
            RGBpointBodyToWorld(&laserCloudFullRes->points[i], \
                                &laserCloudWorld->points[i]);
        }

        // 可选：发布前再体素降采样，仅影响 /cloud_registered（RViz 显示/带宽），不影响里程计与地图
        PointCloudXYZI::Ptr laserCloudPub = laserCloudWorld;
        if (viz_voxel_size > 0.0)
        {
            vizFilter.setInputCloud(laserCloudWorld);
            PointCloudXYZI::Ptr laserCloudFilt(new PointCloudXYZI());
            vizFilter.filter(*laserCloudFilt);
            laserCloudPub = laserCloudFilt;
        }
        sensor_msgs::PointCloud2 laserCloudmsg;
        pcl::toROSMsg(*laserCloudPub, laserCloudmsg);
        laserCloudmsg.header.stamp = ros::Time().fromSec(lidar_end_time);
        laserCloudmsg.header.frame_id = "camera_init";
        pubLaserCloudFull.publish(laserCloudmsg);
        publish_count -= PUBFRAME_PERIOD;
    }

    /**************** save map ****************/
    /* 1. make sure you have enough memories
    /* 2. pcd save will largely influence the real-time performences **/
    if (pcd_save_en)
    {
        int size = feats_undistort->points.size();
        PointCloudXYZI::Ptr laserCloudWorld( \
                        new PointCloudXYZI(size, 1));

        for (int i = 0; i < size; i++)
        {
            RGBpointBodyToWorld(&feats_undistort->points[i], \
                                &laserCloudWorld->points[i]);
        }
        *pcl_wait_save += *laserCloudWorld;
    }
}

void publish_frame_body(const ros::Publisher & pubLaserCloudFull_body)
{
    int size = feats_undistort->points.size();
    PointCloudXYZI::Ptr laserCloudIMUBody(new PointCloudXYZI(size, 1));

    for (int i = 0; i < size; i++)
    {
        RGBpointBodyLidarToIMU(&feats_undistort->points[i], \
                            &laserCloudIMUBody->points[i]);
    }

    sensor_msgs::PointCloud2 laserCloudmsg;
    pcl::toROSMsg(*laserCloudIMUBody, laserCloudmsg);
    laserCloudmsg.header.stamp = ros::Time().fromSec(lidar_end_time);
    laserCloudmsg.header.frame_id = "body";
    pubLaserCloudFull_body.publish(laserCloudmsg);
    publish_count -= PUBFRAME_PERIOD;
}

void publish_effect_world(const ros::Publisher & pubLaserCloudEffect)
{
    PointCloudXYZI::Ptr laserCloudWorld( \
                    new PointCloudXYZI(effct_feat_num, 1));
    for (int i = 0; i < effct_feat_num; i++)
    {
        RGBpointBodyToWorld(&laserCloudOri->points[i], \
                            &laserCloudWorld->points[i]);
    }
    sensor_msgs::PointCloud2 laserCloudFullRes3;
    pcl::toROSMsg(*laserCloudWorld, laserCloudFullRes3);
    laserCloudFullRes3.header.stamp = ros::Time().fromSec(lidar_end_time);
    laserCloudFullRes3.header.frame_id = "camera_init";
    pubLaserCloudEffect.publish(laserCloudFullRes3);
}

void publish_map(const ros::Publisher & pubLaserCloudMap)
{
    sensor_msgs::PointCloud2 laserCloudMap;
    pcl::toROSMsg(*featsFromMap, laserCloudMap);
    laserCloudMap.header.stamp = ros::Time().fromSec(lidar_end_time);
    laserCloudMap.header.frame_id = "camera_init";
    pubLaserCloudMap.publish(laserCloudMap);
}

template<typename T>
void set_posestamp(T & out)
{
    out.pose.position.x = state_point.pos(0);
    out.pose.position.y = state_point.pos(1);
    out.pose.position.z = state_point.pos(2);
    out.pose.orientation.x = geoQuat.x;
    out.pose.orientation.y = geoQuat.y;
    out.pose.orientation.z = geoQuat.z;
    out.pose.orientation.w = geoQuat.w;
    
}

void publish_odometry(const ros::Publisher & pubOdomAftMapped)
{
    odomAftMapped.header.frame_id = "camera_init";
    odomAftMapped.child_frame_id = "body";
    odomAftMapped.header.stamp = ros::Time().fromSec(lidar_end_time);
    set_posestamp(odomAftMapped.pose);
    pubOdomAftMapped.publish(odomAftMapped);
    auto P = kf.get_P();
    for (int i = 0; i < 6; i ++)
    {
        int k = i < 3 ? i + 3 : i - 3;
        odomAftMapped.pose.covariance[i*6 + 0] = P(k, 3);
        odomAftMapped.pose.covariance[i*6 + 1] = P(k, 4);
        odomAftMapped.pose.covariance[i*6 + 2] = P(k, 5);
        odomAftMapped.pose.covariance[i*6 + 3] = P(k, 0);
        odomAftMapped.pose.covariance[i*6 + 4] = P(k, 1);
        odomAftMapped.pose.covariance[i*6 + 5] = P(k, 2);
    }

    static tf::TransformBroadcaster br;
    tf::Transform                   transform;
    tf::Quaternion                  q;
    transform.setOrigin(tf::Vector3(odomAftMapped.pose.pose.position.x, \
                                    odomAftMapped.pose.pose.position.y, \
                                    odomAftMapped.pose.pose.position.z));
    q.setW(odomAftMapped.pose.pose.orientation.w);
    q.setX(odomAftMapped.pose.pose.orientation.x);
    q.setY(odomAftMapped.pose.pose.orientation.y);
    q.setZ(odomAftMapped.pose.pose.orientation.z);
    transform.setRotation( q );
    // TODO 这里使用当前时间发布tf 否则当livox时间不正确时无法正常tf
//    br.sendTransform( tf::StampedTransform( transform, odomAftMapped.header.stamp, "camera_init", "body" ) );
    br.sendTransform( tf::StampedTransform( transform, ros::Time::now(), "camera_init", "body" ) );
}

void publish_path(const ros::Publisher pubPath)
{
    set_posestamp(msg_body_pose);
    msg_body_pose.header.stamp = ros::Time().fromSec(lidar_end_time);
    msg_body_pose.header.frame_id = "camera_init";

    /*** if path is too large, the rvis will crash ***/
    static int jjj = 0;
    jjj++;
    if (jjj % 10 == 0) 
    {
        path.poses.push_back(msg_body_pose);
        pubPath.publish(path);
    }
}

void h_share_model(state_ikfom &s, esekfom::dyn_share_datastruct<double> &ekfom_data)
{
    double match_start = omp_get_wtime();
    laserCloudOri->clear(); 
    corr_normvect->clear(); 
    total_residual = 0.0; 

    /** closest surface search and residual computation **/
    #ifdef MP_EN
        omp_set_num_threads(MP_PROC_NUM);
        #pragma omp parallel for
    #endif
    for (int i = 0; i < feats_down_size; i++)
    {
        PointType &point_body  = feats_down_body->points[i]; 
        PointType &point_world = feats_down_world->points[i]; 

        /* transform to world frame */
        V3D p_body(point_body.x, point_body.y, point_body.z);
        V3D p_global(s.rot * (s.offset_R_L_I*p_body + s.offset_T_L_I) + s.pos);
        point_world.x = p_global(0);
        point_world.y = p_global(1);
        point_world.z = p_global(2);
        point_world.intensity = point_body.intensity;

        vector<float> pointSearchSqDis(NUM_MATCH_POINTS);

        auto &points_near = Nearest_Points[i];

        if (ekfom_data.converge)
        {
            /** Find the closest surfaces in the map **/
            ikdtree.Nearest_Search(point_world, NUM_MATCH_POINTS, points_near, pointSearchSqDis);
            point_selected_surf[i] = points_near.size() < NUM_MATCH_POINTS ? false : pointSearchSqDis[NUM_MATCH_POINTS - 1] > 5 ? false : true;
        }

        if (!point_selected_surf[i]) continue;

        VF(4) pabcd;
        point_selected_surf[i] = false;
        if (esti_plane(pabcd, points_near, 0.1f))
        {
            float pd2 = pabcd(0) * point_world.x + pabcd(1) * point_world.y + pabcd(2) * point_world.z + pabcd(3);
            float s = 1 - 0.9 * fabs(pd2) / sqrt(p_body.norm());

            if (s > 0.9)
            {
                point_selected_surf[i] = true;
                normvec->points[i].x = pabcd(0);
                normvec->points[i].y = pabcd(1);
                normvec->points[i].z = pabcd(2);
                normvec->points[i].intensity = pd2;
                res_last[i] = abs(pd2);
            }
        }
    }
    
    effct_feat_num = 0;

    for (int i = 0; i < feats_down_size; i++)
    {
        if (point_selected_surf[i])
        {
            laserCloudOri->points[effct_feat_num] = feats_down_body->points[i];
            corr_normvect->points[effct_feat_num] = normvec->points[i];
            total_residual += res_last[i];
            effct_feat_num ++;
        }
    }

    res_mean_last = total_residual / effct_feat_num;
    match_time  += omp_get_wtime() - match_start;
    double solve_start_  = omp_get_wtime();
    
    /*** Computation of Measuremnt Jacobian matrix H and measurents vector ***/
    ekfom_data.h_x = MatrixXd::Zero(effct_feat_num, 12); //23
    ekfom_data.h.resize(effct_feat_num);

    for (int i = 0; i < effct_feat_num; i++)
    {
        const PointType &laser_p  = laserCloudOri->points[i];
        V3D point_this_be(laser_p.x, laser_p.y, laser_p.z);
        M3D point_be_crossmat;
        point_be_crossmat << SKEW_SYM_MATRX(point_this_be);
        V3D point_this = s.offset_R_L_I * point_this_be + s.offset_T_L_I;
        M3D point_crossmat;
        point_crossmat<<SKEW_SYM_MATRX(point_this);

        /*** get the normal vector of closest surface/corner ***/
        const PointType &norm_p = corr_normvect->points[i];
        V3D norm_vec(norm_p.x, norm_p.y, norm_p.z);

        /*** calculate the Measuremnt Jacobian matrix H ***/
        V3D C(s.rot.conjugate() *norm_vec);
        V3D A(point_crossmat * C);
        V3D B(point_be_crossmat * s.offset_R_L_I.conjugate() * C); //s.rot.conjugate()*norm_vec);
        ekfom_data.h_x.block<1, 12>(i,0) << norm_p.x, norm_p.y, norm_p.z, VEC_FROM_ARRAY(A), VEC_FROM_ARRAY(B), VEC_FROM_ARRAY(C);

        /*** Measuremnt: distance to the closest surface/corner ***/
        ekfom_data.h(i) = -norm_p.intensity;
    }

    // ============ 动态目标反哺观测（moving landmarks 联合更新）============
    // 把本帧通过门控的多个目标观测拼进同一测量向量：
    //   r_i = [dx,dy,dyaw] (观测框在当前 body 系 - 目标先验回推位姿的 body 系表达)
    //   h = -r, H = ∂r/∂δx（与静态点面残差相同符号约定），行噪声 R_i 经行缩放
    //   映射到 FAST-LIO 的标量 R=LASER_POINT_COV。
    // 权重 w 按静态有效特征数自适应：eff 少（周围全是车/遮挡严重）→ w 大 → R 小
    // → 动态目标承担更多约束；eff 充足 → w 小 → 动态目标仅温和参与。
    g_dyn_rows_last = 0;
    if (g_dyn_aid_enable && !g_dyn_meas.empty()) {
        Eigen::Matrix4d TW = Eigen::Matrix4d::Identity();
        TW.topLeftCorner<3,3>() = s.rot.toRotationMatrix();
        TW.topRightCorner<3,1>() = Eigen::Vector3d(s.pos(0), s.pos(1), s.pos(2));

        double w_eff = 1.0;
        if (g_dyn_aid_static_ref > 1.0) {
            const double ratio = g_dyn_aid_static_ref / static_cast<double>(std::max(1, effct_feat_num));
            w_eff = std::pow(std::max(1e-3, ratio), g_dyn_aid_static_exp);
            w_eff = std::max(g_dyn_aid_w_min, std::min(g_dyn_aid_w_max, w_eff));
        }
        g_dyn_w_last = w_eff;

        const int ndim = g_dyn_aid_use_yaw ? 3 : 2;
        const int n_add = static_cast<int>(g_dyn_meas.size()) * ndim;
        const int old_n = ekfom_data.h_x.rows();
        ekfom_data.h_x.conservativeResize(old_n + n_add, 12);
        ekfom_data.h.conservativeResize(old_n + n_add);
        int row = old_n;
        double nis_sum = 0.0;
        for (const auto& m : g_dyn_meas) {
            dyn_aid::BodyObservation obs = dyn_aid::evaluateBodyObservation(TW, m.Z_B_O, m.T_W_O_tobs);
            if (!g_dyn_aid_update_yaw) obs.H.middleCols<9>(3).setZero();
            for (int k = 0; k < ndim; ++k) {
                const double R_eff = std::max(1e-6, m.R(k)) / (w_eff * w_eff);
                const double scale = std::sqrt(LASER_POINT_COV / R_eff);
                ekfom_data.h(row) = -scale * obs.r(k);
                for (int c = 0; c < 12; ++c)
                    ekfom_data.h_x(row, c) = scale * obs.H(k, c);
                ++row;
            }
            nis_sum += m.nis;
        }
        g_dyn_rows_last = row - old_n;
        g_dyn_nis_mean_last = nis_sum / static_cast<double>(g_dyn_meas.size());
    }
    solve_time += omp_get_wtime() - solve_start_;
}

// ============================================================================
// 纯前端动态点剔除：用 MOT 当前帧判定为"动态"的目标框，把落在框内
// （含外扩余量、并按目标速度外推到扫描时刻）的点从 feats_down_body 中删掉。
// 只作用于配准/建图用的 feats_down_body：
//   - 不参与 scan-to-map 配准  => 自车位姿不再被移动物体拖偏
//   - 不写入 ikd-Tree        => 地图里不留动态物体的重影拖尾
// 发布给 RViz 的 /cloud_registered 来自 feats_undistort，不受影响（动态物体仍可见）。
// 坐标系：feats_down_body 在 IMU/body 系，用当前预测位姿 state_point 变到 map 系，
// 与 MOT 里由 ego_T * T_L_O 得到的框（map 系）一致。
// ============================================================================
int RemoveDynamicPoints(const PointCloudXYZI::Ptr& cloud, double scan_ts)
{
    if (!g_mot_enable || !g_dyn_filter_enable || cloud->empty()) return 0;
    const auto& boxes = g_mot.dyn_boxes;
    if (boxes.empty()) return 0;

    struct OBB { double x, y, z, c, s, hl, hw, hh; };
    std::vector<OBB> bb;
    bb.reserve(boxes.size());
    for (const auto& b : boxes) {
        double dt = scan_ts - b.stamp;
        if (dt < 0.0) dt = 0.0;
        if (dt > 0.3) dt = 0.3;
        OBB q;
        q.x = b.x + static_cast<double>(b.vx) * dt;
        q.y = b.y + static_cast<double>(b.vy) * dt;
        q.z = b.z;
        q.c = std::cos(static_cast<double>(b.yaw));
        q.s = std::sin(static_cast<double>(b.yaw));
        q.hl = 0.5 * b.l + g_dyn_filter_margin;
        q.hw = 0.5 * b.w + g_dyn_filter_margin;
        q.hh = 0.5 * b.h + g_dyn_filter_zmargin;
        bb.push_back(q);
    }

    auto& pts = cloud->points;
    size_t w = 0;
    for (size_t i = 0; i < pts.size(); ++i) {
        const PointType& p = pts[i];
        const V3D pb(p.x, p.y, p.z);
        const V3D pw = state_point.rot * (state_point.offset_R_L_I * pb + state_point.offset_T_L_I)
                     + state_point.pos;
        bool inside = false;
        for (const auto& q : bb) {
            const double dx = pw(0) - q.x;
            const double dy = pw(1) - q.y;
            if (std::fabs(dx) > 15.0 || std::fabs(dy) > 15.0) continue;   // 粗筛
            if (std::fabs(pw(2) - q.z) > q.hh) continue;
            const double lx =  q.c * dx + q.s * dy;
            const double ly = -q.s * dx + q.c * dy;
            if (std::fabs(lx) <= q.hl && std::fabs(ly) <= q.hw) { inside = true; break; }
        }
        if (!inside) {
            if (w != i) pts[w] = p;
            ++w;
        }
    }
    const int removed = static_cast<int>(pts.size() - w);
    if (removed > 0) {
        pts.resize(w);
        cloud->width = static_cast<uint32_t>(w);
        cloud->height = 1;
        cloud->is_dense = true;
    }
    return removed;
}

int main(int argc, char** argv)
{
    ros::init(argc, argv, "ekf_liomot");
    ros::NodeHandle nh;

    nh.param<bool>("publish/scan_publish_en",scan_pub_en,1);
    nh.param<bool>("publish/dense_publish_en",dense_pub_en,1);
    nh.param<bool>("publish/scan_bodyframe_pub_en",scan_body_pub_en,1);
    nh.param<double>("publish/cloud_voxel_size",viz_voxel_size,0.0);
    if(viz_voxel_size > 0.0) vizFilter.setLeafSize(viz_voxel_size, viz_voxel_size, viz_voxel_size);
    nh.param<int>("max_iteration",NUM_MAX_ITERATIONS,4);
    nh.param<string>("map_file_path",map_file_path,"");
    nh.param<string>("common/lid_topic",lid_topic,"/points_raw");
    nh.param<string>("common/imu_topic", imu_topic,"/imu_raw");
    nh.param<bool>("common/time_sync_en", time_sync_en, false);
    nh.param<double>("filter_size_corner",filter_size_corner_min,0.5);
    nh.param<double>("filter_size_surf",filter_size_surf_min,0.5);
    nh.param<double>("filter_size_map",filter_size_map_min,0.5);
    nh.param<double>("cube_side_length",cube_len,200);
    nh.param<float>("mapping/det_range",DET_RANGE,300.f);
    nh.param<double>("mapping/fov_degree",fov_deg,180);
    nh.param<double>("mapping/gyr_cov",gyr_cov,0.1);
    nh.param<double>("mapping/acc_cov",acc_cov,0.1);
    nh.param<double>("mapping/b_gyr_cov",b_gyr_cov,0.0001);
    nh.param<double>("mapping/b_acc_cov",b_acc_cov,0.0001);
    nh.param<double>("preprocess/blind", p_pre->blind, 0.01);
    nh.param<double>("preprocess/max_range",p_pre->max_scan_range, 100.f);
    nh.param<int>("preprocess/lidar_type", p_pre->lidar_type, VELO16);
    nh.param<int>("preprocess/scan_line", p_pre->N_SCANS, 16);
    nh.param<int>("point_filter_num", p_pre->point_filter_num, 2);
    nh.param<bool>("feature_extract_enable", p_pre->feature_enabled, 0);
    nh.param<bool>("runtime_pos_log_enable", runtime_pos_log, 0);
    nh.param<bool>("pcd_save_enable", pcd_save_en, 0);
    nh.param<vector<double>>("mapping/extrinsic_T", extrinT, vector<double>());
    nh.param<vector<double>>("mapping/extrinsic_R", extrinR, vector<double>());
    cout<<"p_pre->lidar_type "<<p_pre->lidar_type<<endl;
    
    path.header.stamp    = ros::Time::now();
    path.header.frame_id ="camera_init";

    /*** variables definition ***/
    int effect_feat_num = 0, frame_num = 0;
    double deltaT, deltaR, aver_time_consu = 0, aver_time_icp = 0, aver_time_match = 0, aver_time_incre = 0, aver_time_solve = 0, aver_time_const_H_time = 0;
    bool flg_EKF_converged, EKF_stop_flg = 0;
    
    FOV_DEG = (fov_deg + 10.0) > 179.9 ? 179.9 : (fov_deg + 10.0);
    HALF_FOV_COS = cos((FOV_DEG) * 0.5 * PI_M / 180.0);

    _featsArray.reset(new PointCloudXYZI());

    memset(point_selected_surf, true, sizeof(point_selected_surf));
    memset(res_last, -1000.0f, sizeof(res_last));
    downSizeFilterSurf.setLeafSize(filter_size_surf_min, filter_size_surf_min, filter_size_surf_min);
    downSizeFilterMap.setLeafSize(filter_size_map_min, filter_size_map_min, filter_size_map_min);
    memset(point_selected_surf, true, sizeof(point_selected_surf));
    memset(res_last, -1000.0f, sizeof(res_last));

    Lidar_T_wrt_IMU<<VEC_FROM_ARRAY(extrinT);
    Lidar_R_wrt_IMU<<MAT_FROM_ARRAY(extrinR);
    p_imu->set_extrinsic(Lidar_T_wrt_IMU, Lidar_R_wrt_IMU);
    p_imu->set_gyr_cov(V3D(gyr_cov, gyr_cov, gyr_cov));
    p_imu->set_acc_cov(V3D(acc_cov, acc_cov, acc_cov));
    p_imu->set_gyr_bias_cov(V3D(b_gyr_cov, b_gyr_cov, b_gyr_cov));
    p_imu->set_acc_bias_cov(V3D(b_acc_cov, b_acc_cov, b_acc_cov));

    double epsi[23] = {0.001};
    fill(epsi, epsi+23, 0.001);
    kf.init_dyn_share(get_f, df_dx, df_dw, h_share_model, NUM_MAX_ITERATIONS, epsi);

    /*** debug record ***/
    FILE *fp;
    string pos_log_dir = root_dir + "/Log/pos_log.txt";
    fp = fopen(pos_log_dir.c_str(),"w");

    ofstream fout_pre, fout_out, fout_dbg;
    fout_pre.open(DEBUG_FILE_DIR("mat_pre.txt"),ios::out);
    fout_out.open(DEBUG_FILE_DIR("mat_out.txt"),ios::out);
    fout_dbg.open(DEBUG_FILE_DIR("dbg.txt"),ios::out);
    if (fout_pre && fout_out)
        cout << "~~~~"<<ROOT_DIR<<" file opened" << endl;
    else
        cout << "~~~~"<<ROOT_DIR<<" doesn't exist" << endl;

    /*** ROS subscribe initialization ***/
    ros::Subscriber sub_pcl = nh.subscribe(lid_topic, 200000, standard_pcl_cbk);
    ros::Subscriber sub_imu = nh.subscribe(imu_topic, 200000, imu_cbk);
    // 动态目标检测框（可选）：未发布 /detect3d 时系统退化为纯 FAST-LIO
    nh.param<bool>("mot_enable", g_mot_enable, true);
    {
        // MOT 参数与原版 LIMOT params_kitti.yaml 对齐（此前 MotBridge 内部默认是 0.5/50/100，过松）
        double mot_vel_thr = 1.0, mot_score_thre = 0.5;
        double mot_xmin = -30.0, mot_xmax = 1e9, mot_ymax = 24.0, mot_max_age = 0.6;
        double mot_jerk = 0.25;
        bool mot_use_union = true;
        nh.param<double>("mot/vel_threshold", mot_vel_thr, 1.0);
        nh.param<double>("mot/score_thre", mot_score_thre, 0.5);
        nh.param<double>("mot/detect_x_min", mot_xmin, -30.0);
        nh.param<double>("mot/detect_x_max", mot_xmax, 1e9);
        nh.param<double>("mot/detect_y_max", mot_ymax, 24.0);
        nh.param<double>("mot/detect_max_age", mot_max_age, 0.6);
        nh.param<double>("mot/ekf_sigma_jerk", mot_jerk, 0.25);
        nh.param<bool>("mot/dyn_filter_enable", g_dyn_filter_enable, true);
        nh.param<double>("mot/dyn_filter_margin", g_dyn_filter_margin, 0.45);
        nh.param<double>("mot/dyn_filter_z_margin", g_dyn_filter_zmargin, 0.35);
        nh.param<bool>("mot/det_dedup", g_det_dedup, true);
        nh.param<bool>("mot/use_union_filter", mot_use_union, true);
        g_mot.ConfigureTracking(true, mot_use_union, true, static_cast<float>(mot_vel_thr),
                        mot_score_thre, mot_xmin, mot_xmax, mot_ymax, mot_max_age,
                        mot_jerk);
        ROS_INFO("[mot] vel_threshold=%.2f score_thre=%.2f x=[%.1f,%.1f] ymax=%.1f max_age=%.2f "
                 "sigma_jerk=%.2f dyn_filter=%d(margin=%.2f) dedup=%d union_filter=%d",
                 mot_vel_thr, mot_score_thre, mot_xmin, mot_xmax, mot_ymax, mot_max_age,
                 mot_jerk, (int)g_dyn_filter_enable, g_dyn_filter_margin, (int)g_det_dedup,
                 (int)mot_use_union);
    }
    nh.param<bool>("mot/dyn_aid_enable", g_dyn_aid_enable, true);
    nh.param<int>("mot/dyn_aid_max_targets", g_dyn_aid_max_targets, 6);
    nh.param<double>("mot/dyn_aid_sigma_pos", g_dyn_aid_sigma_pos, 0.25);
    nh.param<double>("mot/dyn_aid_sigma_yaw", g_dyn_aid_sigma_yaw, 0.12);
    nh.param<double>("mot/dyn_aid_nis_gate", g_dyn_aid_nis_gate, 13.82);
    nh.param<double>("mot/dyn_aid_nis_soft", g_dyn_aid_nis_soft, 6.25);
    nh.param<bool>("mot/dyn_aid_use_yaw", g_dyn_aid_use_yaw, false);
    nh.param<bool>("mot/dyn_aid_update_yaw", g_dyn_aid_update_yaw, false);
    nh.param<bool>("debug/dyn_obs", g_dyn_dbg_obs, false);
    nh.param<double>("mot/dyn_aid_static_ref", g_dyn_aid_static_ref, 120.0);
    nh.param<double>("mot/dyn_aid_static_exp", g_dyn_aid_static_exp, 0.5);
    nh.param<double>("mot/dyn_aid_w_min", g_dyn_aid_w_min, 0.60);
    nh.param<double>("mot/dyn_aid_w_max", g_dyn_aid_w_max, 2.50);
    nh.param<double>("mot/dyn_aid_cov_scale", g_dyn_aid_cov_scale, 1.0);
    nh.param<double>("mot/dyn_aid_min_score", g_dyn_aid_min_score, 0.5);
    nh.param<double>("mot/dyn_aid_min_dist", g_dyn_aid_min_dist, 2.0);
    nh.param<double>("mot/dyn_aid_max_dist", g_dyn_aid_max_dist, 70.0);
    ROS_INFO("[mot] dyn_aid=%d max_targets=%d sigma_pos=%.2f sigma_yaw=%.2f nis_gate=%.2f "
             "nis_soft=%.2f use_yaw=%d static_ref=%.0f w=[%.2f,%.2f]",
             (int)g_dyn_aid_enable, g_dyn_aid_max_targets, g_dyn_aid_sigma_pos,
             g_dyn_aid_sigma_yaw, g_dyn_aid_nis_gate, g_dyn_aid_nis_soft,
             (int)g_dyn_aid_use_yaw, g_dyn_aid_static_ref, g_dyn_aid_w_min, g_dyn_aid_w_max);
    g_sub_det = nh.subscribe("/detect3d", 200, DetectionCallback);
    g_pub_dyn_boxes = nh.advertise<visualization_msgs::MarkerArray>(
            "/limot/mapping/dynamic_boxes", 10);
    ros::Publisher pubLaserCloudFull = nh.advertise<sensor_msgs::PointCloud2>
            ("/cloud_registered", 100000);
    ros::Publisher pubLaserCloudFull_body = nh.advertise<sensor_msgs::PointCloud2>
            ("/cloud_registered_body", 100000);
    ros::Publisher pubLaserCloudEffect = nh.advertise<sensor_msgs::PointCloud2>
            ("/cloud_effected", 100000);
    ros::Publisher pubLaserCloudMap = nh.advertise<sensor_msgs::PointCloud2>
            ("/Laser_map", 100000);
    ros::Publisher pubOdomAftMapped = nh.advertise<nav_msgs::Odometry> 
            ("/Odometry", 100000);
    ros::Publisher pubPath          = nh.advertise<nav_msgs::Path> 
            ("/path", 100000);
//------------------------------------------------------------------------------------------------------
    signal(SIGINT, SigHandle);
    ros::Rate rate(5000);
    bool status = ros::ok();
    while (status)
    {
        if (flg_exit) break;
        ros::spinOnce();
        if(sync_packages(Measures)) 
        {
            if (flg_reset)
            {
                ROS_WARN("reset when rosbag play back");
                p_imu->Reset();
                flg_reset = false;
                Measures.imu.clear();
                continue;
            }

            double t0,t1,t2,t3,t4,t5,match_start, solve_start, svd_time;

            match_time = 0;
            kdtree_search_time = 0.0;
            solve_time = 0;
            solve_const_H_time = 0;
            svd_time   = 0;
            t0 = omp_get_wtime();

            p_imu->Process(Measures, kf, feats_undistort);
            state_point = kf.get_x();
            pos_lid = state_point.pos + state_point.rot * state_point.offset_T_L_I;

            // ================= 动态目标跟踪（轻量 MOT）=================
            // 用 IMU 传播后的预测位姿作为 ego_T = T_W_B（LiDAR 系近似，外参单位）。
            // 检测框来自异步 /detect3d 单槽缓存；无有效框时推进漏检预测。
            if (g_mot_enable) {
                Eigen::Affine3f mot_ego = Eigen::Affine3f::Identity();
                mot_ego.translation() << static_cast<float>(state_point.pos(0)),
                                         static_cast<float>(state_point.pos(1)),
                                         static_cast<float>(state_point.pos(2));
                Eigen::Quaternionf mot_q(static_cast<float>(state_point.rot.coeffs()[3]),
                                         static_cast<float>(state_point.rot.coeffs()[0]),
                                         static_cast<float>(state_point.rot.coeffs()[1]),
                                         static_cast<float>(state_point.rot.coeffs()[2]));
                mot_q.normalize();
                mot_ego.linear() = mot_q.toRotationMatrix();

                double cur_ts = Measures.lidar_beg_time;
                LidarSLAMFrame mot_frame;
                double det_stamp = -1.0;
                {
                    std::lock_guard<std::mutex> lk(g_det_mtx);
                    if (!g_det_data.empty()) {
                        det_stamp = g_mot.ParseDetectionArray(g_det_data, cur_ts, mot_frame);
                    }
                }
                if (det_stamp > 0.0 && (!g_det_dedup || det_stamp > g_mot.last_obs_det_stamp + 1e-3)) {
                    g_mot.last_obs_det_stamp = det_stamp;
                    // MOT：关联 + EKF 更新（内部会保存每个 track 的更新前先验，
                    // 并把 object_id 写入 mot_frame.objects）
                    g_mot.ProcessTrackingFrame(mot_frame, mot_ego);

                    // ---- 构造动态目标反哺观测（多目标、协方差感知、时延补偿）----
                    // 每个候选目标：检测框（LiDAR 系）→ 用预测相对运动换算到当前 body 系
                    // Z_B_O；目标先验 T_W_O_pred（当前帧先验）按速度/角速度回推到检测时刻
                    // t_obs = t_k - delay。残差/雅可比在当前 body 系下评估（见 dyn_aiding.h）。
                    g_dyn_meas.clear();
                    g_dyn_cand_last = 0;
                    g_dyn_used_last = 0;
                    if ((g_dyn_aid_enable || g_dyn_dbg_obs) && !g_mot.frames.empty()) {
                        const auto ids = g_mot.GetValidPriorTrackIds();
                        const auto& mot_objs = g_mot.frames.back().objects;
                        const Eigen::Matrix4d TWB_pred = StateToWorldTransform(state_point);
                        const Eigen::Matrix3d RWB_pred = TWB_pred.topLeftCorner<3,3>();
                        const Eigen::Matrix4d TBL_pred = dyn_aid::makeTransform(
                            state_point.offset_R_L_I.toRotationMatrix().cast<double>(),
                            Eigen::Vector3d(state_point.offset_T_L_I(0),
                                            state_point.offset_T_L_I(1),
                                            state_point.offset_T_L_I(2)));
                        const auto Pfull = kf.get_P();
                        const Eigen::Matrix<double,12,12> Pego = Pfull.topLeftCorner<12,12>();
                        if (g_dyn_dbg_obs && scan_count % 50 == 0)
                            printf("[PEGO] sc=%d Ppos=(%.2e,%.2e) Pyaw=%.2e Pxyyaw=(%.2e,%.2e)\n",
                                   scan_count, Pego(0,0), Pego(1,1), Pego(5,5),
                                   Pego(1,5), Pego(0,5));

                        std::vector<DynAidMeas> cand;
                        cand.reserve(ids.size());
                        for (int tid : ids) {
                            double pstamp;
                            Eigen::Matrix<double,14,1> px;
                            Eigen::Matrix<double,14,14> pP;
                            if (!g_mot.GetPredictionPrior(tid, pstamp, px, pP)) continue;
                            if (std::fabs(pstamp - cur_ts) > 0.05) continue;  // 只用本帧先验
                            int found = -1;
                            for (size_t j = 0; j < mot_objs.size(); ++j) {
                                if (mot_objs[j].object_id == tid) { found = static_cast<int>(j); break; }
                            }
                            if (found < 0) continue;
                            const LidarSLAMObject& ob = mot_objs[found];
                            if (!ob.associated || !ob.initialized) continue;  // 本帧真检测且已确认
                            if (ob.score < g_dyn_aid_min_score) continue;
                            const double dist = std::sqrt(
                                static_cast<double>(ob.local_xyz[0]) * ob.local_xyz[0] +
                                static_cast<double>(ob.local_xyz[1]) * ob.local_xyz[1] +
                                static_cast<double>(ob.local_xyz[2]) * ob.local_xyz[2]);
                            if (dist < g_dyn_aid_min_dist || dist > g_dyn_aid_max_dist) continue;

                            const double delay = std::max(0.0, std::min(0.5,
                                static_cast<double>(ob.detect_delay)));
                            const double t_obs = cur_ts - delay;

                            // 检测框 LiDAR 系 → body 系（检测时刻 t_obs）
                            const float yaw_box = ob.pose_inLidar[2];
                            const Eigen::Matrix3d R_BL_box =
                                Eigen::AngleAxisd(yaw_box, Eigen::Vector3d::UnitZ()).toRotationMatrix();
                            const Eigen::Matrix4d Z_L_O = dyn_aid::makeTransform(R_BL_box,
                                Eigen::Vector3d(ob.pose_inLidar[3], ob.pose_inLidar[4], ob.pose_inLidar[5]));
                            // ego 预测轨迹在 [t_obs, t_k] 的相对运动：T_Bk_Bo = T_W_Bk^-1 * T_W_Bo
                            const Eigen::Matrix4d TWBo =
                                g_mot.GetEgoPoseAt(t_obs).matrix().cast<double>();
                            const Eigen::Matrix4d T_Bk_Bo = dyn_aid::invertTransform(TWB_pred) * TWBo;
                            const Eigen::Matrix4d Z_B_O = T_Bk_Bo * TBL_pred * Z_L_O;

                            // 目标先验回推到检测时刻：p(t_obs) = p(t_k) - v*delay，yaw 同理
                            const Eigen::Vector3d p_tobs(px[0] - px[3] * delay,
                                                         px[1] - px[4] * delay,
                                                         px[2] - px[5] * delay);
                            const double yaw_tobs = px[9] - px[10] * delay;
                            const Eigen::Matrix4d T_W_O_tobs = dyn_aid::makeTransform(
                                Eigen::AngleAxisd(yaw_tobs, Eigen::Vector3d::UnitZ()).toRotationMatrix(),
                                p_tobs);

                            // 检测噪声：置信度低 / 距离远 / 时延长 => 放大
                            const double fscore = std::max(0.7, std::min(2.0,
                                std::sqrt(0.7 / std::max(0.05, static_cast<double>(ob.score)))));
                            const double fdist = 1.0 + dist / 60.0;
                            const double fdelay = 1.0 + 0.5 * delay;
                            const double sp = g_dyn_aid_sigma_pos * fscore * fdist * fdelay;
                            const double syaw = g_dyn_aid_sigma_yaw * fscore * fdelay;
                            // 目标先验协方差（位置在 body 系投影 + 朝向；时延外推放大速度项）
                            Eigen::Matrix2d Pxy = pP.block<2,2>(0,0);
                            if (delay > 0.0) Pxy += (delay * delay) * pP.block<2,2>(3,3);
                            const Eigen::Matrix2d Jpb = RWB_pred.topLeftCorner<2,2>().transpose();
                            const Eigen::Matrix2d Pxy_body = Jpb * Pxy * Jpb.transpose();
                            Eigen::Vector3d R;
                            R[0] = sp * sp + g_dyn_aid_cov_scale * Pxy_body(0,0);
                            R[1] = sp * sp + g_dyn_aid_cov_scale * Pxy_body(1,1);
                            R[2] = syaw * syaw + g_dyn_aid_cov_scale *
                                   (pP(9,9) + (delay > 0.0 ? delay * delay * pP(10,10) : 0.0));

                            // NIS 门控：S = H P_ego H^T + R（P_ego 为扫描更新前预测协方差）
                            dyn_aid::BodyObservation b0 = dyn_aid::evaluateBodyObservation(TWB_pred, Z_B_O, T_W_O_tobs);
                            if (!g_dyn_aid_update_yaw) b0.H.middleCols<9>(3).setZero();
                            Eigen::Matrix3d S = b0.H * Pego * b0.H.transpose();
                            S(0,0) += R[0]; S(1,1) += R[1]; S(2,2) += R[2];
                            // 默认 2 维位置残差（NIS 只用 S 左上 2x2）
                            double nis;
                            if (g_dyn_aid_use_yaw) {
                                nis = static_cast<double>(b0.r.transpose() * S.inverse() * b0.r);
                            } else {
                                const Eigen::Matrix2d S2 = S.topLeftCorner<2,2>();
                                const Eigen::Vector2d r2 = b0.r.head<2>();
                                nis = static_cast<double>(r2.transpose() * S2.inverse() * r2);
                            }
                            if (!std::isfinite(nis) || nis > g_dyn_aid_nis_gate) {
                                g_dyn_reject_total++;
                                continue;
                            }
                            // 鲁棒降权：NIS 超过软门限后按比例放大 R，避免近门限离群观测猛拉 ego
                            const double infl = (g_dyn_aid_nis_soft > 0.0)
                                ? std::max(1.0, nis / g_dyn_aid_nis_soft) : 1.0;

                            DynAidMeas m;
                            m.Z_B_O = Z_B_O;
                            m.T_W_O_tobs = T_W_O_tobs;
                            m.R = R * infl;
                            m.nis = nis;
                            m.id = tid;
                            m.score = ob.score;
                            cand.push_back(m);
                            if (g_dyn_dbg_obs)
                                printf("[DYN_OBS] sc=%d id=%d det=(%.1f,%.1f) r=(%.3f,%.3f) nis=%.2f "
                                       "R=(%.3f,%.3f) infl=%.2f\n",
                                       scan_count, tid, Z_B_O(0,3), Z_B_O(1,3),
                                       b0.r[0], b0.r[1], nis, R[0], R[1], infl);
                        }
                        g_dyn_cand_last = static_cast<int>(cand.size());
                        // 质量排序：观测方差越小、NIS 越小、置信度越高越优先
                        std::sort(cand.begin(), cand.end(), [](const DynAidMeas& a, const DynAidMeas& b) {
                            const double ra = a.R[0] + a.R[1] + (g_dyn_aid_use_yaw ? a.R[2] : 0.0);
                            const double rb = b.R[0] + b.R[1] + (g_dyn_aid_use_yaw ? b.R[2] : 0.0);
                            const double qa = ra + 0.02 * a.nis - 0.02 * a.score;
                            const double qb = rb + 0.02 * b.nis - 0.02 * b.score;
                            return qa < qb;
                        });
                        const int K = std::min(static_cast<int>(cand.size()),
                                               std::max(0, g_dyn_aid_max_targets));
                        if (g_dyn_aid_enable) {
                            g_dyn_meas.assign(cand.begin(), cand.begin() + K);
                            g_dyn_used_last = K;
                            g_dyn_used_total += K;
                        }
                    }
                } else {
                    g_mot.ProcessEmptyFrame(cur_ts, mot_ego);
                    g_dyn_meas.clear();
                    g_dyn_cand_last = 0;
                    g_dyn_used_last = 0;
                }
                // RViz 动态框可视化（跟随 MOT 当前帧结果）
                if (!g_mot.frames.empty())
                    PublishDynamicBoxes(g_mot.frames.back().objects, cur_ts,
                                        ros::Time().fromSec(cur_ts));
                else
                    PublishDynamicBoxes(std::vector<LidarSLAMObject>(), cur_ts,
                                        ros::Time().fromSec(cur_ts));
            }
            // ===========================================================

            if (feats_undistort->empty() || (feats_undistort == NULL))
            {
                first_lidar_time = Measures.lidar_beg_time;
                p_imu->first_lidar_time = first_lidar_time;
                // cout<<"FAST-LIO not ready"<<endl;
                continue;
            }

            flg_EKF_inited = (Measures.lidar_beg_time - first_lidar_time) < INIT_TIME ? \
                            false : true;
            /*** Segment the map in lidar FOV ***/
            lasermap_fov_segment();

            /*** downsample the feature points in a scan ***/
            downSizeFilterSurf.setInputCloud(feats_undistort);
            downSizeFilterSurf.filter(*feats_down_body);
            // 动态点剔除（纯前端闭环）：用 MOT 本帧判定为动态的目标框去掉框内点。
            // 必须在 h_share_model / map_incremental 之前完成，两者都按 feats_down_size 索引。
            {
                const int nrm = RemoveDynamicPoints(feats_down_body, Measures.lidar_beg_time);
                g_dyn_filter_total += nrm;
                if (scan_count % 50 == 0 && (g_dyn_filter_enable && !g_mot.dyn_boxes.empty()))
                    printf("[dyn_filter] frame=%d dyn_boxes=%zu removed=%d total=%d\n",
                           scan_count, g_mot.dyn_boxes.size(), nrm, g_dyn_filter_total);
            }
            t1 = omp_get_wtime();
            feats_down_size = feats_down_body->points.size();
            /*** initialize the map kdtree ***/
            if(ikdtree.Root_Node == nullptr)
            {
                if(feats_down_size > 5)
                {
                    ikdtree.set_downsample_param(filter_size_map_min);
                    feats_down_world->resize(feats_down_size);
                    for(int i = 0; i < feats_down_size; i++)
                    {
                        pointBodyToWorld(&(feats_down_body->points[i]), &(feats_down_world->points[i]));
                    }
                    ikdtree.Build(feats_down_world->points);
                }
                continue;
            }
            int featsFromMapNum = ikdtree.validnum();
            kdtree_size_st = ikdtree.size();
            
            // cout<<"[ mapping ]: In num: "<<feats_undistort->points.size()<<" downsamp "<<feats_down_size<<" Map num: "<<featsFromMapNum<<"effect num:"<<effct_feat_num<<endl;

            /*** ICP and iterated Kalman filter update ***/
            normvec->resize(feats_down_size);
            feats_down_world->resize(feats_down_size);

            V3D ext_euler = SO3ToEuler(state_point.offset_R_L_I);
            fout_pre<<setw(20)<<Measures.lidar_beg_time - first_lidar_time<<" "<<euler_cur.transpose()<<" "<< state_point.pos.transpose()<<" "<<ext_euler.transpose() << " "<<state_point.offset_T_L_I.transpose()<< " " << state_point.vel.transpose() \
            <<" "<<state_point.bg.transpose()<<" "<<state_point.ba.transpose()<<" "<<state_point.grav<< endl;

            if(0) // If you need to see map point, change to "if(1)"
            {
                PointVector ().swap(ikdtree.PCL_Storage);
                ikdtree.flatten(ikdtree.Root_Node, ikdtree.PCL_Storage, NOT_RECORD);
                featsFromMap->clear();
                featsFromMap->points = ikdtree.PCL_Storage;
            }

            pointSearchInd_surf.resize(feats_down_size);
            Nearest_Points.resize(feats_down_size);
            int  rematch_num = 0;
            bool nearest_search_en = true; //

            t2 = omp_get_wtime();
            
            /*** iterated state estimation ***/
            double t_update_start = omp_get_wtime();
            double solve_H_time = 0;
            kf.update_iterated_dyn_share_modified(LASER_POINT_COV, solve_H_time);
            state_point = kf.get_x();
            euler_cur = SO3ToEuler(state_point.rot);
            pos_lid = state_point.pos + state_point.rot * state_point.offset_T_L_I;
            geoQuat.x = state_point.rot.coeffs()[0];
            geoQuat.y = state_point.rot.coeffs()[1];
            geoQuat.z = state_point.rot.coeffs()[2];
            geoQuat.w = state_point.rot.coeffs()[3];

            double t_update_end = omp_get_wtime();

            /******* Publish odometry *******/
            // 反哺观测统计（每 20 帧输出一次）：候选/入选目标数、残差行数、
            // 静态有效特征数（用于判断场景是否"周围全是车"）、自适应权重、平均 NIS
            if (g_dyn_aid_enable && scan_count % 20 == 0) {
                printf("[dyn_aid] frame=%d cand=%d used=%d rows=%d total_used=%ld rej_total=%d "
                       "eff_static=%d w=%.2f nis_mean=%.2f\n",
                       scan_count, g_dyn_cand_last, g_dyn_used_last, g_dyn_rows_last,
                       g_dyn_used_total, g_dyn_reject_total, effct_feat_num,
                       g_dyn_w_last, g_dyn_nis_mean_last);
            }
            publish_odometry(pubOdomAftMapped);

            /*** add the feature points to map kdtree ***/
            t3 = omp_get_wtime();
            map_incremental();
            t5 = omp_get_wtime();
            
            /******* Publish points *******/
            publish_path(pubPath);
            if (scan_pub_en || pcd_save_en)      publish_frame_world(pubLaserCloudFull);
            if (scan_pub_en && scan_body_pub_en) publish_frame_body(pubLaserCloudFull_body);
            // publish_effect_world(pubLaserCloudEffect);
            // publish_map(pubLaserCloudMap);

            /*** Debug variables ***/
            if (runtime_pos_log)
            {
                frame_num ++;
                kdtree_size_end = ikdtree.size();
                aver_time_consu = aver_time_consu * (frame_num - 1) / frame_num + (t5 - t0) / frame_num;
                aver_time_icp = aver_time_icp * (frame_num - 1)/frame_num + (t_update_end - t_update_start) / frame_num;
                aver_time_match = aver_time_match * (frame_num - 1)/frame_num + (match_time)/frame_num;
                aver_time_incre = aver_time_incre * (frame_num - 1)/frame_num + (kdtree_incremental_time)/frame_num;
                aver_time_solve = aver_time_solve * (frame_num - 1)/frame_num + (solve_time + solve_H_time)/frame_num;
                aver_time_const_H_time = aver_time_const_H_time * (frame_num - 1)/frame_num + solve_time / frame_num;
                T1[time_log_counter] = Measures.lidar_beg_time;
                s_plot[time_log_counter] = t5 - t0;
                s_plot2[time_log_counter] = feats_undistort->points.size();
                s_plot3[time_log_counter] = kdtree_incremental_time;
                s_plot4[time_log_counter] = kdtree_search_time;
                s_plot5[time_log_counter] = kdtree_delete_counter;
                s_plot6[time_log_counter] = kdtree_delete_time;
                s_plot7[time_log_counter] = kdtree_size_st;
                s_plot8[time_log_counter] = kdtree_size_end;
                s_plot9[time_log_counter] = aver_time_consu;
                s_plot10[time_log_counter] = add_point_size;
                time_log_counter ++;
                printf("[ mapping ]: time: IMU + Map + Input Downsample: %0.6f ave match: %0.6f ave solve: %0.6f  ave ICP: %0.6f  map incre: %0.6f ave total: %0.6f icp: %0.6f construct H: %0.6f \n",t1-t0,aver_time_match,aver_time_solve,t3-t1,t5-t3,aver_time_consu,aver_time_icp, aver_time_const_H_time);
                ext_euler = SO3ToEuler(state_point.offset_R_L_I);
                fout_out << setw(20) << Measures.lidar_beg_time - first_lidar_time << " " << euler_cur.transpose() << " " << state_point.pos.transpose()<< " " << ext_euler.transpose() << " "<<state_point.offset_T_L_I.transpose()<<" "<< state_point.vel.transpose() \
                <<" "<<state_point.bg.transpose()<<" "<<state_point.ba.transpose()<<" "<<state_point.grav<<" "<<feats_undistort->points.size()<<endl;
                dump_lio_state_to_log(fp);
            }
        }

        status = ros::ok();
        rate.sleep();
    }

    /**************** save map ****************/
    /* 1. make sure you have enough memories
    /* 2. pcd save will largely influence the real-time performences **/
    if (pcl_wait_save->size() > 0 && pcd_save_en)
    {
        string file_name = string("scans.pcd");
        string all_points_dir(string(string(ROOT_DIR) + "PCD/") + file_name);
        pcl::PCDWriter pcd_writer;
        cout << "current scan saved to /PCD/" << file_name<<endl;
        pcd_writer.writeBinary(all_points_dir, *pcl_wait_save);
    }

    fout_out.close();
    fout_pre.close();

    if (runtime_pos_log)
    {
        vector<double> t, s_vec, s_vec2, s_vec3, s_vec4, s_vec5, s_vec6, s_vec7;    
        FILE *fp2;
        string log_dir = root_dir + "/Log/fast_lio_time_log.csv";
        fp2 = fopen(log_dir.c_str(),"w");
        fprintf(fp2,"time_stamp, total time, scan point size, incremental time, search time, delete size, delete time, tree size st, tree size end, add point size, preprocess time\n");
        for (int i = 0;i<time_log_counter; i++){
            fprintf(fp2,"%0.8f,%0.8f,%d,%0.8f,%0.8f,%d,%0.8f,%d,%d,%d,%0.8f\n",T1[i],s_plot[i],int(s_plot2[i]),s_plot3[i],s_plot4[i],int(s_plot5[i]),s_plot6[i],int(s_plot7[i]),int(s_plot8[i]), int(s_plot10[i]), s_plot11[i]);
            t.push_back(T1[i]);
            s_vec.push_back(s_plot9[i]);
            s_vec2.push_back(s_plot3[i] + s_plot6[i]);
            s_vec3.push_back(s_plot4[i]);
            s_vec5.push_back(s_plot[i]);
        }
        fclose(fp2);
    }

    return 0;
}
