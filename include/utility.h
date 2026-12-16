#pragma once

#include <ros/ros.h>

#include <std_msgs/Header.h>
#include <std_msgs/Float64MultiArray.h>
#include <sensor_msgs/Imu.h>
#include <sensor_msgs/PointCloud2.h>
#include <sensor_msgs/NavSatFix.h>
#include <nav_msgs/Odometry.h>
#include <nav_msgs/Path.h>
#include <visualization_msgs/Marker.h>
#include <visualization_msgs/MarkerArray.h>
#include <tictoc.h>
//#include <opencv/cv.h>

#include <pcl/point_cloud.h>
#include <pcl/point_types.h>
#include <pcl/search/impl/search.hpp>
#include <pcl/range_image/range_image.h>
#include <pcl/kdtree/impl/kdtree_flann.hpp>

#include <pcl/common/common.h>
#include <pcl/common/transforms.h>
#include <pcl/registration/icp.h>
#include <pcl/io/pcd_io.h>
#include <pcl/filters/filter.h>
#include <pcl/filters/voxel_grid.h>
#include <pcl/filters/crop_box.h> 
#include <pcl_conversions/pcl_conversions.h>
#include <pcl/kdtree/kdtree_flann.h>


#include <tf/LinearMath/Quaternion.h>
#include <tf/transform_listener.h>
#include <tf/transform_datatypes.h>
#include <tf/transform_broadcaster.h>

#include <limits>
#include <vector>
#include <cmath>
#include <algorithm>
#include <queue>
#include <deque>
#include <iostream>
#include <fstream>
#include <ctime>
#include <cfloat>
#include <iterator>
#include <sstream>
#include <string>
#include <limits>
#include <iomanip>
#include <array>
#include <thread>
#include <mutex>
#include <sstream>
#include <chrono>
#include <opencv2/opencv.hpp>
using namespace std;

typedef std::numeric_limits< double > dbl;

typedef pcl::PointXYZI PointType;

enum class SensorType { MULRAN, VELODYNE, OUSTER };

class ParamServer {
public:

    ros::NodeHandle nh;

    std::string robot_id;

    //Topics
    string pointCloudTopic;
    string imuTopic;
    string odomTopic;
    string gpsTopic;

    //Frames
    string lidarFrame;
    string baselinkFrame;
    string odometryFrame;
    string mapFrame;

    // GPS Settings
    bool useImuHeadingInitialization;
    bool useGpsElevation;
    float gpsCovThreshold;
    float poseCovThreshold;

    // Save optimal object
    bool saveObject;
    // Save pcd
    bool savePCD;
    string savePCDDirectory;

    // Velodyne Sensor Configuration: Velodyne
    SensorType sensor;
    int N_SCAN;
    int Horizon_SCAN;
    int downsampleRate;
    float lidarMinRange;
    float lidarMaxRange;

    // IMU
    float imuAccNoise;
    float imuGyrNoise;
    float imuAccBiasN;
    float imuGyrBiasN;
    float imuGravity;
    float imuRPYWeight;
    vector<double> extRotV;
    vector<double> extRPYV;
    vector<double> extTransV;
    Eigen::Matrix3d extRot;
    Eigen::Matrix3d extRPY;
    Eigen::Vector3d extTrans;
    Eigen::Quaterniond extQRPY;

    // LOAM
    float edgeThreshold;
    float surfThreshold;
    int edgeFeatureMinValidNum;
    int surfFeatureMinValidNum;

    // voxel filter paprams
    float odometrySurfLeafSize;
    float mappingCornerLeafSize;
    float mappingSurfLeafSize;

    float z_tollerance;
    float rotation_tollerance;

    // CPU Params
    int numberOfCores;
    double mappingProcessInterval;

    // Surrounding map
    float surroundingkeyframeAddingDistThreshold;
    float surroundingkeyframeAddingAngleThreshold;
    float surroundingKeyframeDensity;
    float surroundingKeyframeSearchRadius;

    // Loop closure
    bool  loopClosureEnableFlag;
    float loopClosureFrequency;
    int   surroundingKeyframeSize;
    float historyKeyframeSearchRadius;
    float historyKeyframeSearchTimeDiff;
    int   historyKeyframeSearchNum;
    float historyKeyframeFitnessScore;

    // global map visualization radius
    float globalMapVisualizationSearchRadius;
    float globalMapVisualizationPoseDensity;
    float globalMapVisualizationLeafSize;

    // limot
    int window_size;
    double egoP_egoP;
    double egoP_objP;
    double objP_objP_chgP;
    double chgP_chgP;
    double ego_stationObjP;
    double rubostNum;
    bool if_dynamic;
    bool if_priorfactor;
    std::string sequence;
    int laserCloudInfoHandler_size;
    float vel_threshold;
    float Scorethre;

    // ---- 改进算法开关（保留原始算法，可切换）----
    bool use_ekf;              // EKF 状态估计替代三次曲线拟合
    bool use_union_filter;     // B_pred ∪ B_obs 真实空间并集滤波
    bool use_graph_fusion;     // EKF 后验接入后端因子图联合优化
    // EKF 参数
    float ekf_dt;
    float ekf_sigma_jerk;
    float ekf_sigma_yaw_rate;
    float ekf_sigma_dim_proc;
    float ekf_sigma_pos;
    float ekf_sigma_yaw;
    float ekf_sigma_dim;
    float ekf_score_ref;
    float ekf_dist_ref;
    float ekf_pts_ref;
    float ekf_nis_gate;
    // ---- 几何一致性：包围框表示规范化 ----
    bool   use_bbox_norm;
    double bbox_norm_dim_sigma;       // m，候选马氏距离里的尺寸观测标准差
    double bbox_norm_yaw_sigma;       // rad，yaw 观测标准差
    double bbox_norm_gate;            // 马氏距离门限，超门限不强行改表示
    double bbox_norm_ambiguous_margin;// 次优-最优差小于此值时保持原表示
    bool   bbox_norm_allow_180;       // 是否纳入 180° 前后方向歧义候选
    // ---- 几何一致性：后端运动学 / 共享尺寸 ----
    double kin_pos_noise;             // m^2，扩展 Smooth Motion 的位置噪声
    double kin_yaw_noise;             // rad^2，扩展 Smooth Motion 的航向噪声
    bool   use_size_consistency;      // 是否启用跨帧共享尺寸变量
    double size_obs_noise;            // m^2，尺寸观测基础方差
    double size_score_ref;            // 尺寸观测降权参考置信度
    // 稳定性：后端->EKF 阻尼反馈 + 显示低通
    float ekf_feedback_gain;      // 0=完全单向(最稳)，0.1~0.2=温和吸收后端修正
    float ekf_feedback_max_pos;   // m，位置反馈偏差限幅
    float ekf_feedback_max_vel;   // m/s，速度反馈偏差限幅
    float disp_alpha;             // 显示低通系数，0<alpha<=1，越小越稳(滞后越大)
    // 框一致性检验
    float bbox_iou_min;
    float bbox_dist_gate;
    float bbox_yaw_gate;
    double obj_vel_noise;      // 位置-速度一致性因子噪声（m^2）
    double vel_smooth_noise;   // 恒加速度速度连续性因子噪声（m^2）
    bool use_fast_marginal;    // true: 用固定对角协方差替代 O(n^3) Marginals
    double marginal_cov;       // 快速边际先验的对角方差 (m^2 / rad^2)
    int lm_max_iter;           // LM 优化最大迭代次数（收敛即停）
    double lm_rel_tol;         // LM 相对误差收敛容差
    ParamServer() {
        // limot
        nh.param<float>("limot/Scorethre", Scorethre, 0.5);
        // 建图端 cloud_info 订阅队列长度。默认改成 1：
        // 队列长 10 时，只要建图速度比点云流慢一点点（实测 9.4Hz vs 10Hz），
        // 队列就会一直是满的，建图"永远在处理 1 秒前的点云"——
        // 表现为跑一会地图就落后于画面，检测框（新鲜的）相对建图时钟反而"在未来"，
        // 时间对不上，框就会乱跳。队列 1 时永远处理最新帧，时钟跟得上点云。
        nh.param<int>("limot/laserCloudInfoHandler_size", laserCloudInfoHandler_size, 1);
        nh.param<bool>("limot/if_priorfactor", if_priorfactor, true);
        nh.param<int>("limot/window_size", window_size, 10);
        nh.param<double>("limot/egoP_egoP", egoP_egoP, 1e-10);
        nh.param<double>("limot/egoP_objP", egoP_objP, 1e-6);
        nh.param<double>("limot/ego_stationObjP", ego_stationObjP, 1e-2);
        nh.param<double>("limot/objP_objP_chgP", objP_objP_chgP, 1e-4);
        nh.param<double>("limot/chgP_chgP", chgP_chgP, 1e-8);
        nh.param<double>("limot/rubostNum", rubostNum, 1.0);
        nh.param<bool>("limot/if_dynamic", if_dynamic, false);
        nh.param<std::string>("limot/sequence", sequence, "09");
        nh.param<float>("limot/vel_threshold", vel_threshold, 1.0);

        // ---- 改进算法开关 ----
        nh.param<bool>("limot/use_ekf", use_ekf, true);
        nh.param<bool>("limot/use_union_filter", use_union_filter, true);
        nh.param<bool>("limot/use_graph_fusion", use_graph_fusion, true);
        nh.param<float>("limot/ekf_dt", ekf_dt, 0.1);
        nh.param<float>("limot/ekf_sigma_jerk", ekf_sigma_jerk, 2.0);
        nh.param<float>("limot/ekf_sigma_yaw_rate", ekf_sigma_yaw_rate, 0.5);
        nh.param<float>("limot/ekf_sigma_dim_proc", ekf_sigma_dim_proc, 0.02);
        nh.param<float>("limot/ekf_sigma_pos", ekf_sigma_pos, 0.30);
        nh.param<float>("limot/ekf_sigma_yaw", ekf_sigma_yaw, 0.15);
        nh.param<float>("limot/ekf_sigma_dim", ekf_sigma_dim, 0.15);
        nh.param<float>("limot/ekf_score_ref", ekf_score_ref, 0.8);
        nh.param<float>("limot/ekf_dist_ref", ekf_dist_ref, 30.0);
        nh.param<float>("limot/ekf_pts_ref", ekf_pts_ref, 40.0);
        nh.param<float>("limot/ekf_nis_gate", ekf_nis_gate, 35.0);
        nh.param<bool>("limot/use_bbox_norm", use_bbox_norm, true);
        nh.param<double>("limot/bbox_norm_dim_sigma", bbox_norm_dim_sigma, 0.25);
        nh.param<double>("limot/bbox_norm_yaw_sigma", bbox_norm_yaw_sigma, 0.20);
        nh.param<double>("limot/bbox_norm_gate", bbox_norm_gate, 40.0);
        nh.param<double>("limot/bbox_norm_ambiguous_margin", bbox_norm_ambiguous_margin, 1.0);
        nh.param<bool>("limot/bbox_norm_allow_180", bbox_norm_allow_180, true);
        nh.param<double>("limot/kin_pos_noise", kin_pos_noise, 0.25);
        nh.param<double>("limot/kin_yaw_noise", kin_yaw_noise, 0.09);
        nh.param<bool>("limot/use_size_consistency", use_size_consistency, true);
        nh.param<double>("limot/size_obs_noise", size_obs_noise, 0.04);
        nh.param<double>("limot/size_score_ref", size_score_ref, 0.8);
        nh.param<float>("limot/ekf_feedback_gain", ekf_feedback_gain, 0.15);
        nh.param<float>("limot/ekf_feedback_max_pos", ekf_feedback_max_pos, 0.50);
        nh.param<float>("limot/ekf_feedback_max_vel", ekf_feedback_max_vel, 2.00);
        nh.param<float>("limot/disp_alpha", disp_alpha, 0.40);
        nh.param<float>("limot/bbox_iou_min", bbox_iou_min, 0.15);
        nh.param<float>("limot/bbox_dist_gate", bbox_dist_gate, 2.5);
        nh.param<float>("limot/bbox_yaw_gate", bbox_yaw_gate, 0.6);
        nh.param<double>("limot/obj_vel_noise", obj_vel_noise, 1.0);
        nh.param<double>("limot/vel_smooth_noise", vel_smooth_noise, 1.0);
        nh.param<bool>("limot/use_fast_marginal", use_fast_marginal, true);
        nh.param<double>("limot/marginal_cov", marginal_cov, 1e-2);
        nh.param<int>("limot/lm_max_iter", lm_max_iter, 20);
        nh.param<double>("limot/lm_rel_tol", lm_rel_tol, 1e-6);

        nh.param<std::string>("/robot_id", robot_id, "roboat");
        nh.param<std::string>("limot/pointCloudTopic", pointCloudTopic, "points_raw");
        nh.param<std::string>("limot/imuTopic", imuTopic, "imu_correct");
        nh.param<std::string>("limot/odomTopic", odomTopic, "odometry/imu");
        nh.param<std::string>("limot/gpsTopic", gpsTopic, "odometry/gps");

        nh.param<std::string>("limot/lidarFrame", lidarFrame, "base_link");
        nh.param<std::string>("limot/baselinkFrame", baselinkFrame, "base_link");
        nh.param<std::string>("limot/odometryFrame", odometryFrame, "odom");
        nh.param<std::string>("limot/mapFrame", mapFrame, "map");

        nh.param<bool>("limot/useImuHeadingInitialization", useImuHeadingInitialization, false);
        nh.param<bool>("limot/useGpsElevation", useGpsElevation, false);
        nh.param<float>("limot/gpsCovThreshold", gpsCovThreshold, 2.0);
        nh.param<float>("limot/poseCovThreshold", poseCovThreshold, 25.0);

        nh.param<bool>("limot/savePCD", savePCD, false);
        nh.param<bool>("limot/saveObject", saveObject, false);

        nh.param<std::string>("limot/savePCDDirectory", savePCDDirectory, "/Downloads/LOAM/");

        std::string sensorStr;
        nh.param<std::string>("limot/sensor", sensorStr, "");
        if (sensorStr == "velodyne") {
            sensor = SensorType::VELODYNE;
        }
        else if (sensorStr == "ouster") {
            sensor = SensorType::OUSTER;
        }
        else if (sensorStr == "mulran") {
            sensor = SensorType::MULRAN;
        }
        else {
            ROS_ERROR_STREAM(
                "Invalid sensor type (must be either 'velodyne' or 'ouster' or 'mulran'): " << sensorStr);
            ros::shutdown();
        }

        nh.param<int>("limot/N_SCAN", N_SCAN, 16);
        nh.param<int>("limot/Horizon_SCAN", Horizon_SCAN, 1800);
        nh.param<int>("limot/downsampleRate", downsampleRate, 1);
        nh.param<float>("limot/lidarMinRange", lidarMinRange, 1.0);
        nh.param<float>("limot/lidarMaxRange", lidarMaxRange, 1000.0);

        nh.param<float>("limot/imuAccNoise", imuAccNoise, 0.01);
        nh.param<float>("limot/imuGyrNoise", imuGyrNoise, 0.001);
        nh.param<float>("limot/imuAccBiasN", imuAccBiasN, 0.0002);
        nh.param<float>("limot/imuGyrBiasN", imuGyrBiasN, 0.00003);
        nh.param<float>("limot/imuGravity", imuGravity, 9.80511);
        nh.param<float>("limot/imuRPYWeight", imuRPYWeight, 0.01);
        nh.param<vector<double>>("limot/extrinsicRot", extRotV, vector<double>());
        nh.param<vector<double>>("limot/extrinsicRPY", extRPYV, vector<double>());
        nh.param<vector<double>>("limot/extrinsicTrans", extTransV, vector<double>());
        extRot = Eigen::Map<const Eigen::Matrix<double, -1, -1, Eigen::RowMajor>>(extRotV.data(), 3, 3);
        extRPY = Eigen::Map<const Eigen::Matrix<double, -1, -1, Eigen::RowMajor>>(extRPYV.data(), 3, 3);
        extTrans = Eigen::Map<const Eigen::Matrix<double, -1, -1, Eigen::RowMajor>>(extTransV.data(), 3, 1);
        extQRPY = Eigen::Quaterniond(extRPY);

        nh.param<float>("limot/edgeThreshold", edgeThreshold, 0.1);
        nh.param<float>("limot/surfThreshold", surfThreshold, 0.1);
        nh.param<int>("limot/edgeFeatureMinValidNum", edgeFeatureMinValidNum, 10);
        nh.param<int>("limot/surfFeatureMinValidNum", surfFeatureMinValidNum, 100);

        nh.param<float>("limot/odometrySurfLeafSize", odometrySurfLeafSize, 0.2);
        nh.param<float>("limot/mappingCornerLeafSize", mappingCornerLeafSize, 0.2);
        nh.param<float>("limot/mappingSurfLeafSize", mappingSurfLeafSize, 0.2);

        nh.param<float>("limot/z_tollerance", z_tollerance, FLT_MAX);
        nh.param<float>("limot/rotation_tollerance", rotation_tollerance, FLT_MAX);

        nh.param<int>("limot/numberOfCores", numberOfCores, 2);
        nh.param<double>("limot/mappingProcessInterval", mappingProcessInterval, 0.15);

        nh.param<float>("limot/surroundingkeyframeAddingDistThreshold", surroundingkeyframeAddingDistThreshold, 1.0);
        nh.param<float>("limot/surroundingkeyframeAddingAngleThreshold", surroundingkeyframeAddingAngleThreshold, 0.2);
        nh.param<float>("limot/surroundingKeyframeDensity", surroundingKeyframeDensity, 1.0);
        nh.param<float>("limot/surroundingKeyframeSearchRadius", surroundingKeyframeSearchRadius, 50.0);

        nh.param<bool>("limot/loopClosureEnableFlag", loopClosureEnableFlag, false);
        nh.param<float>("limot/loopClosureFrequency", loopClosureFrequency, 1.0);
        nh.param<int>("limot/surroundingKeyframeSize", surroundingKeyframeSize, 50);
        nh.param<float>("limot/historyKeyframeSearchRadius", historyKeyframeSearchRadius, 10.0);
        nh.param<float>("limot/historyKeyframeSearchTimeDiff", historyKeyframeSearchTimeDiff, 30.0);
        nh.param<int>("limot/historyKeyframeSearchNum", historyKeyframeSearchNum, 25);
        nh.param<float>("limot/historyKeyframeFitnessScore", historyKeyframeFitnessScore, 0.3);

        nh.param<float>("limot/globalMapVisualizationSearchRadius", globalMapVisualizationSearchRadius, 1e3);
        nh.param<float>("limot/globalMapVisualizationPoseDensity", globalMapVisualizationPoseDensity, 10.0);
        nh.param<float>("limot/globalMapVisualizationLeafSize", globalMapVisualizationLeafSize, 1.0);

        usleep(100);
    }

    sensor_msgs::Imu imuConverter(const sensor_msgs::Imu& imu_in) {
        sensor_msgs::Imu imu_out = imu_in;
        // rotate acceleration
        Eigen::Vector3d acc(imu_in.linear_acceleration.x, imu_in.linear_acceleration.y, imu_in.linear_acceleration.z);
        acc = extRot * acc;
        imu_out.linear_acceleration.x = acc.x();
        imu_out.linear_acceleration.y = acc.y();
        imu_out.linear_acceleration.z = acc.z();
        // rotate gyroscope
        Eigen::Vector3d gyr(imu_in.angular_velocity.x, imu_in.angular_velocity.y, imu_in.angular_velocity.z);
        gyr = extRot * gyr;
        imu_out.angular_velocity.x = gyr.x();
        imu_out.angular_velocity.y = gyr.y();
        imu_out.angular_velocity.z = gyr.z();
        // rotate roll pitch yaw
        Eigen::Quaterniond q_from(imu_in.orientation.w, imu_in.orientation.x, imu_in.orientation.y, imu_in.orientation.z);
        Eigen::Quaterniond q_final = q_from * extQRPY; //q^w_L = q^w_L * q^I_L = q^w_I * (q^L_I)^-1
        imu_out.orientation.x = q_final.x();
        imu_out.orientation.y = q_final.y();
        imu_out.orientation.z = q_final.z();
        imu_out.orientation.w = q_final.w();

        if (sqrt(q_final.x() * q_final.x() + q_final.y() * q_final.y() + q_final.z() * q_final.z() + q_final.w() * q_final.w()) < 0.1) {
            ROS_ERROR("Invalid quaternion, please use a 9-axis IMU!");
            ros::shutdown();
        }

        return imu_out;
    }
};


sensor_msgs::PointCloud2 publishCloud(ros::Publisher* thisPub, pcl::PointCloud<PointType>::Ptr thisCloud, ros::Time thisStamp, std::string thisFrame) {
    sensor_msgs::PointCloud2 tempCloud;
    pcl::toROSMsg(*thisCloud, tempCloud);
    tempCloud.header.stamp = thisStamp;
    tempCloud.header.frame_id = thisFrame;
    if (thisPub->getNumSubscribers() != 0)
        thisPub->publish(tempCloud);
    return tempCloud;
}

template<typename T>
double ROS_TIME(T msg) {
    return msg->header.stamp.toSec();
}


template<typename T>
void imuAngular2rosAngular(sensor_msgs::Imu* thisImuMsg, T* angular_x, T* angular_y, T* angular_z) {
    *angular_x = thisImuMsg->angular_velocity.x;
    *angular_y = thisImuMsg->angular_velocity.y;
    *angular_z = thisImuMsg->angular_velocity.z;
}


template<typename T>
void imuAccel2rosAccel(sensor_msgs::Imu* thisImuMsg, T* acc_x, T* acc_y, T* acc_z) {
    *acc_x = thisImuMsg->linear_acceleration.x;
    *acc_y = thisImuMsg->linear_acceleration.y;
    *acc_z = thisImuMsg->linear_acceleration.z;
}


template<typename T>
void imuRPY2rosRPY(sensor_msgs::Imu* thisImuMsg, T* rosRoll, T* rosPitch, T* rosYaw) {
    double imuRoll, imuPitch, imuYaw;
    tf::Quaternion orientation;
    tf::quaternionMsgToTF(thisImuMsg->orientation, orientation);
    tf::Matrix3x3(orientation).getRPY(imuRoll, imuPitch, imuYaw);

    *rosRoll = imuRoll;
    *rosPitch = imuPitch;
    *rosYaw = imuYaw;
}


float pointDistance(PointType p) {
    return sqrt(p.x * p.x + p.y * p.y + p.z * p.z);
}


float pointDistance(PointType p1, PointType p2) {
    return sqrt((p1.x - p2.x) * (p1.x - p2.x) + (p1.y - p2.y) * (p1.y - p2.y) + (p1.z - p2.z) * (p1.z - p2.z));
}

void saveSCD(std::string fileName, Eigen::MatrixXd matrix, std::string delimiter = " ") {
    // delimiter: ", " or " " etc.

    int precision = 3; // or Eigen::FullPrecision, but SCD does not require such accruate precisions so 3 is enough.
    const static Eigen::IOFormat the_format(precision, Eigen::DontAlignCols, delimiter, "\n");

    std::ofstream file(fileName);
    if (file.is_open()) {
        file << matrix.format(the_format);
        file.close();
    }
}

std::string padZeros(int val, int num_digits = 6) {
    std::ostringstream out;
    out << std::internal << std::setfill('0') << std::setw(num_digits) << val;
    return out.str();
}
