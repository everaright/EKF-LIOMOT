# EKF-LIOMOT

**仅前端的紧集成 LiDAR-Inertial Odometry + 动态多目标跟踪系统**（独立 ROS Noetic 包 `ekf_liomot`）

EKF-LIOMOT 基于 FAST-LIO 的 IEKF 点面配准前端与 LIMOT 的多目标跟踪（MOT），以独立 catkin 包形式
提供，不再依赖外部 `limot` 工作空间。包内附 3D 检测节点源码与模型配置，模型权重不随仓库分发
（`.gitignore` 忽略 `models/*.pth`，需按第三节安装 Python 环境并下载权重；也兼容外部 `/detect3d`
检测器）。`kitti_odom.launch` 默认启动检测节点（`detect3d:=true`），未装环境/权重时请加
`detect3d:=false` 仅运行里程计。

核心设计：动态目标不只被"剔除"，还作为 **moving landmarks** 反过来约束自车位姿——在静态特征
稀疏（周围全是车、遮挡严重）时用动态目标的高质量相对位姿观测反哺 ego 的 IEKF 更新。

---

## 一、相对原版 LIMOT 的创新与优势

### 1.1 改进总览

原版 LIMOT 在动态场景中依赖外部检测框、三次曲线拟合和（完整版中的）GTSAM 目标因子图。
本独立版保留 FAST-LIO 的 IEKF 点面配准前端，围绕"目标"这一核心对象重构为纯前端系统：

| 层级 | 改进内容 | 解决的问题 |
|---|---|---|
| **状态估计层** | 14 维 EKF 目标状态估计（恒加速度 + 恒角速度），替代三次曲线拟合 | 目标无显式速度/加速度、无不确定度、漏检即失跟 |
| **反哺融合层** | 动态目标作为 moving landmarks 并入 ego IEKF | 静态特征稀疏时里程计精度退化、动态信息只滤不用 |
| **几何一致性层** | 包围框表示规范化（4 候选马氏距离）+ 多线索关联 | 长宽倒置、90°/180° 跳变、近距目标 ID 交换 |
| **鲁棒与时序层** | 动态/静态滞回、延迟补偿、检测去重、显示与估计解耦 | 框闪烁、检测滞后拖框、漏检鬼影、显示跳变 |
| **系统集成层** | 独立轻量 catkin 包；检测节点源码随包、模型权重按需下载 | 重型权重拖累仓库、纯建图无需安装检测环境 |

### 1.2 创新点速览

| 编号 | 创新点 | 编号 | 创新点 |
|---|---|---|---|
| 01 | 基于 EKF 的目标级 14 维概率状态估计 | 06 | 动态/静态滞回分类 |
| 02 | 动态目标反哺 ego IEKF（moving landmarks） | 07 | 真实 LiDAR 时间戳与检测延迟补偿 |
| 03 | 配准前动态目标 OBB 点云剔除 | 08 | 显示与估计解耦的可视化平滑 |
| 04 | 包围框表示规范化（离散歧义前置消解） | 09 | 检测节点源码随包（权重按需下载、默认随 launch 启动） |
| 05 | 多线索目标关联（距离/朝向/尺寸/IoU） | 10 | 纯前端独立架构与实时性/工程鲁棒性 |

---

### 1.3 创新点详述

#### 创新 01 · 基于 EKF 的目标级概率状态估计

**原版做法与局限**

原版 LIMOT 使用三次曲线拟合（`curve_fit_gtsam.h`）对目标历史位姿做平滑插值。它本质是离线几何
拟合：不维护速度、加速度等运动状态，没有协方差概念，无法向未来外推，也无法表达"这次观测有多
可信"；一旦漏检，目标轨迹立即中断。

**改进方案**

新增 `include/mot/ekf_object.h`，为每个被跟踪目标维护独立的 14 维 EKF：

```
状态 x = [ px py pz | vx vy vz | ax ay az | yaw yaw_rate | l w h ]   (14 维)
观测 z = [ px py pz | yaw | l w h ]                                  (7 维)
运动模型：恒加速度 + 恒角速度；尺寸近似刚体（过程噪声极小）
```

- **连续白噪声 jerk 离散积分**构造过程噪声 Q（含 `dt^5/20`、`dt^4/8`、`dt^3/6` 等高阶项），
  变帧率下保持模型一致；
- **真实 LiDAR 时间戳计算 dt**（非固定帧号 × 0.1s），并对单步 dt 上限 1s 防止长时间中断后 Q 爆炸；
- **自适应观测噪声 R**：由检测置信度、观测距离、目标点数、检测延迟共同缩放，远处/低分/旧框自动降权；
- **NIS 卡方门控**（7 自由度，门限 35）：轻度不一致按 `nis/gate` 放大 R 软降权，严重不一致
  （> 1.5 倍门限）直接拒绝，避免误关联污染状态；
- **Joseph 型协方差更新**并强制对称化，数值更稳定；
- **漏检只 Predict 不 Update**：协方差随时间自然增长，可在短时漏检中继续外推；
- `curve_fit_eigen.h` 仅作为 `use_ekf=false` 时的回退，保持向后兼容。

**优势**：目标速度、加速度、朝向角速度成为显式状态量；不确定度可用于门控与降权；漏检可外推续跟；
可识别并拒绝异常检测。

---

#### 创新 02 · 动态目标反哺 ego IEKF（moving landmarks）

**原版做法与局限**

原版 LIMOT 中检测框只用于跟踪与动态点剔除；静态点面约束不足时（车辆密集、结构退化），
里程计缺乏额外观测，动态目标信息被浪费。

**改进方案**

新增 `include/mot/dyn_aiding.h` 并在 `laserMapping.cpp` 的 IEKF 更新前注入动态目标观测：

- **残差构造**：当前迭代的 ego 位姿 `T_W_B` 将目标 EKF 先验外推到检测时刻得到预测相对位姿；
  与当前 body 系观测到的目标位姿相减，得到 body 系平面残差 `r = [dx, dy]`（可选 `dyaw`，
  默认 `use_yaw=false`，避免矩形 yaw 的 180° 歧义拧偏 ego 航向）；
- **数值雅可比**：按 FAST-LIO 的右扰动约定 `T_W_B <- T_W_B * Exp(δξ)`，中央差分求 `∂r/∂δx`；
  仅 ego 位姿 6 列（pos 0..2、rot 3..5）非零；
- **观测噪声 R**：由检测位置噪声基值（0.25 m）、目标置信度/距离/时延，以及目标 EKF 先验协方差
  共同构成；与静态点面残差拼入同一 IEKF 测量向量联合求解；
- **NIS 门控**：2 自由度硬门限 13.82（99.9%）、软门限 6.25（90%），软门限外按 `nis/soft`
  放大 R 鲁棒降权；
- **静态稀缺度自适应权重**：`w = clamp((static_ref / eff_static)^0.5, 0.60, 2.50)`，
  `static_ref=3000`（本数据典型静态特征数）。静态特征充足时 `w≈0.85` 温和参与；
  周围全是车导致静态特征稀少时 `w` 增大，R 按 `1/w²` 缩小，动态目标承担更多约束；
- **默认只修平移**（`dyn_aid_update_yaw: false`），不直接改航向；单帧最多使用 6 个高质量目标
  （`score ≥ 0.5`、`2 m ≤ dist ≤ 70 m`）。

**优势**：在普通场景几乎不损精度，在静态特征稀疏的压力场景显著提升
定位精度；动态目标从"被剔除的干扰"变为"可利用的观测"。

---

#### 创新 03 · 配准前动态目标 OBB 点云剔除

**原版做法与局限**

原版直接用当帧检测框裁点：检测器帧率低于建图帧率或漏检时，动态点进入配准与地图，形成车辆
"鬼影/拖尾"，并把自车位姿拉偏。

**改进方案**

`laserMapping.cpp` 中新增 `RemoveDynamicPoints()`：

- 在 MOT 将目标判定为动态后，使用 **EKF 后验 OBB**（`ekf_state` 中的位置、yaw、尺寸、速度），
  按目标速度外推到当前扫描时刻；
- 平面外扩 `dyn_filter_margin=0.45 m`、垂直外扩 `dyn_filter_z_margin=0.35 m`，吸收框中心/朝向误差；
- 在 `feats_down_body` 上直接删除框内点，**发生在 scan-to-map 配准和 ikd-Tree 建图之前**；
- 只影响配准/建图用点云；发布给 RViz 的 `/cloud_registered` 来自 `feats_undistort`，动态物体仍可见。

此外 `structs.h` 中保留 `bbox_pred / bbox_obs / bbox_post` 统一框状态与 `bbox_filter_set`
一致性框集合的计算（当前独立版实际剔除入口使用 EKF 后验框 + 速度外推）。

还有，我们选择滤除预测的动态物体的点云框和实际观测的动态物体的点云框的并集中的点云，以达到更好的去噪效果

**优势**：自车位姿不受移动物体拖拽，地图中不留动态重影；漏检帧仍可依据 EKF 预测继续剔除。

---

#### 创新 04 · 包围框表示规范化（离散歧义前置消解）

**问题本质**

3D 检测框中 `(l, w, yaw)` 与 `(w, l, yaw ± 90°)`、`(l, w, yaw + 180°)` 描述同一个有向矩形。
检测器偶发在等价表示间切换，若直接送入连续 EKF 更新，yaw 残差会出现 ±90°/180° 阶跃、长宽残差
同步跳变——滤波器要么拒绝观测，要么被拉偏，表现为框突然旋转、长宽倒置闪烁。

**改进方案**

新增 `include/mot/bbox_normalization.h`，在 EKF 观测更新之前完成离散表示选择：

1. 用 EKF 后验 `[l, w, yaw]` 及协方差构造 `S = P + R`；
2. 枚举 4 种等价候选：`(l,w,yaw)`、`(l,w,yaw+180°)`、`(w,l,yaw+90°)`、`(w,l,yaw-90°)`；
3. 计算马氏距离 `d = rᵀ S⁻¹ r`（yaw 按最短弧 wrap），取最小者；
4. 全部候选超过门限（40）则不改表示，视为误关联或剧烈机动；
5. 次优与最优差距小于 `ambiguous_margin=1.0` 时保持原表示，避免近正方形目标来回切换；
6. 同步改写 `optimize_t[2]`、`measure_lwh`、`pose_inLidar[2]`、`rotation_zyx[0]`，保证 EKF、动态
   滤波、RViz、关联看到的是同一个框。

**优势**：从根源上消除长宽倒置与 90°/180° 跳变，且不引入额外状态或后端计算。

---

#### 创新 05 · 多线索目标关联

原版关联主要依赖框中心距离，近距多车时容易 ID 交换，长宽互换时误关联。

改进后的 `AssociationScore` 融合多线索：
- 中心距离（按关联门限归一化）；
- 朝向差（按最短弧，且对候选等效表示做对齐后再比较）；
- 长宽比对数差；
- 对齐后两个有向框的 2D IoU（网格采样近似）。

朝向差异过大且 IoU 极低时直接置零分；关联求解沿用 SSP（连续最短路径）分配。可显著降低
近距离车辆 ID 交换与 90° 长宽互换引起的误关联。

---

### 1.4 与原完整 LIMOT 改进版的边界说明

原完整 LIMOT 工作空间中基于 GTSAM 后端的部分改进——因子图速度显式变量（`ObjPosVelFactor` /
`ObjVelPriorFactor`）、跨帧共享尺寸变量（`ObjSizeFactor` / `vertex_id_size`）、前后端阻尼反馈
（`FeedbackFromBackend`）、快速边际与 LM 收敛即停等——**不在本纯前端独立包内**。本包已移除
GTSAM 依赖，用前端 14 维 EKF + 动态目标反哺 ego IEKF 承载目标状态估计与融合；引用或写论文时
请区分"完整 LIMOT+GTSAM 改进版"与"纯前端 EKF-LIOMOT 独立包"。

---

## 二、环境依赖

### 2.1 建图节点依赖（构建与运行本包需要）

| 依赖 | 最低/验证版本 | 用途 |
|---|---|---|
| ROS Noetic | catkin / roscpp | 构建系统与节点运行 |
| ROS 消息 | std_msgs、sensor_msgs、geometry_msgs、nav_msgs、visualization_msgs | 点云/IMU/Odometry/Marker |
| ROS 工具库 | tf、eigen_conversions、pcl_ros | 坐标变换、PCL 与 ROS 桥接 |
| Eigen3 | 3.x（`find_package(Eigen3 REQUIRED)`） | **核心矩阵/线性代数库**：EKF、SO3、MOT 关联全部 Eigen 头文件实现 |
| PCL | ≥ 1.8（Ubuntu 20.04 为 1.10） | 点云容器、滤波、配准 |
| OpenMP | 编译器支持（`find_package(OpenMP QUIET)`） | `h_share_model` 点面残差并行 |
| CMake / g++ | CMake ≥ 3.0.2，C++14 | 编译 |

- 包内自带 **IKFoM toolkit**（`include/IKFoM_toolkit`）与 **ikd-Tree**（`include/ikd-Tree`），
  无需额外安装；
- 已移除/不需要：**GTSAM、Ceres、Open3D、Livox-SDK/livox_ros_driver、Python.h、PyTorch/mmdet3d**；
- 可选运行工具：`rosbag`（回放）、`rviz`（显示 `rviz_cfg/ekfliomot.rviz`）。

参考 apt 安装（Ubuntu 20.04 + ROS Noetic 已配置）：

```bash
sudo apt install ros-noetic-desktop-full ros-noetic-pcl-ros \
  ros-noetic-eigen-conversions libeigen3-dev libpcl-dev
```

### 2.2 检测器依赖（可选；只有启用动态目标检测时才需要）

包内 3D 检测节点 `scripts/detect3d_node.py` 需要 **系统 Python 3.8**（`/usr/bin/python3`，ROS Noetic
系统自带）与以下组合；模型权重需按第三节另行下载：

| 依赖 | 版本 | 说明 |
|---|---|---|
| Ubuntu | 20.04 | ROS Noetic 对应系统 |
| Python | 3.8（`/usr/bin/python3`） | 检测节点与 mmdetection3d 使用 |
| NVIDIA 驱动 + CUDA | CUDA 12.1 | GPU 推荐；无 GPU 可回退 CPU（很慢） |
| torch | 2.4.1（cu121） | 检测推理 |
| mmcv | 2.2.0 | 需匹配 torch 2.4 + cu121 的预编译 wheel |
| mmengine | 0.10.7 | OpenMMLab 运行框架 |
| mmdet | 3.3.0 | 源码安装并放宽 mmcv 版本上限 |
| mmdet3d | 1.4.0 | 源码安装并放宽 mmcv 版本上限 |
| numba / numpy / scipy | 0.58.1 / 1.24.3 / 1.10.1 | mmdet3d 依赖（版本需相互兼容） |
| opencv-python | 4.x（如 4.12.0.88） | mmdet3d 依赖 |

---

## 三、检测器安装与接入（可选）

包内已包含检测节点与模型配置，缺失的只有 Python 深度学习环境和模型权重。按以下步骤安装并下载
权重后，`kitti_odom.launch` 默认即会同时启动检测节点；未安装时请传 `detect3d:=false`，本包仍作为
纯 LiDAR-Inertial 里程计运行。检测器也可以是外部节点，只要按 3.4 节格式发布 `/detect3d` 即可。

### 3.1 安装深度学习 / 检测环境

以下命令作用于**系统 Python 3.8**（确认没有 conda 覆盖 `python3`）：

```bash
/usr/bin/python3 -m pip install --user \
  torch==2.4.1+cu121 --index-url https://download.pytorch.org/whl/cu121
/usr/bin/python3 -m pip install --user mmcv==2.2.0 \
  -f https://download.openmmlab.com/mmcv/dist/cu121/torch2.4/index.html
/usr/bin/python3 -m pip install --user \
  mmengine==0.10.7 numpy==1.24.3 numba==0.58.1 scipy==1.10.1 "opencv-python<5"

# 源码安装 mmdet v3.3.0 与 mmdet3d v1.4.0，并把各自 __init__.py 中的
#   mmcv_maximum_version = '2.2.0'  改为  '2.3.0'
# 验证：
/usr/bin/python3 -c "import torch, mmcv, mmdet, mmdet3d, numpy; \
  print(torch.__version__, mmcv.__version__, mmdet.__version__, mmdet3d.__version__)"
```

> 放宽 `mmcv_maximum_version` 是适配 torch 2.4 + mmcv 2.2.0 wheel 的必要补丁，否则 `import mmdet3d`
> 会报版本不兼容。按实际驱动/CUDA 调整下载源；仅 CPU 时推理很慢，可用于功能验证。

### 3.2 下载模型权重（节点与配置已在包内）

检测节点 `scripts/detect3d_node.py`、启动文件 `launch/detect3d.launch` 以及两个模型配置
（`models/pointpillars_hv_secfpn_8xb6-160e_kitti-3d-3class.py`、
`models/centerpoint_pillar02_second_secfpn_head-circlenms_8xb4-cyclic-20e_nus-3d.py`）已随包提供；
只缺 `.pth` 权重，放入 `models/` 即可（`.gitignore` 已忽略 `models/*.pth`，避免大文件入库）：

| `model_type` | 配置文件（包内/自动定位） | 需下载的权重（放入 `models/`） | 用途 |
|---|---|---|---|
| `kitti_pointpillars`（默认） | `pointpillars_hv_secfpn_8xb6-160e_kitti-3d-3class.py` | `hv_pointpillars_secfpn_6x8_160e_kitti-3d-3class_20220301_150306-37dc2420.pth` | KITTI 域 64 线 |
| `pointpillars_nus` | mmdet3d 仓库自带 `configs/pointpillars/pointpillars_hv_secfpn_sbn-all_8xb4-2x_nus-3d.py`（按 `mmdet3d` 包位置自动定位） | `hv_pointpillars_secfpn_sbn-all_4x8_2x_nus-3d_20210826_225857-f19d00a3.pth` | nuScenes 域 360°±50m，轻量 |
| `centerpoint_nus` | `centerpoint_pillar02_second_secfpn_head-circlenms_8xb4-cyclic-20e_nus-3d.py` | `centerpoint_02pillar_second_secfpn_circlenms_4x8_cyclic_20e_nus_20220811_031844-191a3822.pth` | nuScenes 域 10 类，主干较重 |

默认 KITTI PointPillars 权重下载示例（约 23 MB）：

```bash
mkdir -p ~/workspace/EKF-LIOMOT_ws/src/EKF-LIOMOT/models
wget -O ~/workspace/EKF-LIOMOT_ws/src/EKF-LIOMOT/models/hv_pointpillars_secfpn_6x8_160e_kitti-3d-3class_20220301_150306-37dc2420.pth \
  https://download.openmmlab.com/mmdetection3d/v1.0.0_models/pointpillars/hv_pointpillars_secfpn_6x8_160e_kitti-3d-3class/hv_pointpillars_secfpn_6x8_160e_kitti-3d-3class_20220301_150306-37dc2420.pth
```

可选 nuScenes 权重的下载链接见 mmdetection3d 仓库 `configs/pointpillars/README.md` 与
`configs/centerpoint/README.md` 的 Model Zoo 表格，按上表文件名保存到 `models/`。

### 3.3 启用检测器与验证

方式 A：随建图/跟踪节点一起启动（`detect3d` 默认 `true`，需已按 3.1/3.2 准备好）：

```bash
source ~/workspace/EKF-LIOMOT_ws/devel/setup.bash
roslaunch ekf_liomot kitti_odom.launch
# 可选参数：
#   detect3d:=false     仅运行里程计（未装环境/未下载权重时用这个）
#   model_type:=kitti_pointpillars | pointpillars_nus | centerpoint_nus
#   device:=cuda:0（无 GPU 可设 cpu，较慢；节点会自动回退 CPU）
#   score_thresh:=0.3   cars_only:=false
```

方式 B：单独启动检测器（便于调试，再启动建图节点）：

```bash
source ~/workspace/EKF-LIOMOT_ws/devel/setup.bash
roslaunch ekf_liomot detect3d.launch cloud_topic:=/points_raw
rostopic hz /detect3d              # 应看到持续输出

# 另一个终端
roslaunch ekf_liomot kitti_odom.launch
```

- 不启动检测器时，传 `detect3d:=false` 即可，仅运行里程计，动态目标 MOT / 滤点 / 反哺不激活；
- 也可使用外部检测器，只要订阅点云并在 `/detect3d` 上按 3.4 节格式发布结果即可。

### 3.4 检测消息格式（`std_msgs/Float64MultiArray`）

```
[timestamp,
 type, x, y, z, l, w, h, yaw, score,   # 目标 0
 type, x, y, z, l, w, h, yaw, score,   # 目标 1
 ...]
```

- `timestamp`：该帧 LiDAR 时间（秒），与当前激光帧时间差需在 `detect_max_age=0.6s` 内；
- `type`：0=Car，1=Pedestrian，2=Cyclist（当前 MOT 只跟踪/使用 `type==0`）；
- `x,y,z`：框中心（LiDAR 系），`l,w,h`：长宽高（m），`yaw`：绕 z 轴朝向（rad），`score`：置信度。

---

## 四、构建与运行

### 4.1 独立构建

```bash
# 将本包放在 catkin 工作空间 src/ 下，例如 ~/workspace/EKF-LIOMOT_ws/src/EKF-LIOMOT
cd ~/workspace/EKF-LIOMOT_ws
catkin_make
source devel/setup.bash
```

编译产物：`devel/lib/ekf_liomot/ekf_liomot_mapping`、`devel/lib/ekf_liomot/detect3d_node.py`。

> 若系统存在 conda/其他 Python 覆盖 `python3`，构建前请确保 `/usr/bin/python3`（3.8）优先，
> 例如 `export PATH=/opt/ros/noetic/bin:/usr/local/bin:/usr/bin:/bin`。

### 4.2 运行（KITTI drive_0014 示例）

```bash
source ~/workspace/EKF-LIOMOT_ws/devel/setup.bash
roslaunch ekf_liomot kitti_odom.launch
# 另开终端播放 KITTI bag
rosbag play /path/to/kitti_2011_09_26_drive_0014_synced.bag
```

`kitti_odom.launch` 默认同时启动包内检测节点（`detect3d:=true`）；若尚未准备检测环境/权重，
加 `detect3d:=false` 仅运行里程计。

常用参数：

| 参数 | 默认 | 说明 |
|---|---|---|
| `detect3d:=true` | `true` | 同时启动包内检测节点（需已按第三节装好 Python 环境并下载权重；缺权重时设 `false`） |
| `device:=cuda:0` | `cuda:0` | 检测推理设备；无 GPU 可设 `cpu`（很慢） |
| `model_type:=kitti_pointpillars` | `kitti_pointpillars` | 可选 `kitti_pointpillars` / `pointpillars_nus` / `centerpoint_nus` |
| `score_thresh:=0.3` | `0.3` | 检测置信度阈值 |
| `cars_only:=false` | `false` | 只发布车辆类型框 |
| `dyn_aid:=false` | `true` | 关闭动态目标反哺，做 A/B 对比 |
| `rviz:=false` | `true` | 关闭 RViz |
| `rviz_soft:=true` | `false` | 强制软件渲染（无 GL 环境） |

### 4.3 订阅 / 发布话题

| 方向 | 话题 | 类型 | 说明 |
|---|---|---|---|
| 订阅 | `/points_raw`（可配置 `common.lid_topic`） | `sensor_msgs/PointCloud2` | 激光点云 |
| 订阅 | `/imu_raw`（可配置 `common.imu_topic`） | `sensor_msgs/Imu` | IMU |
| 订阅 | `/detect3d`（包内检测器或外部检测器发布） | `std_msgs/Float64MultiArray` | 3D 检测框 |
| 发布 | `/Odometry` | `nav_msgs/Odometry` | ego 位姿/速度 |
| 发布 | `/path` | `nav_msgs/Path` | 轨迹 |
| 发布 | `/cloud_registered` | `sensor_msgs/PointCloud2` | 配准后点云（RViz 用） |
| 发布 | `/cloud_registered_body` | `sensor_msgs/PointCloud2` | body 系点云 |
| 发布 | `/Laser_map` | `sensor_msgs/PointCloud2` | 地图点云 |
| 发布 | `/limot/mapping/dynamic_boxes` | `visualization_msgs/MarkerArray` | 动态目标框 |

---
