# EKF-LIOMOT

**仅前端的紧集成 LiDAR-Inertial Odometry + 动态多目标跟踪系统**（独立 ROS Noetic 包 `ekf_liomot`）

EKF-LIOMOT 基于 FAST-LIO 的 IEKF 点面配准前端与 LIMOT 的多目标跟踪（MOT），以独立 catkin 包形式
提供，不再依赖外部 `limot` 工作空间。包内附 3D 检测节点源码与模型配置，模型权重不随仓库分发
（默认放在 `~/.cache/ekf_liomot/models/`，不进仓库也不进 `models/`，需按第三节安装 Python 环境并下载
权重；也兼容外部 `/detect3d`
检测器）。`kitti_odom.launch` 默认启动检测节点（`detect3d:=true`），未装环境/权重时请加
`detect3d:=false` 仅运行里程计。

核心设计：动态目标不只被"剔除"，还作为 **moving landmarks** 反过来约束自车位姿——在静态特征
稀疏（周围全是车、遮挡严重）时用动态目标的高质量相对位姿观测反哺 ego 的 IEKF 更新。

---

## 一、相对原版 LIMOT 的创新与优势

### 1.1 摘要与创新总览

EKF-LIOMOT 是一个仅前端（backend-free）的紧耦合激光-惯性里程计与多目标跟踪框架：以 FAST-LIO 的
迭代卡尔曼滤波（IEKF）点面配准和 ikd-Tree 地图为唯一自车位姿估计框架，把目标检测、数据关联、
14 维目标 EKF 与动态点剔除统一进前端流程。其核心思想是——动态目标不仅被"剔除"，还作为
**moving landmarks** 反过来约束自车位姿：当静态特征稀疏（周围车辆密集、遮挡严重）时，用动态
目标的高质量相对位姿观测反哺 ego 的 IEKF 更新。系统不依赖 GTSAM 因子图、滑窗或后端优化。

相对原版 LIMOT（三次曲线拟合 + 后端因子图），本方法围绕"目标"这一核心对象提出七项学术创新，
分属四个层面：

| 层面 | 创新内容 | 解决的问题 |
|---|---|---|
| 状态估计 | 14 维目标 EKF（恒加速度 + 恒角速度） | 目标无显式速度/加速度与不确定度，漏检即失跟 |
| 融合反哺 | 动态目标作为 moving landmarks 并入 ego IEKF | 静态特征稀疏时精度退化，动态信息只滤不用 |
| 几何一致性 | 包围框表示规范化 + 多线索关联 | 长宽倒置、90°/180° 跳变、近距 ID 交换 |
| 鲁棒与时序 | 配准前 OBB 剔点 + 滞回分类 + 延迟补偿 | 动态鬼影、检测抖动拖框、状态误切换 |

- **状态估计**：连续白噪声 jerk 离散积分构造 Q；NIS 卡方门控 + Joseph 更新；漏检仅 Predict 外推。
- **融合反哺**：body 系平面残差 + 数值雅可比；静态稀缺度自适应权重；仅修平移避免航向歧义。
- **几何与时序**：4 候选马氏距离消解框歧义；距离/朝向/尺寸/IoU 多线索关联；真实时间戳补偿延迟。

### 1.2 五项学术创新速览

| 编号 | 创新点 | 层面 |
|---|---|---|
| 01 | 基于 EKF 的目标级 14 维概率状态估计 | 状态估计 |
| 02 | 动态目标反哺 ego IEKF（moving landmarks） | 融合反哺 |
| 03 | 配准前动态目标 OBB 点云剔除（预测框 ∪ 检测框并集） | 鲁棒与时序 |
| 04 | 包围框表示规范化（离散歧义前置消解） | 几何一致性 |
| 05 | 多线索目标关联（距离/朝向/尺寸/IoU） | 几何一致性 |


---

### 1.3 创新点详述

#### 创新 01 · 基于 EKF 的目标级概率状态估计

**原版做法与局限**

原版 LIMOT 用三次曲线拟合对目标历史位姿做平滑插值，本质是离线几何拟合：不维护速度、加速度等
运动状态，没有协方差概念，无法向未来外推，也无法表达"这次观测有多可信"；一旦漏检，目标轨迹
立即中断。

**改进方案**

为每个被跟踪目标维护独立的 14 维 EKF：

```
状态 x = [ px py pz | vx vy vz | ax ay az | yaw ẏaw | l w h ]   (14 维)
观测 z = [ px py pz | yaw | l w h ]                              (7 维)
模型   恒加速度 + 恒角速度；尺寸近似刚体（过程噪声极小）
```

- **过程 / 测量**：连续白噪声 jerk 离散积分构造 Q（含 dt⁵/20、dt⁴/8、dt³/6 高阶项），变帧率下
  模型一致；真实 LiDAR 时间戳计算 dt，单步上限 1 s 防止长时间中断后 Q 爆炸；自适应 R 由置信度、
  观测距离、点数、检测延迟共同缩放，远/低分/旧框自动降权。
- **鲁棒更新**：NIS 卡方门控（7 自由度，门限 35）——轻度不一致放大 R 软降权，严重不一致直接拒绝；
  Joseph 型协方差更新并强制对称化；漏检只 Predict 不 Update，协方差随时间增长可短时续跟。
- 三次曲线拟合仅作为 `use_ekf=false` 时的兼容回退保留。

**优势**：目标速度、加速度、朝向角速度成为显式状态量；不确定度可用于门控与降权；漏检可外推续跟；
可识别并拒绝异常检测。

---

#### 创新 02 · 动态目标反哺 ego IEKF（moving landmarks）

**原版做法与局限**

原版中检测框只用于跟踪与动态点剔除；静态点面约束不足时（车辆密集、结构退化），动态目标信息
被浪费。本方法把动态目标转化为对自车位姿的直接观测，在 IEKF 更新前注入，与静态点面残差拼入
同一测量向量联合求解。

**改进方案**

- **残差构造**：当前迭代的 ego 位姿 T<sub>WB</sub> 将目标 EKF 先验外推到检测时刻得到预测相对位姿；
  与当前 body 系观测到的目标位姿相减，得 body 系平面残差 `r = [Δx, Δy]`（可选 Δyaw，默认关闭以规避
  矩形朝向 180° 歧义拧偏 ego 航向）；
- **数值雅可比**：按 FAST-LIO 右扰动约定 `T_WB ← T_WB · Exp(δξ)`，中央差分求 `∂r/∂δx`；仅 ego 位姿
  6 列（pos 0–2、rot 3–5）非零；
- **观测噪声**：由位置噪声基值（0.25 m）、目标置信度/距离/时延及目标 EKF 先验协方差共同构成；
- **NIS 门控**：2 自由度硬门限 13.82（99.9%）、软门限 6.25（90%），软门限外按 `nis/soft` 放大 R 降权；
- **静态稀缺度自适应权重**：`w = clamp((static_ref / eff_static)^0.5, 0.60, 2.50)`，`static_ref = 3000`。
  静态充足时 `w≈0.85` 温和参与；周围全是车时 `w` 增大、R 按 `1/w²` 缩小，动态目标承担更多约束；
- **默认策略**：只修平移（`dyn_aid_update_yaw: false`），单帧最多 6 个高质量目标（score ≥ 0.5、2–70 m）。

**优势**：普通场景几乎不损精度，静态特征稀疏的压力场景显著提升定位精度；动态目标从"被剔除的
干扰"变为"可利用的观测"。

---

#### 创新 03 · 配准前动态目标 OBB 点云剔除（预测框 ∪ 检测框）

**原版做法与局限**

原版直接用当帧检测框裁点，检测帧率低于建图帧率或漏检时动态点进入配准与地图，形成车辆
"鬼影/拖尾"并拉偏位姿。

**改进方案**

MOT 判定动态后，取 **预测框 ∪ 检测框的真实几何并集**：当预测框与检测框在中心距离、朝向与 IoU 上
一致时，将两者作为两个独立有向框分别裁点（而非取外接大框），覆盖两框运动的并集区域；漏检或严重
不一致时退化为单个可靠框（预测框或后验框）。各框按速度外推到当前扫描时刻，平面外扩 0.45 m、
垂直外扩 0.35 m，在 scan-to-map 配准与 ikd-Tree 建图之前删除框内点。只影响配准/建图点云，发布给
RViz 的 `/cloud_registered` 来自 `feats_undistort`，动态物体仍可见。

**优势**：并集策略在检测滞后的间隔内仍能覆盖目标真实占据区域，自车位姿不受移动物体拖拽，地图中
不留动态重影；漏检帧仍可依据 EKF 预测继续剔除。

---

#### 创新 04 · 包围框表示规范化（离散歧义前置消解）

3D 检测框中 `(l, w, yaw)` 与 `(w, l, yaw±90°)`、`(l, w, yaw+180°)` 描述同一有向矩形。检测器偶发
在等价表示间切换，直接送入连续 EKF 会造成 ±90°/180° 阶跃与长宽跳变。本方法在观测更新前用 EKF
后验与协方差构造 `S = P + R`，枚举 4 种等价候选并取马氏距离最小者；全部候选超过门限（40）则
不改表示，视为误关联或剧烈机动；次优与最优差距小于阈值（`ambiguous_margin = 1.0`）时保持原表示，
避免近正方形目标来回切换；同步改写 `optimize_t[2]`、`measure_lwh`、`pose_inLidar[2]`、`rotation_zyx[0]`，
保证各模块看到同一个框。从根源消除长宽倒置与朝向跳变，且不引入额外状态或后端计算。

---

#### 创新 05 · 多线索目标关联

原版关联主要依赖框中心距离，近距多车易 ID 交换、长宽互换易误关联。改进后的关联分数融合四类线索：

- **① 中心距离**：按关联门限归一化；
- **② 朝向差**：按最短弧，且对等效表示对齐后比较；
- **③ 长宽比对数差**：抑制长宽互换造成的误关联；
- **④ 2D IoU**：对齐后有向框的网格采样近似；朝向差异过大且 IoU 极低时直接置零。

关联求解沿用 SSP（连续最短路径）分配，可显著降低近距离车辆 ID 交换与长宽互换引起的误关联。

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
只缺 `.pth` 权重。**权重不放进仓库目录**，默认从本地缓存 `~/.cache/ekf_liomot/models/` 读取
（也可用启动参数 `weights_dir:=...` 或环境变量 `EKFLIOMOT_WEIGHTS_DIR` 指定），这样 git 仓库
只有约 1 MB，不会因为大文件提交失败：

| `model_type` | 配置文件（包内/自动定位） | 需下载的权重（放入 `~/.cache/ekf_liomot/models/`） | 用途 |
|---|---|---|---|
| `kitti_pointpillars`（默认） | `pointpillars_hv_secfpn_8xb6-160e_kitti-3d-3class.py` | `hv_pointpillars_secfpn_6x8_160e_kitti-3d-3class_20220301_150306-37dc2420.pth` | KITTI 域 64 线 |
| `pointpillars_nus` | mmdet3d 仓库自带 `configs/pointpillars/pointpillars_hv_secfpn_sbn-all_8xb4-2x_nus-3d.py`（按 `mmdet3d` 包位置自动定位） | `hv_pointpillars_secfpn_sbn-all_4x8_2x_nus-3d_20210826_225857-f19d00a3.pth` | nuScenes 域 360°±50m，轻量 |
| `centerpoint_nus` | `centerpoint_pillar02_second_secfpn_head-circlenms_8xb4-cyclic-20e_nus-3d.py` | `centerpoint_02pillar_second_secfpn_circlenms_4x8_cyclic_20e_nus_20220811_031844-191a3822.pth` | nuScenes 域 10 类，主干较重 |

默认 KITTI PointPillars 权重下载示例（约 19 MB）：

```bash
mkdir -p ~/.cache/ekf_liomot/models
wget -O ~/.cache/ekf_liomot/models/hv_pointpillars_secfpn_6x8_160e_kitti-3d-3class_20220301_150306-37dc2420.pth \
  https://download.openmmlab.com/mmdetection3d/v1.0.0_models/pointpillars/hv_pointpillars_secfpn_6x8_160e_kitti-3d-3class/hv_pointpillars_secfpn_6x8_160e_kitti-3d-3class_20220301_150306-37dc2420.pth
```

> 若你已把权重放在 `models/`，节点也会回退读取 `models/*.pth`；但请不要把 `.pth` 提交进 Git。

可选 nuScenes 权重的下载链接见 mmdetection3d 仓库 `configs/pointpillars/README.md` 与
`configs/centerpoint/README.md` 的 Model Zoo 表格，按上表文件名保存到 `~/.cache/ekf_liomot/models/`。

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
#   weights_dir:=/path/to/models（默认 ~/.cache/ekf_liomot/models）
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


---
