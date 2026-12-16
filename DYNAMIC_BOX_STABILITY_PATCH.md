# LIMOT 动态框稳定性补丁说明

本补丁基于 `LIMOT_stability_fixed_20261216.zip`。

## 修改内容

1. **多线索目标关联**：从仅使用中心距离改为中心距离、方向、长宽比例和 2D IoU 联合评分；比较 `(l,w,yaw)` 的等价表示，降低近距离车辆 ID 交换和 90 度长宽互换造成的误关联。
2. **动态分类滞回**：进入动态状态要求连续两帧超过阈值余量，退出要求连续三帧低于阈值余量，减少速度临界值附近红/蓝框切换。
3. **检测/漏检统一显示滤波**：为每个 track 维护 `[x,y,z,yaw,l,w,h]` 显示状态；真实检测帧和预测占位帧均经过同一平滑器。位置、yaw、尺寸分别滤波，并限制异常单帧显示变化。显示滤波不回写 EKF、动态点过滤或图优化。
4. **预测占位框继承姿态**：漏检占位对象继承上一帧 yaw / pose_inLidar / 尺寸状态，避免默认零 yaw。
5. **稳定 Marker ID**：RViz Marker ID 使用 object_id，不再使用每帧数组顺序；只删除消失目标，不再每帧 DELETEALL。
6. **发布时机**：非关键帧在跟踪完成后发布；关键帧在图优化和后端状态反馈后发布。
7. **新增可调显示参数**：`disp_yaw_alpha`、`disp_size_alpha`、`disp_max_speed`、`disp_max_yaw_rate`、`disp_max_dim_step`。

## 重要说明

- 平滑只作用于 RViz 显示，不把显示结果反馈给 EKF、动态点云过滤或因子图，避免引入额外闭环。
- 关联门限和显示限幅是工程稳健性措施，仍需使用相同 KITTI Bag 验证；若目标真实运动超过设定上限，应按数据调整参数。
- 当前执行环境没有 ROS Noetic / Catkin 编译环境，未声称完成 ROS 编译或 Bag 实测。

## 建议验证

1. `catkin_make`。
2. 使用同一 KITTI Bag、同一 CenterPoint 检测输出复现。
3. 同时录制 `/limot/mapping/dynamic_boxes`、`/detect3d`、`/limot/mapping/odometry`。
4. 检查红框是否仍出现 ID 跳变、90 度翻转或尺寸阶跃。
