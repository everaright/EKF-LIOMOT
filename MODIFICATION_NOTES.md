# LIMOT stability patch notes

This patch targets the delayed, sudden ego-pose jump reported during long runs.

## Main changes

1. **Separate scan history from graph keyframes**
   - `trackingFrames` stores every processed LiDAR scan for MOT/EKF and dynamic-box filtering.
   - `frames` stores graph keyframes only and remains indexed by `flow`.
   - `saveFrame()` is checked before adding any GTSAM nodes/factors. Non-keyframes no longer create graph variables or run the local LM optimization.
   - Scan-to-scan odometry increments are accumulated from the previous tracking scan. The graph ego BetweenFactor uses the accumulated previous-keyframe-to-current-keyframe transform.
   - Scan-level tracker associations are remapped to the previous graph keyframe by persistent `object_id`.

2. **Use real LiDAR timestamps in target tracking**
   - `LidarSLAMFrame::timestamp` is added.
   - EKF prediction, track history, association prediction and backend feedback use seconds from the LiDAR header instead of `keyframe_id * 0.1`.
   - The displayed/estimated speed uses the actual interval between graph keyframes.

3. **Avoid feeding synthetic missed-detection boxes as independent graph observations**
   - `obj_status == 2` predicted placeholders are excluded from Object Observation Factor construction.
   - Stale detection observations are down-weighted according to `detect_delay`.

4. **Fix target prediction/update bookkeeping**
   - The predicted box is cached before the current detection updates the EKF; `B_pred`, `B_obs`, and `B_post` therefore remain distinct.
   - Missed/predicted frames no longer increment the count of real detection observations.
   - Track position feedback updates the latest history sample.

5. **Remove the incorrectly measured custom pose-change BetweenFactor**
   - The old call used a full interval motion increment as the measurement between two pose-change nodes. That factor expects the relative change between increments, so it is disabled for stability. The original `BTW3Factor` remains active.
   - The `flag2` comparison/assignment typo is corrected.

6. **Carry optimized values forward**
   - After a successful LM solve, the optimized `Values` become the next iteration's initial values.

## Validation status

- `git diff --check`: passed.
- Delimiter/balanced-brace checks on the modified C++ files: passed.
- Full ROS/Catkin build: **not run successfully in this container** because ROS/catkin is not installed (`catkinConfig.cmake` is unavailable). Build and replay testing must be completed in the user's ROS Noetic workspace.

## Build on the ROS Noetic machine

```bash
cd ~/your_catkin_ws
source /opt/ros/noetic/setup.bash
catkin_make
source devel/setup.bash
```

Replay the same bag and compare the pose jump time, keyframe count, and logs beginning with `[LIMOT]`.

## Additional odometry / IMU safety fixes (2026-12-16)

1. **Initialize the first IMU navigation state**
   - The first LiDAR correction now initializes `prevState_` from the LiDAR-derived `prevPose_` and zero `prevVel_` before the next `predict()` call.
   - `prevStateOdom` and `prevBiasOdom` are initialized from the same state/bias.

2. **Reset the optimization IMU timestamp on recovery**
   - `resetParams()` now resets both `lastImuT_imu` and `lastImuT_opt`.
   - A new system initialization starts a fresh optimization timestamp baseline.

3. **Reject invalid IMU integration intervals**
   - The optimizer integration, post-optimization re-propagation, and high-rate propagation skip non-finite or non-positive `dt` values and emit throttled warnings.
   - This prevents duplicate/out-of-order timestamps from being integrated as negative or zero intervals. Large positive gaps are not clamped; they still require dataset-specific validation.

4. **Protect TransformFusion against an empty queue**
   - After removing IMU odometry samples at or before the latest LiDAR correction time, the callback now returns safely if no newer IMU sample remains.

5. **Keep scan-to-scan odometry endpoints current**
   - The first scan establishes an identity increment baseline after IMU roll/pitch/yaw initialization.
   - `scan2MapOptimization()` now updates `incrementalOdometryAffineBack` on every processed scan, including the first scan and the insufficient-feature path. It therefore no longer reuses an uninitialized/stale endpoint.
   - The preintegration baseline is invalidated whenever `cloudInfo.odomAvailable` is false, so recovery re-baselines on the next valid preintegration sample.

## Validation status for the additional fixes

- Source-level patch assertions: passed (all intended replacement points matched exactly).
- Archive integrity and source diff checks: run after packaging.
- Full ROS Noetic/Catkin compilation and rosbag replay: **not run in this environment**; must be completed in the target workspace.
- TF topology was not rewritten in this patch. The hard-coded `lidar_link`, configured `lidarFrame`/`baselinkFrame`, URDF, and bag-provided TF need to be checked together at runtime before changing frame ownership; the source archive alone does not prove that `base_link` has multiple parents.
