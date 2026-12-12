# 逻辑验证报告

> 由 `tools/verify_logic.py` 自动生成，生成时间：2026-12-11 23:43:44

校验对象：本仓库全部源码 / launch / CMakeLists / package.xml。
校验方式：静态解析 + roslaunch include/arg/remap 展开 + 话题闭环推导（不依赖 ROS 与硬件）。

## 总结论

**✅ 全部通过**：ERROR = 0，WARN = 0

## 分项结果

| 检查项 | 结果 | ERROR | WARN |
| --- | --- | --- | --- |
| python-syntax | PASS | 0 | 0 |
| launch-xml | PASS | 0 | 0 |
| launch-semantics | PASS | 0 | 0 |
| package-deps | PASS | 0 | 0 |
| msg-refs | PASS | 0 | 0 |
| hardcoded-paths | PASS | 0 | 0 |
| assets-config | PASS | 0 | 0 |
| topic-chain | PASS | 0 | 0 |

## 主链路话题闭环

| 话题 | 含义 | 发布者 | 订阅者 | 结论 |
| --- | --- | --- | --- | --- |
| `/livox/lidar` | Livox MID-360 点云 | livox_ros_driver2 | fast_lio | ✅ |
| `/livox/imu` | Livox 内置 IMU | livox_ros_driver2 | fast_lio | ✅ |
| `/Odometry` | FAST-LIO 里程计 | fast_lio | ego_planner, plan_env, waypoint_generator | ✅ |
| `/cloud_registered` | FAST-LIO 注册点云 | fast_lio | plan_env | ✅ |
| `/planning/bspline` | EGO-Planner 轨迹 | ego_planner | ego_planner | ✅ |
| `/planning/pos_cmd` | 轨迹服务器位置指令 | ego_planner, so3_control | pos_bridge, px4_control, so3_control | ✅ |
| `/mavros/setpoint_position/local` | MAVROS 位置指令 | pos_bridge | mavros | ✅ |
| `/move_base_simple/goal` | 目标点(RViz / 视觉) | box_detector | waypoint_generator | ✅ |
| `/box_data` | YOLO 检测框像素坐标 | box_detector | box_detector | ✅ |
| `/camera/color/image_raw` | RealSense 彩色图像 | realsense2_camera | box_detector | ✅ |
