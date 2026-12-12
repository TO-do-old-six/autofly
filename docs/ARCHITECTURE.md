# 架构与数据流

本文回答三个问题：**数据怎么流**、**坐标怎么变**、**参数什么意思**。

---

## 1. 分层

| 层 | 包 | 输入 | 输出 |
| --- | --- | --- | --- |
| 感知（点云） | `livox_ros_driver2` | 雷达 UDP 数据 | `/livox/lidar`、`/livox/imu` |
| 状态估计 | `fast_lio` | `/livox/lidar`、`/livox/imu` | `/Odometry`、`/cloud_registered` |
| 规划 | `ego_planner`(+`plan_env`/`bspline_opt`/`path_searching`/`traj_utils`) | `/Odometry`、`/cloud_registered`、目标点 | `/planning/bspline` → `/planning/pos_cmd` |
| 控制 | `px4_control`（直连数传）/ `pos_bridge`（mavros） | `/planning/pos_cmd` | MAVLink setpoint → PX4 |
| 视觉 | `box_detector`(+`yolo_center.py`) | `/camera/color/image_raw`、深度图 | `/box_data` → `/move_base_simple/goal` |

---

## 2. 话题表（实机链路）

| 话题 | 类型 | 发布者 | 订阅者 | 备注 |
| --- | --- | --- | --- | --- |
| `/livox/lidar` | `livox_ros_driver2/CustomMsg` | livox_ros_driver2 | fast_lio | `xfer_format=1` |
| `/livox/imu` | `sensor_msgs/Imu` | livox_ros_driver2 | fast_lio | 雷达内置 IMU |
| `/Odometry` | `nav_msgs/Odometry` | fast_lio | ego_planner, plan_env, waypoint_generator | 帧 `camera_init` → `body` |
| `/cloud_registered` | `sensor_msgs/PointCloud2` | fast_lio | plan_env | 世界系点云 |
| `/planning/bspline` | `ego_planner/Bspline` | ego_planner(Fsm) | traj_server | 轨迹 |
| `/planning/pos_cmd` | `quadrotor_msgs/PositionCommand` | traj_server | px4_control / pos_bridge | 位置+速度+偏航 |
| `/mavros/setpoint_position/local` | `geometry_msgs/PoseStamped` | pos_bridge | mavros | 只有走 mavros 路线时 |
| `/move_base_simple/goal` | `geometry_msgs/PoseStamped` | RViz / display_image_node | waypoint_generator | 目标点 |
| `/camera/color/image_raw` | `sensor_msgs/Image` | realsense2_camera | yolo_center.py、display_image_node | 640×480 |
| `/camera/aligned_depth_to_color/image_raw` | `sensor_msgs/Image` | realsense2_camera | display_image_node | 16UC1，毫米 |
| `/box_data` | `std_msgs/Int32MultiArray` | yolo_center.py | display_image_node | `[u,v,x1,y1,x2,y2]`，无目标时全 0 |
| `/transformed_pose` | `geometry_msgs/PoseStamped` | display_image_node | （无订阅者） | 机器人基座系下的目标，调试用 |

> 这张表由 `tools/verify_logic.py` 的 `topic-chain` 检查自动核对，改代码后跑一次即可确认没断链。

### 关键 remap 关系（`run_in_sim.launch` + `advanced_param.xml`）

```
ego_planner_node:  /odom_world       <- /Odometry            (arg odom_topic)
                   /grid_map/cloud   <- /cloud_registered    (arg cloud_topic)
                   /grid_map/odom    <- /Odometry
traj_server:       /position_cmd     -> /planning/pos_cmd
waypoint_generator: ~goal            -> /move_base_simple/goal
                    ~odom            -> /Odometry
```

---

## 3. 坐标系

| 环节 | 坐标系 | 说明 |
| --- | --- | --- |
| FAST-LIO | `camera_init` → `body` | 以开机时刻的 IMU 位姿为原点（ENU 式右手系） |
| EGO-Planner | `world`（参数 `grid_map/frame_id`） | 直接把 `/Odometry` 的位置当作世界坐标，**不做 TF 变换** |
| 桥梁 | `world` ↔ `camera_init` | `run_in_sim.launch` 里一条静态 TF：`world → camera_init`（单位变换），使 RViz 显示一致 |
| PX4 | NED（北-东-地） | `px4_control` 发送前做 `py = -y`、`pz = -z`（ENU→NED） |
| 相机 | 相机光学系（x 右、y 下、z 前） | `display_image_node` 用 `transformCameraToRobot()` 转到机体系 |

要点：

- 因为 EGO 用里程计位姿**直接**当世界坐标，所以 `world` 实际上就是 `camera_init`；
  静态 TF 只是给 RViz/其它节点看的。
- 高度是 EGO 的 `z`（ENU，向上为正）；发到 PX4 时取反成 NED 的下。
  位置目标里 `z` 给 0 意味着「贴地」，正常飞行应在 1 m 以上。

---

## 4. 关键参数

### FAST-LIO（`ws_fastlio/src/FAST_LIO/config/mid360.yaml`）

| 参数 | 值 | 说明 |
| --- | --- | --- |
| `common/lid_topic` | `/livox/lidar` | 必须与驱动输出一致 |
| `common/imu_topic` | `/livox/imu` | |
| `preprocess/lidar_type` | `1` | 1 = Livox（CustomMsg）；驱动 `xfer_format` 必须也是 1 |
| `preprocess/scan_line` | `4` | MID-360 线数（FAST-LIO 内部用） |
| `preprocess/blind` | `0.5` | 0.5 m 内点云丢弃（近处遮挡） |
| `mapping/det_range` | `100` | 最大探测距离 |
| `mapping/extrinsic_T` | `[-0.011,-0.02329,0.04412]` | IMU→LiDAR 平移（按实际安装标定） |
| `pcd_save/pcd_save_en` | `true` | **注意**：退出时会写 PCD 到 `PCD/`，长飞行会很大，按需关闭 |

### EGO-Planner（`run_in_sim.launch` / `advanced_param.xml`）

| 参数 | 值 | 说明 |
| --- | --- | --- |
| `map_size_x/y/z` | 40 / 40 / 3.0 m | 局部地图尺寸 |
| `grid_map/resolution` | 0.1 m | 栅格分辨率 |
| `grid_map/obstacles_inflation` | 0.099 m | 膨胀层（≈1 格） |
| `manager/max_vel` | 2.0 m/s | 最大速度 |
| `manager/max_acc` | 3.0 m/s² | 最大加速度 |
| `manager/max_jerk` | 4.0 | 最大加加速度 |
| `fsm/planning_horizon` | 7.5 m | ≈ 1.5× 感知距离 |
| `fsm/flight_type` | `1` | 1 = 用 RViz "2D Nav Goal"；2 = 用预设航点 |
| `grid_map/virtual_ceil_height` | 2.5 m | 虚拟天花板（防撞顶） |
| `grid_map/ground_height` | -0.5 m | 地面高度 |

预设航点（`flight_type=2` 时生效）：一个 15 m 见方的方形航线，高度 1 m。

### 控制（`px4_control` / `pos_bridge`）

| 项 | 值 | 说明 |
| --- | --- | --- |
| 发送频率 | 10 Hz | `ros::Rate rate(10)` |
| `type_mask` | `4032` = `0b111111000000` | 忽略加速度(6-8)、力(9)、偏航(10)、偏航角速度(11)；**只用位置+速度** |
| 心跳 | 1 Hz，`MAV_TYPE_ONBOARD_CONTROLLER` | PX4 需要机载计算机心跳才会保持 OFFBOARD |
| 串口默认 | `/dev/ttyUSB0` 57600 | 可在 launch 里改 |
| NED 转换 | `y→-y, z→-z` | 位置与速度都要转 |

`PositionCommand` 实际用到字段：`position`、`velocity`、`yaw`；`acceleration` 目前被 type_mask 忽略。

---

## 5. 视觉链路（`detect_ws`）

```
图像 (u,v) + 深度 z  -->  相机系 3D:  x = (u-cx)*z/fx , y = (v-cy)*z/fy , z = 深度
                            |
                            | 滑动平均(窗口 5) + 连续 5 帧稳定判定(三轴极差 < 5cm)
                            ▼
              /move_base_simple/goal :  x = z_smooth , y = -x_smooth , z = 0
              /transformed_pose      :  相机系经安装旋转/平移转到 base_footprint
```

细节：

- 深度取**检测框 ROI 的中位数**（只统计 50–5000 mm 的有效值），抗噪；
- 相机内参目前写死：`fx=fy=610, cx=320, cy=240`（640×480）；
- `/box_data` 无目标时 6 个 0，`display_image_node` 据此丢弃该帧并清空稳定缓存；
- **注意**：`/move_base_simple/goal` 的 `z` 固定 0，是「地面上的目标」；
  上机时要么让飞控另给高度，要么改 `display_image_node.cpp` 里的 `goal.pose.position.z`；
- `y = -x_smooth` 是相机 y（向下为正）转机体 y（向左为正）的符号处理。
  如果装了俯仰/偏航，需要把 `transformCameraToRobot()` 里的 `pitch/yaw/Tx/Ty/Tz` 填上。

---

## 6. 工作区依赖（为什么编译有顺序）

```
ws_livox        (livox_ros_driver2)         独立
ws_fastlio      (FAST_LIO)                  依赖 livox_ros_driver2 的消息
ego_planner_ws  (quadrotor_msgs 等)         独立，但提供 quadrotor_msgs
ws_flyctrl      (px4_control/pos_bridge)    依赖 quadrotor_msgs ← ego_planner_ws
detect_ws       (box_detector)              独立
```

因此必须 **ego_planner_ws 先于 ws_flyctrl** 编译，且要把 `ego_planner_ws/devel/setup.bash`
叠加进环境（`scripts/make_all.sh` 已按此顺序处理）。
