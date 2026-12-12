# autofly — 无人机自主飞行系统（Livox MID-360 + FAST-LIO + EGO-Planner + PX4 + YOLO）

一套完整的「激光雷达里程计 → 自主避障规划 → PX4 Offboard 飞行控制」实机系统，
外加一路基于 RealSense + YOLO 的纸箱视觉检测，可把检测到的目标点直接喂给规划器。
硬件平台对应 Fast-Drone-250 级别的四旋翼。

> 这个仓库由本地工作区压缩包整理而来：**剔除了 build/devel/install 等编译产物与内嵌 .git**，
> 修掉了会导致「跑不起来」的真实问题（硬编码路径、rospy 初始化顺序、PX4 模式解析错误、
> 缺失的消息定义/依赖、launch 参数写法等），并补上了**离线可复现的验证手段**。
> 逐条改动见 [docs/FIXES.md](docs/FIXES.md)。

---

## 1. 逻辑总览

```
                 Livox MID-360
                 ┌───────────────┐
                 │ livox_ros_    │  /livox/lidar (CustomMsg)
                 │ driver2       │  /livox/imu   (sensor_msgs/Imu)
                 └───────┬───────┘
                         │
                 ┌───────▼───────┐  /Odometry            (nav_msgs/Odometry)
                 │  FAST-LIO     │  /cloud_registered    (sensor_msgs/PointCloud2)
                 └───────┬───────┘
                         │
   RViz "2D Nav Goal"    │        ┌──────────────────────────────┐
   ──────────────────────┼───────►│  EGO-Planner                 │
   视觉目标点             │        │  ego_planner_node (FSM)      │
   /move_base_simple/goal│        │   ├─ plan_env / bspline_opt  │
                         │        │   └─ /planning/bspline       │
                         │        │  traj_server                 │
                         │        │   └─ /planning/pos_cmd       │
                         │        └──────────────┬───────────────┘
                         │                       │ quadrotor_msgs/PositionCommand
                         │                       ▼
                         │        ┌──────────────────────────────┐
                         │        │ 控制路线（二选一）            │
                         │        │ A. px4_control: 串口数传直发  │
                         │        │    MAVLink set_position_...  │
                         │        │ B. pos_bridge: 经 mavros      │
                         │        └──────────────┬───────────────┘
                         │                       ▼
                         │                    PX4 飞控（OFFBOARD）
                         │
   RealSense ──► yolo_center.py ──► /box_data ──► display_image_node
                                                    └─► /move_base_simple/goal
```

- **状态估计**：FAST-LIO2（Livox MID-360 点云 + 内置 IMU）→ `/Odometry`、`/cloud_registered`
- **规划**：EGO-Planner（实时局部地图 + B 样条轨迹优化）→ `/planning/pos_cmd`
- **控制**：`quadrotor_msgs/PositionCommand` → 两种路线（直连数传 / mavros）→ PX4 OFFBOARD
- **视觉**：YOLO 检测框 + 深度图 → 相机坐标 →（可选）机器人坐标 → 目标点

坐标系约定：FAST-LIO 与 EGO-Planner 用 **ENU**（`world` 帧），PX4 用 **NED**，
`pose_control` 在发 MAVLink 前把 y、z 取反完成转换。细节见 [docs/ARCHITECTURE.md](docs/ARCHITECTURE.md)。

---

## 2. 目录结构

| 目录 | 内容 | 说明 |
| --- | --- | --- |
| `ws_livox/` | `livox_ros_driver2` | MID-360 驱动，发布 `/livox/lidar`(CustomMsg) 与 `/livox/imu` |
| `ws_fastlio/` | `FAST_LIO` | 激光惯性里程计，实机配置 `config/mid360.yaml` |
| `ego_planner_ws/` | `ego_planner`、`quadrotor_msgs`、`plan_env`… | 规划器主体 + 全套消息 + uav_simulator |
| `ws_flyctrl/` | `px4_control`、`pos_bridge` | **本项目自研**：Planner→PX4 的两条控制路线 |
| `detect_ws/` | `box_detector` + `best.pt` | **本项目自研**：YOLO 纸箱检测与 3D 目标点 |
| `realsense_ws/` | `realsense2_camera`、`realsense2_description` | RealSense 驱动（视觉链路取图） |
| `sim_test/` | `planner`（FAST_LIO + livox） | 仿真/实验用工作区 |
| `Livox-SDK2/` | Livox 官方 SDK | 需要单独编译安装（驱动自带一份，可选） |
| `c_uart_interface_example/` | PX4 官方 MAVLink 串口示例 | 参考实现，不参与本系统构建 |
| `scripts/` | 启动/编译/检查脚本 | `make_all.sh`、`start_real.sh`、`start_vision.sh`、`check_offboard.py`… |
| `tools/` | 离线验证工具 | 逻辑校验器、PX4 模拟器、单元测试 |

共 **25 个 ROS 包 / 57 个 launch 文件**。

---

## 3. 环境依赖

- Ubuntu 20.04 + **ROS Noetic**
- PX4 固件（含 `mavlink` 数传），本仓库附 `mav.parm` 参数快照可对照
- Ceres / PCL / Eigen / OpenCV（EGO-Planner 与 FAST-LIO 编译依赖）
  ```bash
  sudo apt install -y libeigen3-dev libpcl-dev libopencv-dev \
       ros-noetic-cv-bridge ros-noetic-image-transport ros-noetic-tf2-* \
       ros-noetic-mavros ros-noetic-mavros-msgs ros-noetic-pcl-ros
  # Ceres 1.14 或 2.0（EGO-Planner 需要）
  sudo apt install -y libceres-dev
  ```
- 视觉链路额外需要：`pip install ultralytics`、`ros-noetic-realsense2-camera`
- 离线验证工具额外需要：`pip install pymavlink`（只有回环测试用得到）

---

## 4. 编译

工作区之间存在依赖（`ws_flyctrl` 依赖 `ego_planner_ws` 里的 `quadrotor_msgs`），
**必须按顺序编译并叠加环境**，否则会报找不到 `quadrotor_msgs`：

```bash
bash scripts/make_all.sh
```

等价的手工步骤：

```bash
source /opt/ros/noetic/setup.bash
for ws in ws_livox ws_fastlio ego_planner_ws ws_flyctrl detect_ws; do
  ( cd $ws && catkin_make -DCMAKE_BUILD_TYPE=Release )
  source $ws/devel/setup.bash        # 关键：叠加到 ROS_PACKAGE_PATH
done
```

> 也可以在整个仓库根目录用 `colcon build`（原工作区里就有 colcon 的 build/install 痕迹），
> 但对这种多工作区结构，逐工作区 `catkin_make` + `source` 更可控。

---

## 5. 实机运行

```bash
# 一键启动：雷达 → FAST-LIO → RViz → EGO-Planner → PX4 Offboard 控制器
bash scripts/start_real.sh --port /dev/ttyUSB0 --baud 57600

# 仅感知+规划（你自己用 mavros 控制时）
bash scripts/start_real.sh --no-controller
```

自检与飞行流程：

```bash
rostopic hz   /livox/lidar            # 雷达
rostopic hz   /Odometry               # FAST-LIO
rostopic echo /planning/pos_cmd       # 收到目标点后才有输出
python3 scripts/check_offboard.py --conn /dev/ttyUSB0 --baud 57600   # 验证能进 OFFBOARD
```

1. 手动 POSCTL 起飞到 ~1 m 悬停；
2. RViz 里用 **2D Nav Goal** 给目标点（或跑 `scripts/start_vision.sh` 用视觉给目标）；
3. 遥控器拨到 **OFFBOARD**，飞机开始跟踪规划轨迹；
4. 任何异常立即拨回 POSCTL / 手动接管。

完整步骤（含上电时序、日志位置、紧急处理）见 [docs/RUNBOOK.md](docs/RUNBOOK.md)。

---

## 6. 无硬件验证（本项目重点）

整套逻辑可以在 **没有 ROS、没有飞机、没有雷达** 的机器上（macOS/Linux 均可）验证：

```bash
# 1) 静态逻辑校验：解析全部 launch/CMake/源码，推导话题链路是否闭环
python3 tools/verify_logic.py            # 报告写入 docs/VERIFICATION.md

# 2) 单元测试 + PX4 模拟器回环测试
python3 -m unittest discover -s tools/tests -v

# 或者一键全跑
bash tools/run_all_checks.sh
```

`tools/verify_logic.py` 会检查 8 个维度：

| 检查项 | 内容 |
| --- | --- |
| `python-syntax` | 所有 `.py` 能否在 Python 3 下编译 |
| `launch-xml` | 所有 `.launch` XML 合法性 |
| `launch-semantics` | `<arg value>` 误用、`$(find)`/`$(arg)` 可解析性、node 可执行体是否真实存在 |
| `package-deps` | `find_package(catkin COMPONENTS …)` 与 `package.xml` 是否一致 |
| `msg-refs` | C++ 里 `#include <pkg/Msg.h>` / `pkg::Msg` 是否真有对应 msg/srv/类 |
| `hardcoded-paths` | 是否残留 `/home/xxx` 这类换机即失效的绝对路径 |
| `assets-config` | 模型权重、`xfer_format` 与 FAST-LIO `lidar_type` 匹配、雷达网段 |
| `topic-chain` | 把 roslaunch 的 include/arg/remap 全部展开后，10 条主链路话题是否闭环 |

`tools/sim_px4.py` 扮演假飞控，`scripts/check_offboard.py` 用真实 MAVLink 与之通信，
`tools/tests/test_offboard_loopback.py` 做正反两个用例（能进 OFFBOARD / 不会误报成功）。

---

## 7. 本次整理修了什么

按影响排序（逐条详见 [docs/FIXES.md](docs/FIXES.md)）：

1. **PX4 模式解析错误**：`test.py` 把 `custom_mode` 当成 0~13 查表（ArduPilot 式），
   而 PX4 是 `(main_mode<<16)|(sub_mode<<24)`，OFFBOARD 真值 `0x60000`。
   原脚本**永远认不出 OFFBOARD**。已改为正确解码（`tools/px4_mode.py`）。
2. **视觉节点启动即崩**：`yolo_center.py` 在 `rospy.init_node()` 之前创建 Publisher；
   且权重路径硬编码 `/home/…/best.pt`。已改为先初始化、路径用参数/相对路径。
3. **缺消息定义导致编译失败**：`rviz_plugins` 用了 `quadrotor_msgs/SwarmCommand`，
   但 `quadrotor_msgs` 里没有该 `.msg`（头文件被注释掉），干净编译必然失败。已补回。
4. **依赖声明缺失**：`px4_control`、`ego_planner`、`odom_visualization`、`rviz_plugins`
   的 `package.xml` 没声明 `quadrotor_msgs`，影响 catkin 编译顺序。已补齐。
5. **launch 参数写法非法**：`run_in_sim.launch` 等把顶层 `<arg>` 写成 `value=`，
   应为 `default=`（作者原注释也写了这个修复方向）。已改。
6. **Python 2 语法残留**：`uav_utils/scripts/tf_assist.py` 的 `except KeyError, e:` 在
   Noetic(py3) 下直接语法错误。已改。
7. **运行时健壮性**：`display_image_node` 读 `/box_data` 无长度校验（越界风险）、
   丢目标后不清缓存（会用陈旧坐标发目标点）。已修。
8. **硬编码路径清理**：livox ROS2 默认路径、EuRoC 评测脚本、realsense 测试脚本等。
9. **补上缺失的启动入口**：原 `1/1` 速记只起了雷达/里程计/规划器，**没有启动控制器**，
   规划输出无人接收。已补 `px4_control/launch/px4_offboard.launch`、
   `pos_bridge/launch/pos_bridge.launch` 与 `scripts/start_real.sh`。

---

## 8. 状态与已知限制

已验证（可复现）：

- 静态逻辑校验 **8/8 通过**（0 ERROR / 0 WARN），主链路 10 条话题全部闭环；
- PX4 模式解码单元测试通过，含「原始错误实现会误判」的回归用例；
- 无硬件 Offboard 回环：`check_offboard.py` 能通过真实 MAVLink 让模拟 PX4 从
  POSCTL 切到 OFFBOARD，反向用例不会误报。

未验证（本机是 macOS，没有 ROS/硬件）：

- `catkin_make` 的真实编译结果、`roslaunch` 的实际启动；
- 真实飞行、YOLO 推理精度、RealSense 取流。

已知限制：

- `display_image_node` 相机内参写死为 `fx=fy=610, cx=320, cy=240`，换相机/分辨率要改；
- 视觉给的 `/move_base_simple/goal` 的 `z` 固定 0（贴地），上机需按飞行高度调整；
- `ws_flyctrl` 的两条控制路线**只能二选一**，同时启动会互相打架；
- 规划器与控制器之间没有失控保护/超时降落逻辑（建议加 EGO 的 emergency stop 或 PX4 failsafe）。

---

## 9. 第三方来源与许可

本仓库聚合了多个上游项目，各自保留原许可文件：

- [FAST_LIO](https://github.com/hku-mars/FAST_LIO)（GPL-2.0）
- [ego-planner](https://github.com/ZJU-FAST-Lab/ego-planner)（GPL-3.0）
- [livox_ros_driver2](https://github.com/Livox-SDK/livox_ros_driver2)、[Livox-SDK2](https://github.com/Livox-SDK/Livox-SDK2)（MIT）
- [realsense-ros](https://github.com/IntelRealSense/realsense-ros)（Apache-2.0）
- [c_uart_interface_example](https://github.com/PX4/c_uart_interface_example)（BSD）
- 自研部分：`ws_flyctrl/`、`detect_ws/`、`scripts/`、`tools/`、以及各处的实机配置与参数。
