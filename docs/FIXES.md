# 修复清单（FIXES）

本文件记录从「原始压缩包」到「可跑通」之间做的**每一处实质改动**。
每条都写明：现象 → 根因 → 改动。改动都尽量保持原有设计与行为，只修逻辑错误。

---

## A. 会导致跑不起来的问题（阻塞级）

### A1. PX4 模式解析错误 —— 原脚本永远认不出 OFFBOARD

- **文件**：原根目录 `test.py` → 现 `scripts/check_offboard.py` + `tools/px4_mode.py`
- **现象**：脚本提示「拨到 OFFBOARD 看看模式名变没变」，但真机上无论怎么拨都不会打印 `OFFBOARD`。
- **根因**：原实现把 `HEARTBEAT.custom_mode` 当成 0~13 的序号查表（那是 ArduPilot 的风格）。
  PX4 的 `custom_mode` 是 `px4_custom_mode` 联合体打包值：
  `main_mode << 16 | sub_mode << 24`，OFFBOARD 的真值是 `0x00060000 = 393216`，
  而 `6` 在 PX4 里根本不是 OFFBOARD（main_mode=0，属于无效值）。
- **改动**：按 PX4 官方定义重新实现解码（`tools/px4_mode.py`），并在单元测试里加了
  「`custom_mode==6` 不得被判定为 OFFBOARD」的回归用例。
- **参考**：`PX4-Autopilot/msg/px4_custom_mode.h`、pymavlink `interpret_px4_mode()`。

### A2. 视觉节点启动即失败

- **文件**：`detect_ws/src/box_detector/scripts/yolo_center.py`
- **现象**：`rosrun` 后直接抛异常退出。
- **根因**：
  1. `rospy.Publisher` 在 `rospy.init_node()` **之前**创建（模块 import 期），rospy 要求先初始化节点；
  2. 权重路径硬编码 `"/home/bngu2004/detect_ws/src/box_detector/best.pt"`，换机器/换用户名即失效；
  3. `YOLO(...)` 也在 import 期加载，报错栈难读。
- **改动**：改为 `main()` 中先 `init_node` 再建 Publisher/Subscriber；
  权重路径默认取 `包目录/best.pt`，并可用 `~model_path` 参数覆盖；
  权重缺失时 `logfatal` + 明确退出码；顺带把 `imgsz`/`conf`/话题都参数化，
  丢失目标时重置卡尔曼滤波器。

### A3. 缺消息定义，干净编译必然失败

- **文件**：
  `ego_planner_ws/src/ego-planner/src/uav_simulator/Utils/rviz_plugins/src/gamelikeinput.cpp`
  `ego_planner_ws/src/ego-planner/src/uav_simulator/Utils/quadrotor_msgs/`
- **现象**：`rviz_plugins` 编译报 `quadrotor_msgs::SwarmCommand` 未定义。
- **根因**：`gamelikeinput.cpp` 里用了 `quadrotor_msgs::SwarmCommand`（第 54、218 行），
  但对应的 `#include` 被注释掉了，且 `quadrotor_msgs/msg/` 里确实**没有** `SwarmCommand.msg`。
  （仓库里残留的 `librviz_plugins.so` 是更早一次编译的产物，源码已不自洽。）
- **改动**：补回 `msg/SwarmCommand.msg`（字段与原用到的 `header/selection/plan/formation` 一致），
  在 `add_message_files()` 里注册，`generate_messages(DEPENDENCIES)` 加 `std_msgs`，
  并取消 `#include "quadrotor_msgs/SwarmCommand.h"` 的注释。

### A4. package.xml 缺失依赖，catkin 编译顺序会出错

- **文件**：
  - `ws_flyctrl/src/px4_control/package.xml`
  - `ego_planner_ws/src/ego-planner/src/planner/plan_manage/package.xml`
  - `ego_planner_ws/src/ego-planner/src/uav_simulator/Utils/odom_visualization/package.xml`
  - `ego_planner_ws/src/ego-planner/src/uav_simulator/Utils/rviz_plugins/package.xml`
- **现象**：多工作区叠加编译时可能找不到 `quadrotor_msgs` 头文件，或并行编译顺序错误。
- **根因**：`CMakeLists.txt` 里 `find_package(catkin COMPONENTS quadrotor_msgs)` 了，
  但 `package.xml` 没有对应 `<depend>` 声明。
- **改动**：补齐 `<depend>quadrotor_msgs</depend>`（format 1 的包用 `build_depend`+`run_depend`）。

### A5. launch 里 `<arg>` 写法非法

- **文件**：
  - `.../plan_manage/launch/run_in_sim.launch`（`odom_topic`）
  - `.../plan_manage/launch/simple_run.launch`（`map_size_x/y/z`、`odom_topic`）
  - `.../so3_quadrotor_simulator/launch/simulator_example.launch`（`init_x/y/z`）
- **现象**：roslaunch 解析报错 / 参数不生效。
- **根因**：顶层 `<arg name="x" value="..."/>` 里 `value` 只允许出现在 `<include>` 内部；
  顶层应使用 `default=`。原文件里作者已写注释「核心修复：value → default」，但没改完。
- **改动**：全部改为 `default=`，并顺手去掉 `map_size_z` 值前面的多余空格。

### A6. Python 2 语法残留（Noetic 是 Python 3）

- **文件**：
  - `.../Utils/uav_utils/scripts/tf_assist.py`：`except KeyError, e:` → `except KeyError as e:`
  - `.../so3_quadrotor_simulator/include/ode/libs/numeric/odeint/performance/performance.py`：
    `print "..."` → `print("...")`（第三方 ODE 基准脚本，一并清理）
- **现象**：py3 下语法错误，节点无法启动 / 脚本无法运行。

### A7. 运行手册漏了控制器，规划输出没人接收

- **文件**：原 `1` 目录下的速记（未纳入仓库）→ 现 `scripts/start_real.sh` + 两个新 launch
- **现象**：按原速记启动后，`/planning/pos_cmd` 没有订阅者，飞机不会动。
- **根因**：速记只起了 雷达 → FAST-LIO → RViz → EGO-Planner，**没有启动 `ws_flyctrl`**。
- **改动**：新增 `ws_flyctrl/src/px4_control/launch/px4_offboard.launch`、
  `ws_flyctrl/src/pos_bridge/launch/pos_bridge.launch`，
  并在 `scripts/start_real.sh` 里按依赖顺序启动控制器。

---

## B. 健壮性 / 可移植性

### B1. `display_image_node` 回调越界与陈旧数据

- **文件**：`detect_ws/src/box_detector/src/display_image_node.cpp`
- **改动**：
  1. `boxDataCallback` 增加 `msg->data.size() < 6` 判断，避免越界读；
  2. 本帧无检测结果时 `stable_buffer.clear()`，避免用陈旧坐标发布目标点。

### B2. 清除硬编码绝对路径

| 文件 | 原值 | 改为 |
| --- | --- | --- |
| `ws_livox/.../launch_ROS2/*.py`（5 个） | `/home/livox/livox_test.lvx` | `livox_test.lvx` |
| `ws_livox/.../src/livox_ros_driver2.cpp` | 同上（ROS2 参数默认值） | 同上 |
| `sim_test/src/planner/src/livox_ros_driver2/...`（6 处） | 同上 | 同上 |
| `.../local_sensing/src/euroc.cpp` | `/home/denny/Downloads/wkx_bag/data.txt` | 环境变量 `GT_PATH`，默认 `data.txt` |
| `.../local_sensing/src/csv_convert.py` | `/home/wang/bag/...` | 改成命令行工具，默认读当前目录 `data.csv` |
| `realsense_ws/.../scripts/rs2_test.py` | `/home/non_existent_file.txt` | `./non_existent_file.txt` |

### B3. `pose_control` 话题参数化

- **文件**：`ws_flyctrl/src/px4_control/src/pose_control.cpp`
- **改动**：`EGO_TOPIC` 支持 `~ego_topic` 参数覆盖（原来只能改代码重编译），
  便于和 `px4_offboard.launch` 配合。

---

## C. 仓库整理（不是代码修复，但影响能不能用）

### C1. 从压缩包里剔除的内容

| 剔除项 | 原因 |
| --- | --- |
| `snap/`（412 个文件） | 机器上的 snap 商店缓存，与本项目无关 |
| 各工作区 `build/` `devel/` `install/` `log/` | 编译产物，几百 MB，且与机器/路径绑定 |
| 内嵌的 `.git/` 目录（FAST_LIO、ego-planner、livox、realsense、Livox-SDK2） | 会把主仓库变成一堆失效的 submodule 链接；源码本身已完整保留 |
| `sim_test/src/Fast-Drone-250/`（1.2 GB） | 上游参考仓库（含 527 MB 的 ceres/glog 第三方源码与 build 产物），非本系统运行所必需；需要时见 README 中的上游链接 |
| `3rd_party/`（ceres/glog）、`*.pdf`、`*.gif`、`*.pcd`、`*.xlsx`、`*.tlog` | 大体积素材/日志，用 apt 或上游仓库获取 |
| `best.onnx` | 由 `convert.py` 从 `best.pt` 导出，可随时重生成（`.pt` 已保留） |
| `realsense_ws` 的 `build/devel` | 编译产物 |
| 根目录 `test.py` / `convert.py` | 已修正并迁到 `scripts/`、`tools/`（见 A1） |

### C2. 新增内容

| 路径 | 作用 |
| --- | --- |
| `README.md` | 总览、编译/运行、验证、限制 |
| `docs/ARCHITECTURE.md` | 数据流、话题表、坐标系、参数含义 |
| `docs/RUNBOOK.md` | 实机运行手册（含上电时序、紧急处置） |
| `docs/TESTING.md` | 离线验证方法与结果 |
| `docs/VERIFICATION.md` | 由 `tools/verify_logic.py` 自动生成的校验报告 |
| `scripts/make_all.sh` | 按依赖顺序编译全部工作区 |
| `scripts/start_real.sh` | 实机一键启动（雷达→里程计→规划→控制） |
| `scripts/start_vision.sh` | 视觉链路启动（RealSense→YOLO→目标点） |
| `scripts/record.sh` | 关键话题录包 |
| `scripts/check_offboard.py` | Offboard 链路检查（原 `test.py` 修正版） |
| `tools/verify_logic.py` | 离线静态逻辑校验器（8 项检查） |
| `tools/px4_mode.py` | PX4 模式编解码（纯标准库，可单测） |
| `tools/sim_px4.py` | 假飞控（MAVLink），用于无硬件回环测试 |
| `tools/tests/` | 单元测试 + 回环测试 |
| `tools/run_all_checks.sh` | 一键跑完所有离线检查 |
| `.gitignore` | 防止以后再提交编译产物 |
