# 验证方法与结果（TESTING）

本项目在**没有 ROS、没有飞机、没有雷达**的机器上（本文档的结果是在 macOS 上跑出来的）
也能验证逻辑是否自洽。手段分三层：

1. **静态逻辑校验** —— 解析真实源码/launch/CMake，推导话题链路；
2. **单元测试** —— 把纯逻辑（PX4 模式编解码）抽出来做确定性测试；
3. **无硬件回环** —— 用假 PX4 + 真实 MAVLink 收发，真跑一遍 Offboard 链路。

---

## 快速开始

```bash
# 一次性跑完（会自动在 .venv-verify 里装 pymavlink）
bash tools/run_all_checks.sh

# 只做静态校验
python3 tools/verify_logic.py -v

# 只跑测试
python3 -m unittest discover -s tools/tests -v
```

依赖：Python ≥ 3.6；`pymavlink`（只有第 3 层需要，`pip install pymavlink`）。

---

## 第 1 层：静态逻辑校验（`tools/verify_logic.py`）

它做的是**真实解析**，不是字符串匹配兜底：

- 用 `ElementTree` 解析全部 `.launch`，并像 roslaunch 一样**递归展开 `<include>`、
  对 `<arg>` 求值**（支持 `$(find)`/`$(arg)`/`$(optenv)`/`$(env)`），
  因此 `advanced_param.xml` 里的 `$(arg odometry_topic)` 能正确解析成 `/Odometry`；
- 汇总所有 `<remap>`，区分节点私有命名空间（`ros::NodeHandle n("~")`）；
- 从 C++/Python 里提取 `advertise/subscribe`，**支持参数化话题**
  （`nh.param<string>("common/lid_topic", lid_topic, "/livox/lidar")` 这类写法）；
- 再把这些边跟 remap 一起作用，最后检查主链路 10 条话题是否「有发布者 + 有订阅者 + 类型匹配」。

八项检查：

| 检查项 | 能发现什么问题 |
| --- | --- |
| `python-syntax` | Python 2 残留、缩进/语法错误 |
| `launch-xml` | launch 文件 XML 损坏 |
| `launch-semantics` | 顶层 `<arg value=>` 非法写法、`$(arg x)` 未声明、`$(find pkg)` 指向不存在的包、launch 里的 node 在 CMakeLists 里没有对应可执行目标 |
| `package-deps` | `find_package(catkin COMPONENTS …)` 用了某包但 `package.xml` 没声明（编译顺序问题） |
| `msg-refs` | `#include <pkg/Msg.h>` 或 `pkg::Msg` 在 msg/srv/类里都找不到（编译必失败） |
| `hardcoded-paths` | 残留 `/home/xxx` 等换机即失效的绝对路径 |
| `assets-config` | 权重文件缺失、`xfer_format` 与 FAST-LIO `lidar_type` 不匹配、雷达/本机不同网段 |
| `topic-chain` | 主链路断链（发布者/订阅者/类型不匹配） |

**它真的能抓出问题吗？** 做过破坏性自测：把 `run_in_sim.launch` 里的
`odom_topic` 从 `/Odometry` 改成 `/Odometry_TYPO`，校验器立刻报
`FAST-LIO 里程计 缺少订阅者: /Odometry` 并返回非 0。

---

## 第 2 层：单元测试（`tools/tests/test_px4_mode.py`）

纯标准库，覆盖：

- 8 个主模式的解码（MANUAL/ALTCTL/POSCTL/ACRO/OFFBOARD/STABILIZED/RATTITUDE）；
- AUTO 子模式（MISSION/LAND/TAKEOFF/RTL）；
- `encode()` ↔ `decode()` 往返；
- **回归用例**：`custom_mode == 6` 绝不能被判成 OFFBOARD
  （这正是原始 `test.py` 的错误实现会犯的错）。

---

## 第 3 层：无硬件 Offboard 回环（`tools/tests/test_offboard_loopback.py`）

```
tools/sim_px4.py  (udpin:127.0.0.1:<随机端口>)
        ▲  SET_POSITION_TARGET_LOCAL_NED + GCS 心跳
        │
scripts/check_offboard.py (udpout:127.0.0.1:<同一端口>)
```

- **正向用例**：假飞控收到持续 setpoint（≥5 Hz 持续 1.5 s）+ 地面站心跳后，
  像真机一样从 POSCTL 切到 OFFBOARD（`custom_mode=0x60000`），
  检查脚本必须识别出来、退出码 0、并打印成功；
- **反向用例**：假飞控 `--never-offboard` 时，检查脚本必须超时失败、
  且**不能**打印「成功」或出现 `【OFFBOARD】`（防止测试本身永远为绿）。

---

## 结果快照（本机实测）

```
$ bash tools/run_all_checks.sh

  [PASS] python-syntax          error=0   warn=0   info=1
  [PASS] launch-xml             error=0   warn=0   info=58
  [PASS] launch-semantics       error=0   warn=0   info=1
  [PASS] package-deps           error=0   warn=0   info=1
  [PASS] msg-refs               error=0   warn=0   info=1
  [PASS] hardcoded-paths        error=0   warn=0   info=1
  [PASS] assets-config          error=0   warn=0   info=4
  [PASS] topic-chain            error=0   warn=0   info=32

  合计: ERROR=0  WARN=0  ->  逻辑校验通过 ✅

test_positive_reaches_offboard ... ok
test_negative_never_reports_success ... ok
test_legacy_bug_is_caught ... ok
...
Ran 10 tests in 34.8s
OK
```

主链路闭环（`python3 tools/verify_logic.py -v` 节选）：

```
✔ /livox/lidar                     livox_ros_driver2 -> fast_lio
✔ /livox/imu                       livox_ros_driver2 -> fast_lio
✔ /Odometry                        fast_lio -> ego_planner,plan_env,waypoint_generator
✔ /cloud_registered                fast_lio -> plan_env
✔ /planning/bspline                ego_planner -> ego_planner
✔ /planning/pos_cmd                ego_planner,so3_control -> pos_bridge,px4_control,so3_control
✔ /mavros/setpoint_position/local  pos_bridge -> mavros
✔ /move_base_simple/goal           box_detector -> waypoint_generator
✔ /box_data                        box_detector -> box_detector
✔ /camera/color/image_raw          realsense2_camera -> box_detector
```

---

## 这些验证覆盖不到的部分

- **真实编译**：`catkin_make` 需要在 Ubuntu + ROS Noetic 上跑；
  静态检查能发现「缺消息/缺依赖/节点名错」，但不能替代编译器。
- **真实飞行**：控制律、动力学、飞控参数只在实际飞行中才能验证。
- **算法精度**：FAST-LIO 的漂移、EGO 的避障效果、YOLO 的检测率都需要真实数据。
- **launch 的运行时行为**：roslaunch 的 `if/unless` 条件分支、参数服务器的实际值。

要做实机验证，请按 [RUNBOOK.md](RUNBOOK.md) 走一遍，
并在飞之前用 `scripts/check_offboard.py` 确认能进 OFFBOARD。
