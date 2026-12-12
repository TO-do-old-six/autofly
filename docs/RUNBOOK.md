# 实机运行手册（RUNBOOK）

> 目标：从「上电」到「飞机跟着规划轨迹飞」的完整步骤，含自检与应急。
> 本手册基于仓库里原有的速记（`1` 目录）与 `shfiles/*.sh` 整理，并补上了原速记缺失的控制器环节。

---

## 0. 前置检查（每次上电都做）

### 0.1 硬件连线

- Livox MID-360 通过网线接机载电脑（供电 12 V）；
- PX4 飞控的 **TELEM2**（或 USB）接机载电脑 USB；
- RealSense 走 USB3.0（只有视觉链路需要）；
- 遥控器已对频，**手动模式可用**（这是最后的保命手段）。

### 0.2 网络（雷达）

`ws_livox/src/livox_ros_driver2/config/MID360_config.json` 里：

```json
"host_net_info": { "cmd_data_ip": "192.168.1.5", ... }   // 机载电脑网卡地址
"lidar_configs": [ { "ip": "192.168.1.154" } ]           // 雷达地址
```

机载电脑网卡要配成同网段（`192.168.1.5/24`），然后：

```bash
ping 192.168.1.154
```

### 0.3 串口权限

```bash
# 推荐：把当前用户加入 dialout 组，重新登录后永久生效
sudo usermod -aG dialout $USER
# 临时（每次插拔后可能要重做）
sudo chmod 777 /dev/ttyUSB0
```

### 0.4 CPU 性能模式（可选但建议）

```bash
sudo cpufreq-set -g performance      # 对应原 shfiles/sys.sh
# 确认：
cat /sys/devices/system/cpu/cpu0/cpufreq/scaling_governor
```

---

## 1. 编译

```bash
cd <仓库根目录>
bash scripts/make_all.sh
```

顺序说明见 [ARCHITECTURE.md](ARCHITECTURE.md#6-工作区依赖为什么编译有顺序)。
如果只想重编控制部分：

```bash
bash scripts/make_all.sh ws_flyctrl
```

---

## 2. 启动

### 2.1 一键启动（推荐）

```bash
bash scripts/start_real.sh --port /dev/ttyUSB0 --baud 57600
```

它会按顺序拉起：

| 步骤 | 命令 | 产出话题 | 等待 |
| --- | --- | --- | --- |
| 1 | `roslaunch livox_ros_driver2 msg_MID360.launch` | `/livox/lidar`、`/livox/imu` | 3 s |
| 2 | `roslaunch fast_lio mapping_mid360.launch` | `/Odometry`、`/cloud_registered` | 5 s |
| 3 | `roslaunch ego_planner rviz.launch` | （RViz 界面） | 2 s |
| 4 | `roslaunch ego_planner run_in_sim.launch` | `/planning/pos_cmd` | 3 s |
| 5 | `roslaunch px4_control px4_offboard.launch` | MAVLink setpoint | — |

日志在 `/tmp/autofly_{livox,fastlio,rviz,planner,px4}.log`，Ctrl-C 全部停止。

常用变体：

```bash
bash scripts/start_real.sh --no-controller    # 只感知+规划（自己用 mavros 控制）
bash scripts/start_real.sh --no-rviz          # 无显示器/纯机载
```

### 2.2 手工启动（原速记的方式，已补控制器）

```bash
source /opt/ros/noetic/setup.bash
for ws in ws_livox ws_fastlio ego_planner_ws ws_flyctrl; do source $ws/devel/setup.bash; done

# 1) 雷达
roslaunch livox_ros_driver2 msg_MID360.launch
# 2) 里程计
roslaunch fast_lio mapping_mid360.launch
# 3) 规划器（可视化）
roslaunch ego_planner rviz.launch
# 4) 规划器（本体）
roslaunch ego_planner run_in_sim.launch
# 5) 控制器（原速记漏了这一步！）
roslaunch px4_control px4_offboard.launch serial_port:=/dev/ttyUSB0 baud_rate:=57600
```

> 如果你用 mavros 那条路线，则第 5 步换成：
> ```bash
> roslaunch mavros px4.launch fcu_url:=/dev/ttyUSB0:57600
> roslaunch pos_bridge pos_bridge.launch
> ```
> **两条路线只能二选一**，同时开会导致两路 setpoint 打架。

---

## 3. 起飞前自检

```bash
# 雷达出点（应约 10 Hz）
rostopic hz /livox/lidar
# 里程计（应约 10 Hz，且位置随移动变化）
rostopic hz /Odometry
rostopic echo -n1 /Odometry/pose/pose/position
# 规划器活着
rosnode list | grep ego_planner
# 地图有点（RViz 里能看到障碍物）
rostopic hz /cloud_registered
# 控制器连着飞控（能读到心跳）
python3 scripts/check_offboard.py --conn /dev/ttyUSB0 --baud 57600 --timeout 10
```

`check_offboard.py` 会持续发 setpoint 并打印飞控模式；出现
`🔥 飞控当前模式变为: 【OFFBOARD】` 才说明链路通了。
（**注意**：此时飞机还没解锁，不要在室内做这一步。）

---

## 4. 飞行

1. **手动起飞**：POSCTL 模式起飞到约 1 m，稳定悬停；
2. **给目标点**（二选一）：
   - RViz 里点 **2D Nav Goal**，在机器人前方点一个点（`flight_type=1`）；
   - 或跑视觉链路：`bash scripts/start_vision.sh`，检测到稳定目标后会自动发
     `/move_base_simple/goal`；
3. 观察 RViz 里是否出现绿色轨迹（`/planning/bspline` 对应的虚线/箭头）；
4. **拨遥控器到 OFFBOARD**：飞机开始跟踪轨迹。
   如果飞机不动或原地抽动，立刻拨回 POSCTL —— 常见原因是目标点太远/在障碍物里、
   或者 `/planning/pos_cmd` 没有更新（看 `rostopic hz /planning/pos_cmd`）；
5. 飞行中随时可用 RViz 再点新的目标点（`thresh_replan=0.15` 会触发重规划）。

---

## 5. 降落与结束

1. 拨回 **POSCTL** 手动接管；
2. 手动降落到地面、上锁；
3. Ctrl-C 结束 `start_real.sh`；
4. （如果开了 `pcd_save_en`）确认 `ws_fastlio/src/FAST_LIO/PCD/` 里的文件大小，及时清理。

```bash
# 录包（可选，便于复盘）
bash scripts/record.sh ~/autofly_bags
```

---

## 6. 紧急处置

| 情况 | 处置 |
| --- | --- |
| 飞机朝障碍物冲 | 立刻拨回 POSCTL，手动接管 |
| 飞机漂移/位置跳变 | 立刻 POSCTL 降落；检查 FAST-LIO 是否丢点（`rostopic hz /livox/lidar`） |
| 遥控器失控 | PX4 failsafe（本仓库 `mav.parm` 里有参数快照），保持默认悬停/降落策略 |
| 机载电脑卡死 | 遥控器切手动，物理断电兜底 |
| `/planning/pos_cmd` 停更 | EGO 已 emergency stop，飞机会悬停在最后指令附近；手动接管 |

> 目前**没有**实现「通信中断自动降落」这类看门狗逻辑，属于已知限制（见 README 第 8 节）。

---

## 7. 常见问题（FAQ）

| 现象 | 可能原因 | 排查 |
| --- | --- | --- |
| 飞控红灯常亮 | 没有 GPS 定位（室内正常现象） | 只要模式能进 OFFBOARD、飞机能飞即可，不影响 |
| 雷达没数据 | 网段不对 / 网线没插 / 雷达供电 | `ping 192.168.1.154`，看 `/tmp/autofly_livox.log` |
| `/Odometry` 没有输出 | FAST-LIO 没收到雷达或 IMU | `rostopic hz /livox/lidar /livox/imu`；检查 `mid360.yaml` 话题名 |
| 进不去 OFFBOARD | 没有持续 setpoint / 数传波特率不对 / 没解锁 | 先跑 `check_offboard.py`；确认波特率与 PX4 `SER_TEL2_BAUD` 一致 |
| 飞机不动但模式是 OFFBOARD | `/planning/pos_cmd` 没数据（没目标点 / 规划失败） | `rostopic echo /planning/pos_cmd`；RViz 里看有没有轨迹 |
| RViz 里地图和飞机错位 | 静态 TF `world→camera_init` 没起来 | `rosrun tf tf_echo world camera_init` |
| 视觉一直不出目标 | 模型路径/相机话题不对 | 看 `/tmp/autofly_yolo.log`；`rostopic hz /box_data` |
| 磁盘被占满 | FAST-LIO `pcd_save_en: true` 写 PCD | 关掉 `pcd_save_en` 或定期清理 `PCD/` |

---

## 附录：原始速记对照

仓库压缩包里的 `1/1` 原文（仅作对照，实际请用上面的脚本）：

```
#启动雷达
cd ~/ws_livox
source devel/setup.bash
roslaunch livox_ros_driver2 msg_MID360.launch

#启动里程计
cd ~/ws_fastlio
source devel/setup.bash
roslaunch fast_lio mapping_mid360.launch

#启动规划器（可视化）
cd ~/ego_planner_ws/src/ego-planner
source devel/setup.bash
roslaunch ego_planner rviz.launch

#启动规划器
cd ~/ego_planner_ws/src/ego-planner
source devel/setup.bash
roslaunch ego_planner run_in_sim.launch
```

原速记的问题与说明：

1. **没有启动控制器** —— 规划输出 `/planning/pos_cmd` 没人收，飞机不会动。
   已在第 5 步补上，并提供了 `scripts/start_real.sh`。
2. **工作区根目录不同**：原速记是在 `ego_planner_ws/src/ego-planner` 目录里
   `catkin_make` 的（所以 source 的是那里的 `devel`）。本仓库脚本统一在
   `ego_planner_ws/` 这一层编译，因此 source 的是 `ego_planner_ws/devel/setup.bash`。
   两种方式都能用，**但不要混用**——source 你实际编译出来的那个 `devel` 即可。
3. **家目录硬编码**（`cd ~/ws_livox`）：换机器/换用户名就失效，
   `scripts/*.sh` 已改为按脚本自身位置推导仓库根目录。
