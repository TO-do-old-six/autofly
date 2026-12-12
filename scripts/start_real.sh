#!/usr/bin/env bash
# 实机一键启动（按依赖顺序拉起飞控链路）
#
#   1. Livox MID-360 驱动      -> /livox/lidar, /livox/imu
#   2. FAST-LIO 里程计         -> /Odometry, /cloud_registered
#   3. EGO-Planner 规划器      -> /planning/bspline -> /planning/pos_cmd
#   4. (可选) RViz 可视化
#   5. PX4 Offboard 控制器     -> 数传 -> 飞控
#
# 用法:
#   bash scripts/start_real.sh                          # 默认 /dev/ttyUSB0 57600
#   bash scripts/start_real.sh --port /dev/ttyACM0 --baud 115200
#   bash scripts/start_real.sh --no-controller          # 只起感知+规划（自己用 mavros 控制时）
#   bash scripts/start_real.sh --no-rviz
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
SETUP_ROS="${ROS_SETUP:-/opt/ros/noetic/setup.bash}"

PORT=/dev/ttyUSB0
BAUD=57600
WITH_RVIZ=1
WITH_CONTROLLER=1

while [[ $# -gt 0 ]]; do
  case "$1" in
    --port) PORT="$2"; shift 2 ;;
    --baud) BAUD="$2"; shift 2 ;;
    --no-rviz) WITH_RVIZ=0; shift ;;
    --no-controller) WITH_CONTROLLER=0; shift ;;
    -h|--help) sed -n '1,20p' "$0"; exit 0 ;;
    *) echo "未知参数: $1" >&2; exit 1 ;;
  esac
done

# shellcheck disable=SC1090
source "$SETUP_ROS"
for ws in ws_livox ws_fastlio ego_planner_ws ws_flyctrl detect_ws; do
  if [[ -f "$ROOT/$ws/devel/setup.bash" ]]; then
    # shellcheck disable=SC1090
    source "$ROOT/$ws/devel/setup.bash"
  fi
done

PIDS=()
cleanup() {
  echo
  echo "正在停止已启动的节点 ..."
  for pid in "${PIDS[@]:-}"; do
    kill "$pid" 2>/dev/null || true
  done
  wait 2>/dev/null || true
  echo "已停止。"
}
trap cleanup INT TERM

echo "[1/4] 启动 Livox MID-360 驱动 ..."
roslaunch livox_ros_driver2 msg_MID360.launch >/tmp/autofly_livox.log 2>&1 &
PIDS+=($!)
sleep 3

echo "[2/4] 启动 FAST-LIO 里程计 ..."
roslaunch fast_lio mapping_mid360.launch >/tmp/autofly_fastlio.log 2>&1 &
PIDS+=($!)
sleep 5

if [[ "$WITH_RVIZ" == "1" ]]; then
  echo "[3/4] 启动 RViz（用 2D Nav Goal 给目标点）..."
  roslaunch ego_planner rviz.launch >/tmp/autofly_rviz.log 2>&1 &
  PIDS+=($!)
  sleep 2
else
  echo "[3/4] 跳过 RViz"
fi

echo "[4/4] 启动 EGO-Planner ..."
roslaunch ego_planner run_in_sim.launch >/tmp/autofly_planner.log 2>&1 &
PIDS+=($!)
sleep 3

if [[ "$WITH_CONTROLLER" == "1" ]]; then
  echo "启动 PX4 Offboard 控制器 (${PORT} @ ${BAUD}) ..."
  roslaunch px4_control px4_offboard.launch serial_port:="$PORT" baud_rate:="$BAUD" \
    >/tmp/autofly_px4.log 2>&1 &
  PIDS+=($!)
  sleep 2
fi

cat <<'TIP'

================= 启动完成 =================
自检（另开终端）：

  rostopic hz /livox/lidar          # 雷达点云
  rostopic hz /Odometry             # FAST-LIO 里程计
  rostopic echo /planning/pos_cmd   # 规划器输出（有目标点后才有）
  python3 scripts/check_offboard.py --conn /dev/ttyUSB0   # 确认能进 OFFBOARD

飞行流程：
  1) 手动（POSCTL）起飞到 1m 左右悬停
  2) 在 RViz 用 "2D Nav Goal" 给目标点，或跑 scripts/start_vision.sh 用视觉给目标
  3) 拨遥控器到 OFFBOARD，飞机开始跟踪规划轨迹
  4) 异常时立刻拨回 POSCTL/手动接管

日志：/tmp/autofly_{livox,fastlio,planner,px4,rviz}.log
按 Ctrl-C 停止全部节点。
TIP

wait
