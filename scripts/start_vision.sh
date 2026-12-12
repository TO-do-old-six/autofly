#!/usr/bin/env bash
# 视觉目标链路启动：RealSense -> YOLO 检测 -> 3D 反投影 -> /move_base_simple/goal
#
# 数据流:
#   /camera/color/image_raw                     (RealSense 彩色图)
#     -> yolo_center.py        -> /box_data     (检测框像素坐标 [u,v,x1,y1,x2,y2])
#     -> display_image_node    -> /move_base_simple/goal (给 EGO-Planner 的目标点)
#
# 前置：感知与规划链路已用 scripts/start_real.sh 起好（至少要有 /Odometry）。
#
# 用法:  bash scripts/start_vision.sh [--model /path/to/best.pt]
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
SETUP_ROS="${ROS_SETUP:-/opt/ros/noetic/setup.bash}"
MODEL="$ROOT/detect_ws/src/box_detector/best.pt"

while [[ $# -gt 0 ]]; do
  case "$1" in
    --model) MODEL="$2"; shift 2 ;;
    -h|--help) sed -n '1,15p' "$0"; exit 0 ;;
    *) echo "未知参数: $1" >&2; exit 1 ;;
  esac
done

# shellcheck disable=SC1090
source "$SETUP_ROS"
for ws in ws_livox ws_fastlio ego_planner_ws ws_flyctrl detect_ws; do
  [[ -f "$ROOT/$ws/devel/setup.bash" ]] && source "$ROOT/$ws/devel/setup.bash"
done

PIDS=()
cleanup() { for pid in "${PIDS[@]:-}"; do kill "$pid" 2>/dev/null || true; done; wait 2>/dev/null || true; }
trap cleanup INT TERM

echo "[1/3] 启动 RealSense（需要 ROS 包 realsense2_camera）..."
roslaunch realsense2_camera rs_camera.launch align_depth:=true >/tmp/autofly_realsense.log 2>&1 &
PIDS+=($!)
sleep 5

echo "[2/3] 启动 YOLO 检测节点（权重: $MODEL）..."
python3 "$ROOT/detect_ws/src/box_detector/scripts/yolo_center.py" \
  _model_path:="$MODEL" >/tmp/autofly_yolo.log 2>&1 &
PIDS+=($!)
sleep 3

echo "[3/3] 启动 3D 目标点发布节点（需要图形界面显示窗口）..."
rosrun box_detector display_image_node >/tmp/autofly_vision.log 2>&1 &
PIDS+=($!)

cat <<'TIP'

================= 视觉链路已启动 =================
自检：
  rostopic hz   /camera/color/image_raw
  rostopic echo /box_data
  rostopic echo /move_base_simple/goal     # 目标稳定后才会发布

注意：
  * display_image_node 里的相机内参 fx/fy/cx/cy 目前是写死的 (610/610/320/240)，
    若换成其它分辨率/相机，请改 detect_ws/src/box_detector/src/display_image_node.cpp。
  * 视觉给出的 goal 的 z 固定为 0（贴地），飞机上要配合飞行高度使用，
    详见 docs/ARCHITECTURE.md 的“视觉目标”一节。

按 Ctrl-C 停止。
TIP

wait
