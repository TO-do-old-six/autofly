#!/usr/bin/env bash
# 依次编译全部工作区（注意顺序：ws_flyctrl 依赖 ego_planner_ws 里的 quadrotor_msgs）
#
#   ws_livox        Livox MID-360 驱动（自带 livox SDK）
#   ws_fastlio      FAST-LIO 激光惯性里程计
#   ego_planner_ws  EGO-Planner + quadrotor_msgs + uav_simulator
#   ws_flyctrl      PX4 Offboard 控制（依赖上面的 quadrotor_msgs）
#   detect_ws       YOLO 纸箱检测
#
# 用法:  bash scripts/make_all.sh             # Release 编译全部
#        bash scripts/make_all.sh ws_flyctrl  # 只编译某一个
set -euo pipefail

ROOT="$(cd "$(dirname "${BASH_SOURCE[0]}")/.." && pwd)"
SETUP_ROS="${ROS_SETUP:-/opt/ros/noetic/setup.bash}"
ORDER=(ws_livox ws_fastlio ego_planner_ws ws_flyctrl detect_ws)

if [[ ! -f "$SETUP_ROS" ]]; then
  echo "找不到 ROS 环境: $SETUP_ROS （用 ROS_SETUP=/path/to/setup.bash 指定）" >&2
  exit 1
fi
# shellcheck disable=SC1090
source "$SETUP_ROS"

targets=("${ORDER[@]}")
if [[ $# -gt 0 ]]; then
  targets=("$@")
fi

for ws in "${targets[@]}"; do
  if [[ ! -d "$ROOT/$ws/src" ]]; then
    echo "[skip] $ws 不存在" >&2
    continue
  fi
  echo "==================== 编译 $ws ===================="
  ( cd "$ROOT/$ws" && catkin_make -DCMAKE_BUILD_TYPE=Release )
  # 把刚编好的工作区叠加到环境里，后面的工作区才能找到 quadrotor_msgs 等
  # shellcheck disable=SC1090
  source "$ROOT/$ws/devel/setup.bash"
  echo
done

echo "全部编译完成。运行前请 source 各工作区（或直接用 scripts/start_real.sh）："
for ws in "${ORDER[@]}"; do
  [[ -d "$ROOT/$ws/devel" ]] && echo "  source $ROOT/$ws/devel/setup.bash"
done
