#!/usr/bin/env bash
# 录包（关键话题），便于事后复现问题
#
# 用法:  bash scripts/record.sh [输出目录]      # 默认 ~/autofly_bags
set -euo pipefail

OUT="${1:-$HOME/autofly_bags}"
mkdir -p "$OUT"

echo "开始录制到 $OUT（Ctrl-C 结束）"
rosbag record -O "$OUT/autofly_$(date +%Y%m%d_%H%M%S)" --tcpnodelay \
  /livox/lidar \
  /livox/imu \
  /Odometry \
  /cloud_registered \
  /path \
  /planning/bspline \
  /planning/pos_cmd \
  /position_cmd \
  /camera/color/image_raw \
  /camera/aligned_depth_to_color/image_raw \
  /box_data \
  /move_base_simple/goal \
  /mavros/setpoint_position/local \
  "$@"
