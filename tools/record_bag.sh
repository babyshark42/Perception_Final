#!/bin/bash
# Record a rosbag while driving (mapping run or experiment), images included.
#   tools/record_bag.sh mapping            -> bags/<date>_<time>_mapping/
#   tools/record_bag.sh mapping --no-image -> without camera
# Why record: re-run slam_toolbox offline with other params, take pictures /
# videos for the report, re-check anything later without the robot.
# Only compressed images are recorded (raw 640x480 would flood WiFi + disk).
D="$(cd "$(dirname "$0")/.." && pwd)"
source "$D/env.sh"
NAME=${1:-run}; shift || true
TOPICS="/scan /scan_fixed /odom /ekf/odom /imu /tf /tf_static /cmd_vel /cmd_vel_manual /map /drive_controller/debug"
if [ "$1" != "--no-image" ]; then
  TOPICS="$TOPICS /image_raw/compressed /camera_info"
fi
OUT="$D/bags/$(date +%Y%m%d_%H%M%S)_$NAME"
mkdir -p "$D/bags"
echo "recording -> $OUT"
echo "topics: $TOPICS"
exec ros2 bag record -o "$OUT" $TOPICS
