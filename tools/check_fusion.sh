#!/bin/bash
# ════════════════════════════════════════════════════════════════════════════
# check_fusion.sh — check camera + LiDAR before the fusion experiment (robot does NOT move)
#
#   ROBOT_IP=10.230.155.207 ~/Perception_Final/tools/check_fusion.sh
#
# Robot side first:  robot.launch.py  AND  the camera:
#   ros2 run v4l2_camera v4l2_camera_node --ros-args -p video_device:="/dev/video0" \
#     -p image_size:="[320,240]" -p time_per_frame:="[1,10]" -p image_raw.jpeg_quality:=60
#
# 1. data check: /odom, /scan, /image_raw/compressed arrive, fast and fresh
# 2. opens a window: camera image + green floor lines (0.5/1.0/1.5/2.0 m) + LiDAR points
#    + YOLO boxes with the fused distance. Then check by hand:
#    a) tape on the floor 1.0 m straight ahead of the robot centre -> the 1.0 m line must lie on it
#       line BELOW the tape -> increase cam_pitch / line ABOVE -> decrease (config/fusion.yaml)
#    b) LiDAR dots must sit ON objects (a box, chair legs), not beside them -> else cam_yaw / cam_y
#    c) bottle at 1.0 m: label should say "bottle 1.0xm camera"; a person: "... lidar"
#    d) every 2 s the terminal prints /fusion/objects (label, distance, source)
# Edit config/fusion.yaml and run again (no rebuild needed). q in the window / Ctrl+C = quit.
# ════════════════════════════════════════════════════════════════════════════
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
source "$ROOT/env.sh"
echo "== 1. robot data (odom, scan, camera)"
python3 "$ROOT/tools/check_robot.py" --camera || {
  echo "!! fix the robot side first (bringup, camera node, WiFi), then run again"; exit 1; }
echo
echo "== 2. fusion check window (robot does not move)"
setsid ros2 launch perception_final check_fusion.launch.py > /tmp/check_fusion_$$.log 2>&1 &
LP=$!
trap 'kill -INT -- -$LP 2>/dev/null; sleep 3; kill -9 -- -$LP 2>/dev/null; echo; echo "log: /tmp/check_fusion_$$.log"; exit 0' INT TERM
sleep 8
grep -aE "ERROR|Traceback|died" /tmp/check_fusion_$$.log | head -5
echo "printing /fusion/objects every 2 s  (Ctrl+C to stop)"
while kill -0 $LP 2>/dev/null; do
  timeout 2 ros2 topic echo /fusion/objects --once --field data 2>/dev/null | head -1
  sleep 1
done
