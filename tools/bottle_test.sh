#!/usr/bin/env bash
# ════════════════════════════════════════════════════════════════════════════
# bottle_test.sh — does the robot avoid a bottle?  LiDAR only vs camera-LiDAR fusion
#
# Works on ANY map: the goal is DIST metres STRAIGHT AHEAD of where the robot stands
# (no coordinates to look up). Same Nav2 setup as run_fusion.sh (MPPI, mppi_narrow,
# 2.5 cm costmaps, relay, PID); the only difference between the modes is fusion on/off.
#
#   MAP=~/Perception_Final/maps/big_room.yaml ~/Perception_Final/tools/bottle_test.sh
#   N=3 DIST=2.0 BOTTLE_AT=1.0 MAP=... tools/bottle_test.sh       # shorter course, 3 runs
#   MODES=fusion SESSION=bottle_20261209_1500 tools/bottle_test.sh  # add/redo one mode later
#
#   N          runs per mode                         (default 5)
#   DIST       goal distance straight ahead [m]      (default 2.5)
#   BOTTLE_AT  bottle distance from the start [m]    (default 1.2)
#   BOTTLE_LAT bottle offset, + = left [m]           (default 0 = on the robot's line)
#   BOTTLE_R   bottle radius [m]                     (default 0.04)
#   MODES      "lidar fusion" (default) | lidar | fusion
#   RECORD_IMAGE  true (default): fusion mode also records /detections/image -> tools/bag_to_video.py
#
# Before: robot bringup running, robot clock synced (check_robot.py says OK).
# Per mode the script: checks the robot -> starts Nav2 (+ fusion) -> records a bag ->
# experiment_runner drives N runs (Enter = start, note after each run, drives back to start).
# At the end bottle_report.py prints the comparison (results/<SESSION>/bottle_report.txt).
# ════════════════════════════════════════════════════════════════════════════
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
source "$ROOT/env.sh"
ros2 daemon stop > /dev/null 2>&1   # a stale daemon makes `ros2 action list` hang/fail; it restarts by itself
N=${N:-5}
DIST=${DIST:-2.5}
BOTTLE_AT=${BOTTLE_AT:-1.2}
BOTTLE_LAT=${BOTTLE_LAT:-0.0}
BOTTLE_R=${BOTTLE_R:-0.04}
MODES=${MODES:-"lidar fusion"}
MAP=${MAP:-$ROOT/maps/l_field.yaml}
SESSION=${SESSION:-bottle_$(date +%Y%m%d_%H%M)}
RES_DIR="$ROOT/results/$SESSION"; BAG_DIR="$ROOT/bags/$SESSION"; LOG_DIR="$RES_DIR/logs"
CFG="$ROOT/ws/src/perception_final/config"
EXTRA="$CFG/nav2/mppi_narrow.yaml,$CFG/nav2/fine_costmap.yaml"
RVIZ=${RVIZ:-true}
REMAP="-r /tf:=/tf_pc -r /tf_static:=/tf_static_pc -r /odom:=/odom_pc"   # relay:=true
BAG_TOPICS="/scan_fixed /cmd_vel_nav /cmd_vel /plan /amcl_pose /fusion/scan /fusion/objects \
/detections /map /tf_pc /tf_static_pc /odom_pc"
POSE_FILE="$RES_DIR/start_goal.txt"
mkdir -p "$RES_DIR" "$BAG_DIR" "$LOG_DIR"
NAV_PID=""; BAG_PID=""
RECORD_IMAGE=${RECORD_IMAGE:-true}   # fusion mode: also record /detections/image (YOLO boxes)
# fusion steps: YOLO must really publish. 9 Dec: after an NVIDIA driver update (no reboot) CUDA
# was gone, yolo_tracker_node crashed on the first image and 5 "fusion" runs were LiDAR only.
wait_detections() {   # $1 = launch log
  echo "checking that YOLO publishes /detections ..."
  python3 "$ROOT/tools/wait_topic.py" /detections vision_msgs/msg/Detection2DArray 30 && { echo "YOLO OK"; return 0; }
  echo "!! no /detections in 30 s: YOLO is not running -> this would NOT be a fusion run."
  grep -m3 -E "Invalid CUDA|cuda.is_available|Traceback|Error" "$1" | sed 's/^/   /'
  echo "   check: nvidia-smi (\"Driver/library version mismatch\" = reboot the PC), camera on the robot"
  return 1
}

banner() { echo; echo "════════════════════════════════════════════════════════════"; echo "  $*"; echo "════════════════════════════════════════════════════════════"; }
stop_group() { local pid=$1; [ -z "$pid" ] && return; kill -INT -- -"$pid" 2>/dev/null
  for _ in $(seq 1 20); do kill -0 "$pid" 2>/dev/null || return; sleep 0.5; done
  kill -TERM -- -"$pid" 2>/dev/null; sleep 2; kill -KILL -- -"$pid" 2>/dev/null; }
cleanup() { stop_group "$BAG_PID"; BAG_PID=""; stop_group "$NAV_PID"; NAV_PID=""; }
trap 'echo; echo "stopping ..."; cleanup; exit 130' INT TERM

[ -f "$MAP" ] || { echo "map not found: $MAP"; exit 1; }
cat > "$RES_DIR/SESSION.md" <<EOT
# $SESSION (bottle avoidance test: LiDAR only vs fusion)
started: $(date '+%Y-%m-%d %H:%M'), git $(git -C "$ROOT" rev-parse --short HEAD)
map: $MAP
goal: $DIST m straight ahead of the start; bottle $BOTTLE_AT m ahead, lateral $BOTTLE_LAT m, radius $BOTTLE_R m
MPPI + mppi_narrow.yaml + fine_costmap.yaml, relay, PID; runs per mode: $N
EOT

for mode in $MODES; do
  banner "MODE: ${mode^^}   ($N runs, session $SESSION)"
  if [ "$mode" = fusion ]; then
    echo "Robot camera must be ON (v4l2_camera_node in a second robot terminal)."
  else
    echo "Robot camera can be OFF (less WiFi load) - same as the main experiment."
  fi
  read -r -p "Enter = start this mode, s = skip: " ans
  [ "$ans" = "s" ] && continue
  cam=""; [ "$mode" = fusion ] && cam="--camera"
  while ! python3 "$ROOT/tools/check_robot.py" $cam; do
    read -r -p "!! robot not OK (clock / data / camera) - fix it, Enter to check again: " _; done

  fus=false; [ "$mode" = fusion ] && fus=true
  setsid ros2 launch perception_final navigation.launch.py controller:=mppi rviz:=$RVIZ \
      fusion:=$fus relay:=true use_pid:=true extra_params:="$EXTRA" map:="$MAP" \
      > "$LOG_DIR/nav_${mode}.log" 2>&1 &
  NAV_PID=$!
  echo "waiting for Nav2 ..."
  for _ in $(seq 1 60); do ros2 action list 2>/dev/null | grep -q navigate_to_pose && break; sleep 1; done; sleep 3
  topics="$BAG_TOPICS"
  if [ "$mode" = fusion ]; then
    if ! wait_detections "$LOG_DIR/nav_${mode}.log"; then
      echo "mode $mode stopped (no fusion)"; cleanup; continue; fi
    [ "$RECORD_IMAGE" = true ] && topics="$topics /detections/image /camera/camera_info"
  fi

  if [ ! -f "$POSE_FILE" ]; then
    echo
    echo "1) Put the robot where every run starts (mark it with tape), facing the way it should drive."
    echo "   The goal will be $DIST m straight ahead: that space must be free (no wall)."
    echo "2) RViz: '2D Pose Estimate' at the robot's real position + heading."
    echo "   Wait until the red scan lies on the map walls."
    read -r -p "Enter when localized: " _
    until P=$(python3 "$ROOT/tools/get_pose.py" --relay); do
      read -r -p "!! no pose yet - set 2D Pose Estimate in RViz, then Enter: " _; done
    read -r SX SY SYAW <<< "$P"
    read -r GX GY <<< "$(python3 -c "import math;y=math.radians($SYAW);print(f'{$SX+$DIST*math.cos(y):.3f} {$SY+$DIST*math.sin(y):.3f}')")"
    echo "$SX $SY $SYAW $GX $GY" > "$POSE_FILE"
    echo "start = [$SX, $SY, $SYAW deg]   goal = [$GX, $GY]   (saved: $POSE_FILE)"
  else
    read -r SX SY SYAW GX GY < "$POSE_FILE"
    echo "same start/goal as the first mode: start [$SX, $SY, $SYAW deg] -> goal [$GX, $GY]"
    echo "Put the robot back on the start tape, same heading (the runner sends the initial pose)."
  fi
  echo
  echo "FIELD: bottle $BOTTLE_AT m straight ahead of the start tape$( [ "$BOTTLE_LAT" != 0.0 ] && echo ", $BOTTLE_LAT m to the left (+) / right (-)" )."
  read -r -p "Bottle in place? Enter: " _

  setsid ros2 bag record -o "$BAG_DIR/$mode" $topics > "$LOG_DIR/bag_${mode}.log" 2>&1 &
  BAG_PID=$!; sleep 2
  ros2 run perception_final experiment_runner --ros-args $REMAP \
      --params-file "$CFG/experiment.yaml" \
      -p start:="[$SX, $SY, $SYAW]" -p goal:="[$GX, $GY, $SYAW]" \
      -p seg_a:="[$SX, $SY]" -p seg_b:="[$GX, $GY]" -p seg_half_width:=1.0 \
      -p cue_along:=99.0 -p cue_sound:=false -p case:=bottle -p n_runs:="$N" \
      -p return_to_start:=true -p controller_label:="mppi_$mode" -p results_dir:="$RES_DIR"
  echo "mode $mode done"; cleanup
done

banner "RESULT"
python3 "$ROOT/tools/bottle_report.py" "$RES_DIR" --bottle-at "$BOTTLE_AT" --bottle-lat "$BOTTLE_LAT" \
    --bottle-r "$BOTTLE_R" | tee "$RES_DIR/bottle_report.txt"
echo "results: $RES_DIR   bags: $BAG_DIR"
