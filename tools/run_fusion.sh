#!/bin/bash
# ════════════════════════════════════════════════════════════════════════════
# run_fusion.sh — camera-LiDAR fusion assignment: LiDAR-only vs fusion, MPPI, rosbag per step
#
#   step 1  LiDAR only  clear bottle on the robot's line   N runs
#   step 2  FUSION      clear bottle (same place)           N runs
#   step 3  LiDAR only  person crossing right->left         N runs
#   step 4  FUSION      person crossing right->left         N runs
#   step 5  LiDAR only  person crossing left->right         N runs
#   step 6  FUSION      person crossing left->right         N runs
#   STEPS="2 5 6" ...   run only these steps (default "1 2 3 4")
#
#   ROBOT_IP=10.230.155.207 ~/Perception_Final/tools/run_fusion.sh        # N=5
# Run tools/check_fusion.sh first (camera mount + data check).
#   N=10 ~/Perception_Final/tools/run_fusion.sh
#   SESSION=fusion_20261208_2000 ~/Perception_Final/tools/run_fusion.sh 3  # continue at step 3
#
# Robot: robot.launch.py in every step; the camera (v4l2_camera) ONLY in fusion steps (2, 4, 6).
# (Planned: camera in every step for equal load; 8 Dec the 30 fps stream overloaded the Pi + WiFi,
#  so LiDAR-only steps ran with the camera OFF - check_robot.py --camera is only used for fusion.)
# Controller: MPPI (+ mppi_narrow.yaml), costmaps 2.5 cm (fine_costmap.yaml) in both modes.
# Results: results/<SESSION>/mppi_lidar_* and mppi_fusion_*, bags: bags/<SESSION>/
# Fusion steps stop if YOLO publishes no /detections within 30 s, and record /detections/image
# (RECORD_IMAGE=false to skip; make a video: tools/bag_to_video.py bags/<SESSION>/<step>).
# ════════════════════════════════════════════════════════════════════════════
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
source "$ROOT/env.sh"
ros2 daemon stop > /dev/null 2>&1   # a stale daemon makes `ros2 action list` hang/fail; it restarts by itself
N=${N:-5}
CUE=${CUE:-1.3}
START_STEP=${1:-1}
STEPS=${STEPS:-"1 2 3 4"}   # e.g. STEPS="2 5 6" = fusion bottle again + crossing L->R both modes
SESSION=${SESSION:-fusion_$(date +%Y%m%d_%H%M)}
RES_DIR="$ROOT/results/$SESSION"; BAG_DIR="$ROOT/bags/$SESSION"; LOG_DIR="$RES_DIR/logs"
CFG="$ROOT/ws/src/perception_final/config"
EXTRA="$CFG/nav2/mppi_narrow.yaml,$CFG/nav2/fine_costmap.yaml"
MAP=${MAP:-$ROOT/maps/l_field.yaml}   # another field: MAP=~/Perception_Final/maps/<name>.yaml
mkdir -p "$RES_DIR" "$BAG_DIR" "$LOG_DIR"
# RELAY=true (default): the throttled Pi sends /odom and /tf ONCE to robot_relay on the PC,
# every PC node reads /odom_pc /tf_pc /tf_static_pc. 8 Dec: without it /odom fell to 8.6 Hz,
# 2.3 s late as soon as Nav2 started -> AMCL never published map, Nav2 never became ready.
RELAY=${RELAY:-true}
RVIZ=${RVIZ:-true}           # with relay RViz reads /tf_pc on the PC: no extra load on the robot
RUNNER_REMAP=""
BAG_TOPICS="/scan_fixed /cmd_vel_nav /cmd_vel /plan /local_plan /amcl_pose \
/experiment/cue /fusion/scan /fusion/objects /detections /map"
if [ "$RELAY" = true ]; then
  BAG_TOPICS="$BAG_TOPICS /tf_pc /tf_static_pc /odom_pc"
  RUNNER_REMAP="-r /tf:=/tf_pc -r /tf_static:=/tf_static_pc -r /odom:=/odom_pc"
else
  BAG_TOPICS="$BAG_TOPICS /tf /tf_static"
fi
NAV_PID=""; BAG_PID=""
RECORD_IMAGE=${RECORD_IMAGE:-true}   # fusion steps: also record /detections/image (YOLO boxes, PC-local, no extra WiFi)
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

run_step() {   # step mode(lidar|fusion) case n field-text
  local step=$1 mode=$2 case=$3 n=$4 field=$5
  [ "$step" -lt "$START_STEP" ] && return
  [[ " $STEPS " == *" $step "* ]] || return
  banner "STEP $step / 6 :  MPPI  ${mode^^}  $case  ($n runs)"
  echo -e "$field"
  read -r -p "Field ready? Enter = start this step, s = skip: " ans
  [ "$ans" = "s" ] && return
  local cam=""; [ "$mode" = fusion ] && cam="--camera"   # LiDAR-only steps: camera OFF (8 Dec: Pi + WiFi overload)
  while ! python3 "$ROOT/tools/check_robot.py" $cam; do
    read -r -p "!! robot data missing or late - Enter to check again: " _; done
  local fus=false; [ "$mode" = fusion ] && fus=true
  setsid ros2 launch perception_final navigation.launch.py controller:=mppi rviz:=$RVIZ \
      fusion:=$fus relay:=$RELAY extra_params:="$EXTRA" map:="$MAP" > "$LOG_DIR/nav_${step}_${mode}_${case}.log" 2>&1 &
  NAV_PID=$!
  echo "waiting for Nav2 ..."; for _ in $(seq 1 60); do ros2 action list 2>/dev/null | grep -q navigate_to_pose && break; sleep 1; done; sleep 3
  local topics="$BAG_TOPICS"
  if [ "$mode" = fusion ]; then
    if ! wait_detections "$LOG_DIR/nav_${step}_${mode}_${case}.log"; then
      echo "step $step stopped (no fusion)"; cleanup; return; fi
    [ "$RECORD_IMAGE" = true ] && topics="$topics /detections/image /camera/camera_info"
  fi
  setsid ros2 bag record -o "$BAG_DIR/${step}_${mode}_${case}" $topics > "$LOG_DIR/bag_${step}.log" 2>&1 &
  BAG_PID=$!; sleep 2
  local cue_arg=""; [[ "$case" == cross_* ]] && cue_arg="-p cue_along:=$CUE"
  ros2 run perception_final experiment_runner --ros-args $RUNNER_REMAP \
      --params-file "$CFG/experiment.yaml" -p case:="$case" -p n_runs:="$n" -p return_to_start:=false \
      -p controller_label:="mppi_$mode" -p results_dir:="$RES_DIR" $cue_arg
  echo "step $step done"; cleanup
}

banner "SESSION $SESSION   (fusion assignment, $N runs per step)"
cat > "$RES_DIR/SESSION.md" <<EOT
# $SESSION (camera-LiDAR fusion assignment)
started: $(date '+%Y-%m-%d %H:%M'), git $(git -C "$ROOT" rev-parse --short HEAD)
MPPI + mppi_narrow.yaml + fine_costmap.yaml (2.5 cm); fusion steps add fusion.launch.py + fusion_layer.yaml
runs per step: $N, GO cue at $CUE m (crossing), relay: $RELAY
EOT
BOTTLE="Put the CLEAR bottle in LEG 1, 1.20 m ahead of the start tape, ~30 cm from the RIGHT wall
(on the robot's line). No other obstacles. Camera: OFF in LiDAR steps (odd), ON in fusion steps (even)."
CROSS="No static obstacles. Person waits OUTSIDE the corridor on the robot's RIGHT in LEG 2
(~1.3-2 m after the corner). At GO (beep, robot 1.3 m into leg 2): walk straight across at a steady pace.
Camera: OFF in LiDAR steps (odd), ON in fusion steps (even)."
run_step 1 lidar  static_bottle "$N" "$BOTTLE"
run_step 2 fusion static_bottle "$N" "$BOTTLE"
run_step 3 lidar  cross_rl      "$N" "$CROSS"
run_step 4 fusion cross_rl      "$N" "$CROSS"
CROSS_LR="No static obstacles. Person waits OUTSIDE the corridor on the robot's LEFT in LEG 2
(~1.3-2 m after the corner). At GO: walk straight across (left -> right) at a steady pace.
Camera: OFF in LiDAR steps (odd), ON in fusion steps (even)."
run_step 5 lidar  cross_lr      "$N" "$CROSS_LR"
run_step 6 fusion cross_lr      "$N" "$CROSS_LR"
banner "ALL DONE   results: $RES_DIR   bags: $BAG_DIR"
