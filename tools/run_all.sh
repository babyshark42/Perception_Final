#!/bin/bash
# ════════════════════════════════════════════════════════════════════════════
# run_all.sh — the whole experiment in one script, every step recorded in a rosbag
#
#   step 1  DWB   static obstacle        N_STATIC runs   (assignment 1.3)
#   step 2  MPPI  static obstacle        N_STATIC runs   (assignment 1.5)
#   step 3  DWB   person crossing R->L   N_CROSS runs    (assignment 1.4)
#   step 4  DWB   person crossing L->R   N_CROSS runs
#   step 5  MPPI  person crossing R->L   N_CROSS runs    (assignment 1.5)
#   step 6  MPPI  person crossing L->R   N_CROSS runs
#
# Usage (PC, robot bringup already running, camera OFF):
#   ~/Perception_Final/tools/run_all.sh            # all steps, new session
#   ~/Perception_Final/tools/run_all.sh 3          # start at step 3 (same session if SESSION is set)
#   SESSION=final_20261202_0900 ~/Perception_Final/tools/run_all.sh 4   # continue a session
#   N_STATIC=10 N_CROSS=5 CUE=1.3 ~/Perception_Final/tools/run_all.sh
#
# For every step the script:
#   1. tells you what to put on the field (box / person) and waits for Enter
#   2. starts Nav2 with that controller (+ RViz) and waits until it is up
#   3. starts a rosbag  bags/<SESSION>/<step>_<controller>_<case>
#   4. runs experiment_runner (you press Enter for each run, as before)
#   5. stops the bag, then Nav2
# Results: results/<SESSION>/<controller>_<case>/ (summary.csv, run_XX.csv)
# Ctrl+C stops the script cleanly (bag closed, Nav2 stopped); restart at that step:
#   SESSION=<same session> tools/run_all.sh <step>   (runner continues the run numbering)
# ════════════════════════════════════════════════════════════════════════════
# (no "set -u": the ROS setup files use unset variables)
ROOT="$(cd "$(dirname "$0")/.." && pwd)"
source "$ROOT/env.sh"

N_STATIC=${N_STATIC:-10}
N_CROSS=${N_CROSS:-5}
CUE=${CUE:-1.3}          # GO when the robot is this far [m] along the straight segment (docs/PROBLEMS.md #12)
START_STEP=${1:-1}
SESSION=${SESSION:-final_$(date +%Y%m%d_%H%M)}
RES_DIR="$ROOT/results/$SESSION"
BAG_DIR="$ROOT/bags/$SESSION"
LOG_DIR="$RES_DIR/logs"
CFG="$ROOT/ws/src/perception_final/config"
MPPI_EXTRA="$CFG/nav2/mppi_narrow.yaml"
mkdir -p "$RES_DIR" "$BAG_DIR" "$LOG_DIR"
STEPS=${STEPS:-"1 2 3 4 5 6"}   # e.g. STEPS="4 6" = only the crossing L->R steps
# RELAY=true (default since 8 Dec): robot sends /odom,/tf once, robot_relay republishes on the PC
RELAY=${RELAY:-true}
RUNNER_REMAP=""

# topics in every bag: robot pose/scan/commands + Nav2 plans + MPPI samples (no images = no WiFi load)
# rosbag = only what describes the run (pose, commands, plans, cue). Robot topics
# (/scan, /odom, /imu) are NOT recorded again: every extra subscriber pulls another copy
# over the WiFi (2 Dec: /odom 1.2 s late, robot oscillated). /scan_fixed and /tf are
# already on the PC.
#   /tf /tf_static            robot pose (map->odom from AMCL, odom->base from the robot)
#   /scan_fixed               LiDAR (PC copy) - obstacle / person positions
#   /cmd_vel_nav /cmd_vel     command from DWB/MPPI and what was sent to the robot
#   /plan /local_plan         global path / controller's local path
#   /amcl_pose /experiment/cue /drive_controller/debug  localization, GO time, PID state
BAG_TOPICS="/scan_fixed /cmd_vel_nav /cmd_vel /plan /local_plan \
/amcl_pose /experiment/cue /drive_controller/debug /map"
if [ "$RELAY" = true ]; then
  BAG_TOPICS="$BAG_TOPICS /tf_pc /tf_static_pc /odom_pc"
  RUNNER_REMAP="-r /tf:=/tf_pc -r /tf_static:=/tf_static_pc -r /odom:=/odom_pc"
else
  BAG_TOPICS="$BAG_TOPICS /tf /tf_static"
fi
USE_PID=${USE_PID:-true}    # same as the 1 Dec runs that worked (USE_PID=false to turn the PID off)
RVIZ=${RVIZ:-true}          # RVIZ=false: one fewer /tf + /map subscriber over WiFi, ~50 % less PC CPU

NAV_PID=""; BAG_PID=""

banner() { echo; echo "════════════════════════════════════════════════════════════"; echo "  $*"; echo "════════════════════════════════════════════════════════════"; }

stop_group() {   # $1 = pid of a setsid'd process group
  local pid=$1
  [ -z "$pid" ] && return
  kill -INT -- -"$pid" 2>/dev/null
  for _ in $(seq 1 20); do kill -0 "$pid" 2>/dev/null || return; sleep 0.5; done
  kill -TERM -- -"$pid" 2>/dev/null; sleep 2; kill -KILL -- -"$pid" 2>/dev/null
}

cleanup() { stop_group "$BAG_PID"; BAG_PID=""; stop_group "$NAV_PID"; NAV_PID=""; }
trap 'echo; echo "stopping ..."; cleanup; exit 130' INT TERM

wait_robot() {
  echo "checking robot data (/odom, /scan: rate + delay) ..."
  while ! python3 "$ROOT/tools/check_robot.py"; do
    read -r -p "!! robot data missing or late (bringup? LiDAR? battery? hotspot?) - Enter to check again: " _
  done
}

run_step() {   # $1 step  $2 controller  $3 case  $4 n_runs  $5 field instructions
  local step=$1 ctrl=$2 case=$3 n=$4 field=$5
  [ "$step" -lt "$START_STEP" ] && return
  [[ " $STEPS " == *" $step "* ]] || return
  banner "STEP $step / 6 :  ${ctrl^^}  $case  ($n runs)"
  echo -e "$field"
  read -r -p "Field ready? Enter = start this step, s = skip: " ans
  [ "$ans" = "s" ] && return
  wait_robot

  local extra=""
  [ "$ctrl" = "mppi" ] && extra="extra_params:=$MPPI_EXTRA"
  echo "starting Nav2 ($ctrl) -> log $LOG_DIR/nav_${step}_${ctrl}_${case}.log"
  setsid ros2 launch perception_final navigation.launch.py controller:="$ctrl" use_pid:="$USE_PID" rviz:="$RVIZ" relay:="$RELAY" $extra \
      > "$LOG_DIR/nav_${step}_${ctrl}_${case}.log" 2>&1 &
  NAV_PID=$!
  echo "waiting for Nav2 (navigate_to_pose) ..."
  for _ in $(seq 1 60); do
    ros2 action list 2>/dev/null | grep -q navigate_to_pose && break
    sleep 1
  done
  sleep 3

  local bag="$BAG_DIR/${step}_${ctrl}_${case}"
  echo "recording bag -> $bag"
  setsid ros2 bag record -o "$bag" $BAG_TOPICS > "$LOG_DIR/bag_${step}_${ctrl}_${case}.log" 2>&1 &
  BAG_PID=$!
  sleep 2

  local cue_arg=""
  [[ "$case" == cross_* ]] && cue_arg="-p cue_along:=$CUE"
  ros2 run perception_final experiment_runner --ros-args $RUNNER_REMAP \
      --params-file "$CFG/experiment.yaml" \
      -p case:="$case" -p n_runs:="$n" -p return_to_start:=false \
      -p controller_label:="$ctrl" -p results_dir:="$RES_DIR" $cue_arg

  echo "step $step done - closing bag and Nav2"
  cleanup
}

banner "SESSION $SESSION   (static x$N_STATIC, crossing x$N_CROSS per side, GO at $CUE m)"
echo "results -> $RES_DIR"
echo "bags    -> $BAG_DIR"
cat > "$RES_DIR/SESSION.md" <<EOF
# $SESSION
started: $(date '+%Y-%m-%d %H:%M')
git: $(git -C "$ROOT" rev-parse --short HEAD)
static runs: $N_STATIC, crossing runs per side: $N_CROSS, GO at cue_along = $CUE m
MPPI extra params: config/nav2/mppi_narrow.yaml
use_pid: $USE_PID
rviz: $RVIZ
relay: $RELAY, steps: $STEPS
EOF

BOX="Put the BOX on its tape mark.  No people in the field.\nRobot on the start tape."
RL="REMOVE the box.  Person waits OUTSIDE the walk zone on the robot's RIGHT\n(inner side of the L).  At GO: walk straight across at a steady pace, do not stop, do not dodge."
LR="REMOVE the box.  Person waits OUTSIDE the walk zone on the robot's LEFT\n(outer side of the L).  At GO: walk straight across at a steady pace, do not stop, do not dodge."

run_step 1 dwb  static   "$N_STATIC" "$BOX"
run_step 2 mppi static   "$N_STATIC" "$BOX"
run_step 3 dwb  cross_rl "$N_CROSS"  "$RL"
run_step 4 dwb  cross_lr "$N_CROSS"  "$LR"
run_step 5 mppi cross_rl "$N_CROSS"  "$RL"
run_step 6 mppi cross_lr "$N_CROSS"  "$LR"

banner "ALL DONE   results: $RES_DIR   bags: $BAG_DIR"
