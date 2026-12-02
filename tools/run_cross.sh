#!/bin/bash
# ════════════════════════════════════════════════════════════════════════════
# run_cross.sh — person-crossing test only (assignment 1.4 + 1.5), 40 runs with rosbag
#
#   DWB  right->left 10, DWB  left->right 10, MPPI right->left 10, MPPI left->right 10
#
#   ~/Perception_Final/tools/run_cross.sh                       # new session
#   N_CROSS=5 ~/Perception_Final/tools/run_cross.sh             # fewer runs
#   SESSION=cross_20261202_1500 ~/Perception_Final/tools/run_cross.sh 5   # continue at step 5
#
# This is run_all.sh starting at step 3 (steps 1-2 = static obstacle are skipped).
# Field: NO static obstacles. Left/right = seen from the robot driving leg 2 toward the goal.
# GO cue at 1.3 m along the straight segment: the robot reaches the walk-zone centre about
# 2 s after GO, so the person is in front of the robot (1 Dec runs used 1.0 m and the person
# had already crossed before the robot arrived).
# Results: results/<SESSION>/<controller>_cross_rl|cross_lr/, bags: bags/<SESSION>/
# ════════════════════════════════════════════════════════════════════════════
export N_CROSS=${N_CROSS:-10}
export CUE=${CUE:-1.3}
export SESSION=${SESSION:-cross_$(date +%Y%m%d_%H%M)}
STEP=${1:-3}
[ "$STEP" -lt 3 ] && STEP=3
exec "$(dirname "$0")/run_all.sh" "$STEP"
