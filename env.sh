# source ~/Perception_Final/env.sh   — run in EVERY PC terminal
# ROS Humble + Week 10 venv (torch/ultralytics, numpy<2) + this workspace
source /opt/ros/humble/setup.bash
[ -f "$HOME/Perception_Week10/.venv/bin/activate" ] && source "$HOME/Perception_Week10/.venv/bin/activate"
D="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
[ -f "$D/ws/install/setup.bash" ] && source "$D/ws/install/setup.bash"
export ROS_DOMAIN_ID=30 TURTLEBOT3_MODEL=burger
export PYTHONNOUSERSITE=1   # ignore numpy 2 in ~/.local (breaks cv_bridge / matplotlib)
