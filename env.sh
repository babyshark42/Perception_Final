# source ~/Perception_Final/env.sh   — run in EVERY PC terminal
# ROS Humble + Week 10 venv (torch/ultralytics, numpy<2) + this workspace
source /opt/ros/humble/setup.bash
[ -f "$HOME/Perception_Week10/.venv/bin/activate" ] && source "$HOME/Perception_Week10/.venv/bin/activate"
D="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
[ -f "$D/ws/install/setup.bash" ] && source "$D/ws/install/setup.bash"
export ROS_DOMAIN_ID=30 TURTLEBOT3_MODEL=burger
export PYTHONNOUSERSITE=1   # ignore numpy 2 in ~/.local (breaks cv_bridge / matplotlib)

# Optional: discover the robot by UNICAST when the WiFi/hotspot drops multicast (2 Dec).
#   ROBOT_IP=10.230.155.207 source ~/Perception_Final/env.sh
if [ -n "$ROBOT_IP" ]; then
  mkdir -p "$D/config_dds/active"
  sed "s/ROBOT_IP_PLACEHOLDER/$ROBOT_IP/" "$D/config_dds/fastdds_unicast.xml" > "$D/config_dds/active/fastdds.xml"
  export FASTRTPS_DEFAULT_PROFILES_FILE="$D/config_dds/active/fastdds.xml"
  export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
else
  unset FASTRTPS_DEFAULT_PROFILES_FILE
fi
