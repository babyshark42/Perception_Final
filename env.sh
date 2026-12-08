# source ~/Perception_Final/env.sh   — run in EVERY PC terminal
# ROS Humble + Week 10 venv (torch/ultralytics, numpy<2) + this workspace
source /opt/ros/humble/setup.bash
[ -f "$HOME/Perception_Week10/.venv/bin/activate" ] && source "$HOME/Perception_Week10/.venv/bin/activate"
D="$(cd "$(dirname "${BASH_SOURCE[0]}")" && pwd)"
[ -f "$D/ws/install/setup.bash" ] && source "$D/ws/install/setup.bash"
export ROS_DOMAIN_ID=30 TURTLEBOT3_MODEL=burger
export PYTHONNOUSERSITE=1   # ignore numpy 2 in ~/.local (breaks cv_bridge / matplotlib)

# Discover the robot by UNICAST (its IP). Both networks we used drop multicast in one
# direction: hotspot (2 Dec) and the lab router (8 Dec: robot->PC fine, PC->robot lost ->
# /cmd_vel never reached the robot, Nav2 drove but the robot stood still).
#   default = robot IP on the current router (8 Dec: 192.168.0.100; was 10.168.12.207); other network:  ROBOT_IP=10.230.155.207 source env.sh
#   ROBOT_IP=none source env.sh   -> plain multicast discovery
ROBOT_IP=${ROBOT_IP:-192.168.0.100}
if [ -n "$ROBOT_IP" ] && [ "$ROBOT_IP" != none ]; then
  mkdir -p "$D/config_dds/active"
  sed "s/ROBOT_IP_PLACEHOLDER/$ROBOT_IP/" "$D/config_dds/fastdds_unicast.xml" > "$D/config_dds/active/fastdds.xml"
  export FASTRTPS_DEFAULT_PROFILES_FILE="$D/config_dds/active/fastdds.xml"
  export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
else
  unset FASTRTPS_DEFAULT_PROFILES_FILE
fi
