"""demo.launch.py — one command to show the system, same settings as the experiment (tools/run_fusion.sh).
  ros2 launch perception_final demo.launch.py                 # Camera-LiDAR fusion navigation
  ros2 launch perception_final demo.launch.py fusion:=false   # LiDAR-only navigation (for comparison)
  ros2 launch perception_final demo.launch.py map:=~/Perception_Final/maps/<name>.yaml   # another field
Then in RViz: "2D Pose Estimate" (if the robot is not localized) and "2D Goal Pose" to send a goal.
Needs the robot running turtlebot3_bringup (+ v4l2_camera for fusion) and `source env.sh` (ROBOT_IP).

Starts navigation.launch.py with
  controller:=mppi  extra_params:=mppi_narrow.yaml,fine_costmap.yaml  (narrow corridor tuning, 2.5 cm costmap)
  relay:=true       robot /odom,/tf received once -> /odom_pc,/tf_pc   (Pi + WiFi load)
  use_pid:=true     Nav2 -> /cmd_vel_auto -> drive_controller (PID) -> /cmd_vel
  fusion:=<arg>     true = fusion.launch.py (image_rotate, YOLO, fusion_node, fusion_view, camera TF)
                    + fusion_layer in the costmaps
  rviz:=<arg>
  map:=<arg>        default maps/l_field.yaml (the field of the experiments)
"""
import os
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration


def generate_launch_description():
    nav = os.path.join(get_package_share_directory('perception_final'), 'launch', 'navigation.launch.py')
    return LaunchDescription([
        DeclareLaunchArgument('fusion', default_value='true', description='true = camera+LiDAR fusion, false = LiDAR only'),
        DeclareLaunchArgument('rviz', default_value='true'),
        DeclareLaunchArgument('map', default_value=os.path.expanduser('~/Perception_Final/maps/l_field.yaml'),
                              description='map yaml (make a new one with mapping.launch.py + map_saver_cli)'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(nav), launch_arguments={
            'controller': 'mppi',
            'extra_params': 'mppi_narrow.yaml,fine_costmap.yaml',
            'relay': 'true',
            'use_pid': 'true',
            'fusion': LaunchConfiguration('fusion'),
            'rviz': LaunchConfiguration('rviz'),
            'map': LaunchConfiguration('map'),
        }.items()),
    ])
