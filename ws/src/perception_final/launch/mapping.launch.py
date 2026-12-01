"""mapping.launch.py — assignment 1.1: build the map of the L-shaped field.

Starts (on the PC; the robot runs turtlebot3_bringup + camera itself):
  scan_fix_node     /scan -> /scan_fixed              [localization]
  slam_toolbox      /scan_fixed + odom TF -> /map      [mapping]
  ekf_node          /odom + /imu -> /ekf/odom          [localization]  (use_pid)
  drive_controller  /cmd_vel_manual -> /cmd_vel        [control / PID] (use_pid)
  rviz2                                                 (rviz)

Drive with teleop:
  use_pid:=false (default): ros2 run turtlebot3_teleop teleop_keyboard
  use_pid:=true:            ros2 run turtlebot3_teleop teleop_keyboard --ros-args -r cmd_vel:=/cmd_vel_manual

Save the map when done:
  ros2 run nav2_map_server map_saver_cli -f ~/Perception_Final/maps/<name>
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.conditions import IfCondition
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    pkg = get_package_share_directory('perception_final')
    cfg = lambda f: os.path.join(pkg, 'config', f)  # noqa: E731
    use_pid = LaunchConfiguration('use_pid')
    rviz = LaunchConfiguration('rviz')

    return LaunchDescription([
        # false by default: a human driving the teleop corrects the heading anyway,
        # and over a slow WiFi the PID made the robot spin (first mapping run).
        DeclareLaunchArgument('use_pid', default_value='false',
                              description='EKF + drive_controller between teleop and robot'),
        DeclareLaunchArgument('rviz', default_value='true'),

        Node(package='perception_final', executable='scan_fix_node', name='scan_fix_node',
             parameters=[cfg('localization.yaml')], output='screen'),

        Node(package='slam_toolbox', executable='async_slam_toolbox_node', name='slam_toolbox',
             parameters=[cfg('slam_toolbox.yaml')], output='screen'),

        Node(package='perception_final', executable='ekf_node', name='ekf_node',
             parameters=[cfg('localization.yaml')], output='screen',
             condition=IfCondition(use_pid)),
        Node(package='perception_final', executable='drive_controller', name='drive_controller',
             parameters=[cfg('control.yaml')], output='screen',
             condition=IfCondition(use_pid)),

        Node(package='rviz2', executable='rviz2', name='rviz2',
             arguments=['-d', os.path.join(pkg, 'rviz', 'mapping.rviz')],
             condition=IfCondition(rviz)),
    ])
