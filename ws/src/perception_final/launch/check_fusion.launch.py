"""check_fusion.launch.py — fusion stack + overlay viewer, NO Nav2 (robot does not move).

  ros2 launch perception_final check_fusion.launch.py      (tools/check_fusion.sh runs it)

Starts fusion.launch.py (image_rotate, YOLO, fusion_node, camera TF), scan_fix_node and
fusion_view_node with the SAME mount values as fusion_node (read from config/fusion.yaml).
"""
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch_ros.actions import Node

PKG = 'perception_final'
MOUNT = ('cam_x', 'cam_y', 'cam_z', 'cam_roll', 'cam_pitch', 'cam_yaw',
         'lidar_x', 'lidar_y', 'lidar_z', 'hfov_deg')


def generate_launch_description():
    share = get_package_share_directory(PKG)
    p = yaml.safe_load(open(os.path.join(share, 'config', 'fusion.yaml')))['fusion_node']['ros__parameters']
    view_params = {k: float(p[k]) for k in MOUNT}
    view_params['show_window'] = True
    return LaunchDescription([
        Node(package=PKG, executable='scan_fix_node', name='scan_fix_node',
             parameters=[os.path.join(share, 'config', 'localization.yaml')], output='screen'),
        IncludeLaunchDescription(PythonLaunchDescriptionSource(
            os.path.join(share, 'launch', 'fusion.launch.py'))),
        Node(package=PKG, executable='fusion_view_node', name='fusion_view_node',
             parameters=[view_params], output='screen'),
    ])
