"""fusion.launch.py — [VISION + PERCEPTION] camera -> YOLO -> camera+LiDAR fusion -> /fusion/scan

  ros2 launch perception_final fusion.launch.py            # needs /image_raw/compressed + /scan_fixed
  (navigation.launch.py fusion:=true starts this for you)

Nodes
  image_rotate_node   robot JPEG /image_raw/compressed -> /camera/image_raw (+camera_info), rotated
  yolo_tracker_node   YOLOv8n + ByteTrack -> /detections (class name, box, track id)
  fusion_node         /detections + /scan_fixed -> /fusion/scan (LaserScan for Nav2),
                      /fusion/objects (JSON), /fusion/markers (RViz)
  fusion_view_node    /fusion/debug_image: camera + YOLO boxes + LiDAR dots + fused distance
                      (shown in RViz; view_window:=true also opens an OpenCV window)
  static TF           base_link -> camera_link -> camera_optical_frame (from config/fusion.yaml
                      cam_* values, only for RViz/debug; fusion_node uses the values directly)
Parameters: config/fusion.yaml
"""
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

PKG = 'perception_final'


def generate_launch_description():
    cfg = os.path.join(get_package_share_directory(PKG), 'config', 'fusion.yaml')
    p = yaml.safe_load(open(cfg))['fusion_node']['ros__parameters']
    mount = [str(p[k]) for k in ('cam_x', 'cam_y', 'cam_z', 'cam_roll', 'cam_pitch', 'cam_yaw')]
    view_params = {k: float(p[k]) for k in ('cam_x', 'cam_y', 'cam_z', 'cam_roll', 'cam_pitch',
                                            'cam_yaw', 'lidar_x', 'lidar_y', 'lidar_z', 'hfov_deg')}
    view_params['show_window'] = LaunchConfiguration('view_window')
    return LaunchDescription([
        DeclareLaunchArgument('view_window', default_value='false'),
        Node(package=PKG, executable='fusion_view_node', name='fusion_view_node',
             parameters=[view_params], output='screen'),
        Node(package=PKG, executable='image_rotate_node', name='image_rotate_node',
             parameters=[cfg], output='screen'),
        Node(package=PKG, executable='yolo_tracker_node', name='yolo_tracker_node',
             parameters=[cfg], output='screen'),
        Node(package=PKG, executable='fusion_node', name='fusion_node',
             parameters=[cfg], output='screen'),
        Node(package='tf2_ros', executable='static_transform_publisher', name='tf_camera_mount',
             arguments=['--x', mount[0], '--y', mount[1], '--z', mount[2], '--roll', mount[3],
                        '--pitch', mount[4], '--yaw', mount[5],
                        '--frame-id', 'base_footprint', '--child-frame-id', 'camera_link']),
        Node(package='tf2_ros', executable='static_transform_publisher', name='tf_camera_optical',
             arguments=['--yaw', '-1.5707963', '--roll', '-1.5707963',
                        '--frame-id', 'camera_link', '--child-frame-id', 'camera_optical_frame']),
    ])
