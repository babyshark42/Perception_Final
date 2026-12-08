"""perception_final — one ROS 2 package, one sub-folder per topic of the course.

  localization/  scan_fix_node, ekf_node            (Week 8, Week 9)
  control/       drive_controller_node              (Week 9 PID)
  vision/        image_rotate_node, yolo_tracker_node (Week 10)
  perception/    fusion_node + fusion_geometry      (camera + LiDAR -> Nav2)
  experiment/    experiment_runner_node, where_am_i (Week 8 style)

Every node reads its parameters from config/<module>.yaml.
Add a node: write it, then add a line to ENTRY_POINTS below.
"""
from glob import glob

from setuptools import find_packages, setup

PKG = 'perception_final'

ENTRY_POINTS = [
    # name used by `ros2 run perception_final <name>` = module:function
    f'scan_fix_node = {PKG}.localization.scan_fix_node:main',
    f'ekf_node = {PKG}.localization.ekf_node:main',
    f'robot_relay = {PKG}.localization.robot_relay_node:main',
    f'drive_controller = {PKG}.control.drive_controller_node:main',
    f'image_rotate_node = {PKG}.vision.image_rotate_node:main',
    f'yolo_tracker_node = {PKG}.vision.yolo_tracker_node:main',
    f'fusion_node = {PKG}.perception.fusion_node:main',
    f'fusion_view_node = {PKG}.perception.fusion_view_node:main',
    f'experiment_runner = {PKG}.experiment.experiment_runner_node:main',
    f'where_am_i = {PKG}.experiment.where_am_i:main',
]

setup(
    name=PKG,
    version='0.1.0',
    packages=find_packages(exclude=['test']),
    data_files=[
        ('share/ament_index/resource_index/packages', [f'resource/{PKG}']),
        (f'share/{PKG}', ['package.xml']),
        (f'share/{PKG}/launch', glob('launch/*.py')),
        (f'share/{PKG}/config', glob('config/*.yaml')),
        (f'share/{PKG}/config/nav2', glob('config/nav2/*.yaml')),
        (f'share/{PKG}/rviz', glob('rviz/*.rviz')),
    ],
    install_requires=['setuptools'],
    zip_safe=True,
    maintainer='babyshark42',
    description='FRA503 AMR final project',
    license='MIT',
    entry_points={'console_scripts': ENTRY_POINTS},
)
