"""navigation.launch.py — localization + Nav2 with a selectable local controller.

  ros2 launch perception_final navigation.launch.py controller:=dwb  map:=<maps/x.yaml>
  ros2 launch perception_final navigation.launch.py controller:=mppi map:=<maps/x.yaml>

Arguments
  controller        dwb | mppi   which FollowPath plugin (config/nav2/controller_<x>.yaml)
  map               path to the map yaml (default: ~/Perception_Final/maps/l_field.yaml)
  global_obstacles  true | false  false = global planner ignores obstacles -> pure reactive
                                  avoidance by the local controller (config/nav2/global_reactive.yaml)
  extra_params      path to a yaml loaded LAST (try a value without editing the main files)
  use_pid           true | false  true = Nav2 -> /cmd_vel_auto -> drive_controller (PID) -> /cmd_vel
                                  false = Nav2 -> /cmd_vel directly
  rviz              true | false

Command flow (use_pid:=true):
  controller_server ─cmd_vel_nav─► velocity_smoother ─/cmd_vel_auto─► drive_controller ─/cmd_vel─► robot
  behavior_server (spin/backup) ───────────────────────/cmd_vel_auto─┘
  teleop ─/cmd_vel_manual─► drive_controller   (manual always wins)

Nodes started
  [localization] scan_fix_node, ekf_node*, map_server, amcl
  [control]      drive_controller*
  [navigation]   controller_server, smoother_server, planner_server, behavior_server,
                 bt_navigator, waypoint_follower, velocity_smoother
  lifecycle managers for both groups, rviz2         (* only with use_pid:=true)
"""
import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, LogInfo, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node

PKG = 'perception_final'
DEFAULT_MAP = os.path.expanduser('~/Perception_Final/maps/l_field.yaml')

NAV_NODES = ['controller_server', 'smoother_server', 'planner_server', 'behavior_server',
             'bt_navigator', 'waypoint_follower', 'velocity_smoother']
LOC_NODES = ['map_server', 'amcl']


def _truthy(s: str) -> bool:
    return s.lower() in ('1', 'true', 'yes', 'on')


def _setup(context):
    share = get_package_share_directory(PKG)
    cfg = lambda *p: os.path.join(share, 'config', *p)  # noqa: E731

    controller = LaunchConfiguration('controller').perform(context).lower()
    if controller not in ('dwb', 'mppi'):
        raise RuntimeError(f'controller must be dwb or mppi, got "{controller}"')
    map_yaml = os.path.expanduser(LaunchConfiguration('map').perform(context))
    if not os.path.isfile(map_yaml):
        raise RuntimeError(f'map not found: {map_yaml}  (build it with mapping.launch.py)')
    global_obstacles = _truthy(LaunchConfiguration('global_obstacles').perform(context))
    use_pid = _truthy(LaunchConfiguration('use_pid').perform(context))
    rviz = _truthy(LaunchConfiguration('rviz').perform(context))

    # Parameter files, later ones override earlier ones.
    nav_params = [cfg('nav2', 'nav2_common.yaml'), cfg('nav2', f'controller_{controller}.yaml')]
    if not global_obstacles:
        nav_params.append(cfg('nav2', 'global_reactive.yaml'))
    extra = LaunchConfiguration('extra_params').perform(context)
    if extra:   # quick experiments without touching the main files
        nav_params.append(os.path.expanduser(extra))
    # Where the final Nav2 velocity goes
    nav_out = '/cmd_vel_auto' if use_pid else '/cmd_vel'

    tf_remap = [('/tf', 'tf'), ('/tf_static', 'tf_static')]
    actions = [LogInfo(msg=f'[navigation] controller={controller.upper()} map={map_yaml} '
                           f'global_obstacles={global_obstacles} use_pid={use_pid} '
                           f'-> Nav2 output {nav_out}')]

    # ── localization ────────────────────────────────────────────────────────
    actions += [
        Node(package=PKG, executable='scan_fix_node', name='scan_fix_node',
             parameters=[cfg('localization.yaml')], output='screen'),
        Node(package='nav2_map_server', executable='map_server', name='map_server',
             parameters=nav_params + [{'yaml_filename': map_yaml}],
             remappings=tf_remap, output='screen'),
        Node(package='nav2_amcl', executable='amcl', name='amcl',
             parameters=nav_params, remappings=tf_remap, output='screen'),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_localization', output='screen',
             parameters=[{'autostart': True, 'node_names': LOC_NODES}]),
    ]
    if use_pid:
        actions += [
            Node(package=PKG, executable='ekf_node', name='ekf_node',
                 parameters=[cfg('localization.yaml')], output='screen'),
            Node(package=PKG, executable='drive_controller', name='drive_controller',
                 parameters=[cfg('control.yaml')], output='screen'),
        ]

    # ── navigation ──────────────────────────────────────────────────────────
    actions += [
        Node(package='nav2_controller', executable='controller_server', output='screen',
             parameters=nav_params, remappings=tf_remap + [('cmd_vel', 'cmd_vel_nav')]),
        Node(package='nav2_smoother', executable='smoother_server', name='smoother_server',
             output='screen', parameters=nav_params, remappings=tf_remap),
        Node(package='nav2_planner', executable='planner_server', name='planner_server',
             output='screen', parameters=nav_params, remappings=tf_remap),
        Node(package='nav2_behaviors', executable='behavior_server', name='behavior_server',
             output='screen', parameters=nav_params,
             remappings=tf_remap + [('cmd_vel', nav_out)]),
        Node(package='nav2_bt_navigator', executable='bt_navigator', name='bt_navigator',
             output='screen', parameters=nav_params, remappings=tf_remap),
        Node(package='nav2_waypoint_follower', executable='waypoint_follower',
             name='waypoint_follower', output='screen', parameters=nav_params,
             remappings=tf_remap),
        Node(package='nav2_velocity_smoother', executable='velocity_smoother',
             name='velocity_smoother', output='screen', parameters=nav_params,
             remappings=tf_remap + [('cmd_vel', 'cmd_vel_nav'), ('cmd_vel_smoothed', nav_out)]),
        Node(package='nav2_lifecycle_manager', executable='lifecycle_manager',
             name='lifecycle_manager_navigation', output='screen',
             parameters=[{'autostart': True, 'node_names': NAV_NODES}]),
    ]

    if rviz:
        actions.append(Node(package='rviz2', executable='rviz2', name='rviz2',
                            arguments=['-d', os.path.join(share, 'rviz', 'navigation.rviz')]))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('controller', default_value='dwb', description='dwb | mppi'),
        DeclareLaunchArgument('map', default_value=DEFAULT_MAP),
        # Sim test (static box mid-corridor): with false DWB stops in front of the box and
        # MPPI passes it but circles near the goal; with true both reach the goal.
        DeclareLaunchArgument('global_obstacles', default_value='true',
                              description='false = pure reactive avoidance (local controller only)'),
        DeclareLaunchArgument('use_pid', default_value='true'),
        DeclareLaunchArgument('extra_params', default_value='',
                              description='optional yaml loaded last (overrides the rest)'),
        DeclareLaunchArgument('rviz', default_value='true'),
        OpaqueFunction(function=_setup),
    ])
