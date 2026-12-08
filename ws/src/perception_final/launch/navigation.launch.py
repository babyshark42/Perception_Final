"""navigation.launch.py — localization + Nav2 with a selectable local controller.

  ros2 launch perception_final navigation.launch.py controller:=dwb  map:=<maps/x.yaml>
  ros2 launch perception_final navigation.launch.py controller:=mppi map:=<maps/x.yaml>

Arguments
  controller        dwb | mppi   which FollowPath plugin (config/nav2/controller_<x>.yaml)
  map               path to the map yaml (default: ~/Perception_Final/maps/l_field.yaml)
  global_obstacles  true | false  false = global planner ignores obstacles -> pure reactive
                                  avoidance by the local controller (config/nav2/global_reactive.yaml)
  extra_params      yaml file(s) loaded LAST, comma separated (try values without editing the main files);
                    a bare name such as mppi_narrow.yaml is looked up in config/nav2/
  use_pid           true | false  true = Nav2 -> /cmd_vel_auto -> drive_controller (PID) -> /cmd_vel
                                  false = Nav2 -> /cmd_vel directly
  rviz              true | false
  fusion            true | false  true = start fusion.launch.py (camera, YOLO, fusion_node) and
                                  add config/nav2/fusion_layer.yaml (obstacles from /fusion/scan)
  relay             true | false  true = robot_relay_node takes /odom,/tf,/tf_static from the robot
                                  once and every PC node uses /odom_pc,/tf_pc,/tf_static_pc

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
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction
from launch.launch_description_sources import PythonLaunchDescriptionSource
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
    relay = _truthy(LaunchConfiguration('relay').perform(context))
    fusion = _truthy(LaunchConfiguration('fusion').perform(context))

    # Parameter files, later ones override earlier ones.
    nav_params = [cfg('nav2', 'nav2_common.yaml'), cfg('nav2', f'controller_{controller}.yaml')]
    if not global_obstacles:
        nav_params.append(cfg('nav2', 'global_reactive.yaml'))
    if fusion:   # camera+LiDAR obstacles as an extra costmap layer
        nav_params.append(cfg('nav2', 'fusion_layer.yaml'))
    extra = LaunchConfiguration('extra_params').perform(context)
    for f in [x for x in extra.split(',') if x.strip()]:   # one or more yaml, comma separated
        f = os.path.expanduser(f.strip())
        if not os.path.isabs(f) and not os.path.exists(f):   # bare name -> config/nav2/<name>
            f = cfg('nav2', f)
        nav_params.append(f)
    # Where the final Nav2 velocity goes
    nav_out = '/cmd_vel_auto' if use_pid else '/cmd_vel'

    if relay:
        # every PC node reads the relayed copies (robot_relay_node) -> the robot sends 1 copy
        tf_remap = [('/tf', '/tf_pc'), ('/tf_static', '/tf_static_pc'),
                    ('/odom', '/odom_pc'), ('odom', '/odom_pc')]
    else:
        tf_remap = [('/tf', 'tf'), ('/tf_static', 'tf_static')]
    actions = [LogInfo(msg=f'[navigation] controller={controller.upper()} map={map_yaml} '
                           f'global_obstacles={global_obstacles} use_pid={use_pid} relay={relay} '
                           f'fusion={fusion} '
                           f'-> Nav2 output {nav_out}')]
    if relay:
        actions.append(Node(package=PKG, executable='robot_relay', name='robot_relay', output='screen'))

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
                 parameters=[cfg('localization.yaml')], remappings=tf_remap, output='screen'),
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

    if fusion:
        actions.append(IncludeLaunchDescription(PythonLaunchDescriptionSource(
            os.path.join(share, 'launch', 'fusion.launch.py'))))

    if rviz:
        actions.append(Node(package='rviz2', executable='rviz2', name='rviz2', remappings=tf_remap,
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
        DeclareLaunchArgument('fusion', default_value='false',
                              description='true = camera+LiDAR fusion (fusion.launch.py) + fusion costmap layer'),
        # 2 Dec: robot Pi sagged/throttled when ~12 PC nodes pulled /tf and /odom over WiFi
        DeclareLaunchArgument('relay', default_value='false',
                              description='true = robot /odom,/tf sent once, relayed to /odom_pc,/tf_pc'),
        OpaqueFunction(function=_setup),
    ])
