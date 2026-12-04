"""SLAM (slam_toolbox) and Nav2 for the MoSH-B, run on the laptop.

The Pi runs real_robot.launch.py (wheels, /odom, TF, /scan). Both machines: same network and ROS_DOMAIN_ID, and
no ROS_AUTOMATIC_DISCOVERY_RANGE=LOCALHOST.

    ros2 launch mosh_b_bringup slam_nav.launch.py              # SLAM + Nav2 + RViz
    ros2 launch mosh_b_bringup slam_nav.launch.py nav:=false   # mapping only (drive with teleop)
"""
import os

import yaml
from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo, OpaqueFunction, TimerAction
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def merge(base, extra):
    for k, v in extra.items():
        if isinstance(v, dict) and isinstance(base.get(k), dict):
            merge(base[k], v)
        else:
            base[k] = v
    return base


def rename(d, old, new):
    if isinstance(d, dict):
        return {k: rename(v, old, new) for k, v in d.items()}
    if isinstance(d, list):
        return [rename(v, old, new) for v in d]
    return new if d == old else d


def merged_params(default_file, ours_file, out_name):
    """The installed defaults with our values on top, written to ~/.ros/<out_name>."""
    with open(default_file) as f:
        params = yaml.safe_load(f)
    with open(ours_file) as f:
        merge(params, yaml.safe_load(f))
    params = rename(params, 'base_link', 'base_footprint')
    out = os.path.join(os.environ.get('ROS_HOME', os.path.expanduser('~/.ros')), out_name)
    os.makedirs(os.path.dirname(out), exist_ok=True)
    with open(out, 'w') as f:
        yaml.safe_dump(params, f, sort_keys=False)
    return out


def nav2_manager(context):
    """Newer Nav2 (Lyrical on) no longer starts a lifecycle manager in navigation_launch.py: bringup_launch.py does.
    Start one here in that case. Older Nav2 (Jazzy) has no get_lifecycle_nodes and starts its own."""
    try:
        from nav2_bringup.navigation_launch import get_lifecycle_nodes
    except ImportError:
        return []
    return [Node(package='nav2_lifecycle_manager', executable='lifecycle_manager', name='lifecycle_manager_navigation',
                 output='screen',
                 parameters=[{'use_sim_time': False, 'autostart': True,
                              'node_names': list(get_lifecycle_nodes(context))}])]


def setup(context):
    ours = os.path.join(get_package_share_directory('mosh_b_bringup'), 'config')
    slam_share = get_package_share_directory('slam_toolbox')
    nav_share = get_package_share_directory('nav2_bringup')
    slam_params = merged_params(os.path.join(slam_share, 'config', 'mapper_params_online_async.yaml'),
                                os.path.join(ours, 'mosh_b_slam.yaml'), 'mosh_b_slam_params.yaml')
    actions = [LogInfo(msg=f'SLAM params: {slam_params}'),
               IncludeLaunchDescription(
                   PythonLaunchDescriptionSource(os.path.join(slam_share, 'launch', 'online_async_launch.py')),
                   launch_arguments={'slam_params_file': slam_params, 'use_sim_time': 'false'}.items())]
    if LaunchConfiguration('nav').perform(context).lower() in ('true', '1'):
        nav_params = merged_params(os.path.join(nav_share, 'params', 'nav2_params.yaml'),
                                   os.path.join(ours, 'mosh_b_nav2.yaml'), 'mosh_b_nav2_params.yaml')
        actions += [LogInfo(msg=f'Nav2 params: {nav_params}'),
                    # Nav2 after SLAM has published map -> odom.
                    TimerAction(period=5.0, actions=[IncludeLaunchDescription(
                        PythonLaunchDescriptionSource(os.path.join(nav_share, 'launch', 'navigation_launch.py')),
                        launch_arguments={'params_file': nav_params, 'use_sim_time': 'false', 'autostart': 'true',
                                          'use_keepout_zones': 'False', 'use_speed_zones': 'False'}.items())]
                        + nav2_manager(context))]
    if LaunchConfiguration('rviz').perform(context).lower() in ('true', '1'):
        actions.append(Node(package='rviz2', executable='rviz2', output='screen',
                            arguments=['-d', os.path.join(nav_share, 'rviz', 'nav2_default_view.rviz')]))
    return actions


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('nav', default_value='true', description='Start Nav2 (false: SLAM only)'),
        DeclareLaunchArgument('rviz', default_value='true', description='Start RViz with the Nav2 view'),
        OpaqueFunction(function=setup),
    ])
