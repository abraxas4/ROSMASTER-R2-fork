"""R2 standard command chain (STD_CMD=1): collision_monitor + twist_mux.

  Nav2 velocity_smoother -> /cmd_vel_smoothed -> collision_monitor -> /cmd_vel_nav_safe -+
  yahboom_joy_R2 (Joy ON) -> /cmd_vel_joy ----------------------------------------------+-> twist_mux -> /cmd_vel -> driver
  Nav2 BackUp (behavior_server) -> /cmd_vel_recovery (priority 20) ---------------------+
  slip_stop.py -> /r2_halt (Bool lock, priority 255) -----------------------------------+

Parameters: scripts/params/r2_collision_monitor.yaml, scripts/params/r2_twist_mux.yaml.
use_camera:=true adds the depth point cloud as a second collision_monitor source
(params/r2_collision_monitor_camera.yaml).
"""

import os

from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, ExecuteProcess, OpaqueFunction
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def _setup(context, *args, **kwargs):
    params_dir = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'params')
    cm_yaml = os.path.abspath(os.path.join(params_dir, 'r2_collision_monitor.yaml'))
    mux_yaml = os.path.abspath(os.path.join(params_dir, 'r2_twist_mux.yaml'))
    use_camera = LaunchConfiguration('use_camera').perform(context).lower() in ('1', 'true', 'yes')
    limit_log = LaunchConfiguration('limit_log').perform(context)
    watch = os.path.abspath(os.path.join(os.path.dirname(os.path.abspath(__file__)), '..',
                                         'cmd_limit_watch.py'))

    cm_params = [cm_yaml]
    if use_camera:
        # a yaml file, not a dict: launch writes list values from dicts as !!python/tuple
        cm_params.append(os.path.abspath(os.path.join(params_dir, 'r2_collision_monitor_camera.yaml')))

    print('[r2_cmd_chain] collision_monitor sources: %s; params %s, %s' % (
        'scan + pointcloud' if use_camera else 'scan', cm_yaml, mux_yaml))

    return [
        Node(
            package='nav2_collision_monitor',
            executable='collision_monitor',
            name='collision_monitor',
            output='screen',
            parameters=cm_params),
        Node(
            package='nav2_lifecycle_manager',
            executable='lifecycle_manager',
            name='lifecycle_manager_collision_monitor',
            output='screen',
            parameters=[{'use_sim_time': False,
                         'autostart': True,
                         'node_names': ['collision_monitor'],
                         # 2026-12-11 (prepared): bond wait 4.0 s (Humble default, current value) -> 10.0 s.
                         # attempt_respawn_reconnection is already true and bond_respawn_max_duration 10.0
                         # on the running lifecycle_manager_collision_monitor (ros2 param dump 09:47).
                         'bond_timeout': 10.0,
                         'attempt_respawn_reconnection': True,
                         'bond_respawn_max_duration': 10.0}]),
        Node(
            package='twist_mux',
            executable='twist_mux',
            name='twist_mux',
            output='screen',
            parameters=[mux_yaml],
            remappings=[('cmd_vel_out', '/cmd_vel')]),
        # read-only: logs every clip/stop/source switch (rule: limits leave a log line)
        ExecuteProcess(cmd=['python3', watch] + (['--out', limit_log] if limit_log else []),
                       output='screen'),
    ]


def generate_launch_description():
    return LaunchDescription([
        DeclareLaunchArgument('use_camera', default_value='false',
                              description='add /camera/depth/points to collision_monitor'),
        DeclareLaunchArgument('limit_log', default_value='',
                              description='file for cmd_limit_watch.py (LIMIT / MUX / LOCK lines)'),
        OpaqueFunction(function=_setup),
    ])
