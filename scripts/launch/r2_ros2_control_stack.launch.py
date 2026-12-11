"""DRIVER=ros2_control stack for start_saved_map_nav.sh (replaces patrol_managed.launch.py).

Starts yahboom_r2_bringup/r2_bringup.launch.py with lidar + EKF + joystick (+ camera), plus the
same helper scripts as patrol_managed.launch.py (mapping_speed_guard, slip_stop).
STM32 firmware and the Yahboom serial frames are unchanged: yahboom_r2_hardware speaks them.

Differences from the Python-driver stack (patrol_managed.launch.py):
  - Ackman_driver_R2.py / base_node_R2 / Yahboom EKF launch are not started.
  - ackermann_steering_controller reads /cmd_vel (twist_mux output) and stops if it is silent
    for reference_timeout (0.5 s, controllers_humble.yaml).
  - The joystick publishes a standard Twist (linear.x + angular.z) on /cmd_vel_joy; the
    Yahboom linear.y steer value is understood only by the Python driver.
  - slip_stop.py reads the board speed from /ackermann_steering_controller/odometry and
    halts through the twist_mux lock /r2_halt (R2_CMD_CHAIN=std).
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, GroupAction,
                            IncludeLaunchDescription)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node, SetParameter


def generate_launch_description():
    script_dir = os.path.dirname(os.path.abspath(__file__))
    bringup = os.path.join(
        get_package_share_directory('yahboom_r2_bringup'), 'launch', 'r2_bringup.launch.py')

    r2 = GroupAction(scoped=True, actions=[
        # Only yahboom_joy_R2 declares these two; other nodes ignore them.
        SetParameter(name='r2_cmd_vel_topic', value='/cmd_vel_joy'),
        SetParameter(name='r2_standard_twist', value=True),
        IncludeLaunchDescription(
            PythonLaunchDescriptionSource(bringup),
            launch_arguments={
                'use_lidar': 'true',
                'use_ekf': 'true',
                'use_imu': 'true',
                'use_joy': 'true',
                'use_slam': 'false',
                'use_camera': LaunchConfiguration('use_camera'),
            }.items()),
    ])

    std_env = {'R2_CMD_CHAIN': 'std'}
    speed_guard = ExecuteProcess(
        cmd=['python3', os.path.join(script_dir, '..', 'mapping_speed_guard.py')],
        output='screen')
    # 2026-12-11 (user approved 14:09): C++ port of scripts/slip_stop.py (kept as reference).
    # Same node name, topics, thresholds and log lines; the Python one used ~31 % of a core.
    slip_stop = Node(
        package='yahboom_r2_bringup', executable='slip_stop_node', name='slip_stop',
        additional_env=std_env, output='screen')

    return LaunchDescription([
        DeclareLaunchArgument('use_camera', default_value='false'),
        r2,
        speed_guard,
        slip_stop,
    ])
