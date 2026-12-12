"""Lidar + odom bringup for AMCL patrol (Python driver stack). No Cartographer, no RTAB-Map.

Launch arguments (start_saved_map_nav.sh passes them; defaults = behaviour before 2026-12-08):
  std_cmd:=true    standard command chain (r2_cmd_chain.launch.py runs twist_mux + collision_monitor)
                   - yahboom_joy_R2 publishes on /cmd_vel_joy instead of cmd_vel
                   - Ackman_driver_R2 scan gate off (gate_enable false); collision_monitor takes over
                   - slip_stop.py also publishes the twist_mux lock /r2_halt (R2_CMD_CHAIN=std)
  use_camera:=true Orbbec depth camera (r2_camera.launch.py)
  ekf_params:=<yaml>  (2026-12-10) lidar + odom chain from r2_python_bringup.launch.py, whose ekf_filter_node
                   loads this repo yaml instead of the installed Yahboom ekf_x1_x3.yaml.
                   Empty (default) = installed Yahboom chain, unchanged.
"""

import os

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import (DeclareLaunchArgument, ExecuteProcess, GroupAction,
                            IncludeLaunchDescription, LogInfo)
from launch.conditions import (IfCondition, LaunchConfigurationEquals,
                               LaunchConfigurationNotEquals, UnlessCondition)
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import SetParameter


def generate_launch_description():
    package_launch_path = os.path.join(
        get_package_share_directory('yahboomcar_nav'), 'launch'
    )
    script_dir = os.path.dirname(os.path.abspath(__file__))
    std_cmd = LaunchConfiguration('std_cmd')
    use_camera = LaunchConfiguration('use_camera')

    ekf_params = LaunchConfiguration('ekf_params')

    def laser_bringup():
        # ekf_params empty: installed Yahboom chain (unchanged). Otherwise the repo chain that differs
        # only in the EKF parameter file (r2_python_bringup.launch.py).
        return GroupAction(scoped=True, actions=[
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource([package_launch_path, '/laser_bringup_launch.py']),
                condition=LaunchConfigurationEquals('ekf_params', '')),
            IncludeLaunchDescription(
                PythonLaunchDescriptionSource(os.path.join(script_dir, 'r2_python_bringup.launch.py')),
                launch_arguments={'ekf_params': ekf_params}.items(),
                condition=LaunchConfigurationNotEquals('ekf_params', '')),
        ])

    # Legacy: unchanged.
    legacy = GroupAction(condition=UnlessCondition(std_cmd), actions=[laser_bringup()])
    # STD_CMD: same nodes, two parameters set for the whole included launch.
    # Only yahboom_joy_R2 declares r2_cmd_vel_topic, only Ackman_driver_R2 declares gate_enable.
    std = GroupAction(condition=IfCondition(std_cmd), scoped=True, actions=[
        LogInfo(msg='[patrol_managed] STD_CMD: joystick -> /cmd_vel_joy, driver scan gate off'),
        SetParameter(name='r2_cmd_vel_topic', value='/cmd_vel_joy'),
        SetParameter(name='gate_enable', value=False),
        laser_bringup(),
    ])

    camera = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(os.path.join(script_dir, 'r2_camera.launch.py')),
        condition=IfCondition(use_camera))

    speed_guard = ExecuteProcess(
        cmd=['python3', os.path.join(script_dir, '..', 'mapping_speed_guard.py')],
        output='screen',
    )
    slip_stop_legacy = ExecuteProcess(
        cmd=['python3', os.path.join(script_dir, '..', 'slip_stop.py')],
        output='screen', condition=UnlessCondition(std_cmd),
    )
    slip_stop_std = ExecuteProcess(
        cmd=['python3', os.path.join(script_dir, '..', 'slip_stop.py')],
        additional_env={'R2_CMD_CHAIN': 'std'},
        output='screen', condition=IfCondition(std_cmd),
    )

    return LaunchDescription([
        DeclareLaunchArgument('std_cmd', default_value='false'),
        DeclareLaunchArgument('use_camera', default_value='false'),
        DeclareLaunchArgument('ekf_params', default_value=''),
        legacy,
        std,
        camera,
        speed_guard,
        slip_stop_legacy,
        slip_stop_std,
    ])
