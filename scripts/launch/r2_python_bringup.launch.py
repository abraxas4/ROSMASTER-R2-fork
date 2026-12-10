"""R2 lidar + odom bringup for the Python-driver stack, EKF params from the repo (2026-12-10).

Equivalent of the installed Yahboom chain
  yahboomcar_nav/laser_bringup_launch.py (ROBOT_TYPE=r2)
    -> yahboomcar_bringup/yahboomcar_bringup_R2_launch.py  (as installed, ~/yahboomcar_ros2_ws/yahboomcar_ws/install)
    -> robot_localization/ekf_x1_x3_launch.py
with ONE difference: ekf_filter_node loads `ekf_params` (scripts/params/r2_ekf_python.yaml) instead of the
installed ekf_x1_x3.yaml. All other nodes, parameters and the lidar/TF actions are copied unchanged from
the installed files (so joy_node keeps the installed defaults; the repo src copy of the R2 launch adds joy
parameters, which the installed one does not have, and are NOT used here).
Installed Yahboom files are not edited. patrol_managed.launch.py uses this file only when ekf_params is
non-empty (start_saved_map_nav.sh EKF_PARAMS=installed -> old chain).

Launch argument: ekf_params:=<absolute path of the EKF yaml>   (logged by LogInfo below)
"""

import os

from ament_index_python.packages import get_package_share_directory, get_package_share_path
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument, IncludeLaunchDescription, LogInfo
from launch.conditions import IfCondition, UnlessCondition, LaunchConfigurationEquals
from launch.launch_description_sources import PythonLaunchDescriptionSource
from launch.substitutions import Command, LaunchConfiguration
from launch_ros.actions import Node
from launch_ros.parameter_descriptions import ParameterValue


def generate_launch_description():
    rplidar_type = os.getenv('RPLIDAR_TYPE')
    default_ekf = os.path.join(os.path.dirname(os.path.abspath(__file__)), '..', 'params',
                               'r2_ekf_python.yaml')

    # ---- yahboomcar_bringup_R2_launch.py (installed copy), only ekf_node differs ----
    urdf_tutorial_path = get_package_share_path('yahboomcar_description')
    default_model_path = urdf_tutorial_path / 'urdf/yahboomcar_R2.urdf.xacro'
    default_rviz_config_path = urdf_tutorial_path / 'rviz/yahboomcar.rviz'

    ekf_arg = DeclareLaunchArgument('ekf_params', default_value=os.path.normpath(default_ekf),
                                    description='EKF parameter yaml for ekf_filter_node')
    gui_arg = DeclareLaunchArgument(name='gui', default_value='false', choices=['true', 'false'],
                                    description='Flag to enable joint_state_publisher_gui')
    model_arg = DeclareLaunchArgument(name='model', default_value=str(default_model_path),
                                      description='Absolute path to robot urdf file')
    rviz_arg = DeclareLaunchArgument(name='rvizconfig', default_value=str(default_rviz_config_path),
                                     description='Absolute path to rviz config file')
    pub_odom_tf_arg = DeclareLaunchArgument(
        'pub_odom_tf', default_value='false',
        description='Whether to publish the tf from the original odom to the base_footprint')

    robot_description = ParameterValue(Command(['xacro ', LaunchConfiguration('model')]),
                                       value_type=str)

    robot_state_publisher_node = Node(
        package='robot_state_publisher',
        executable='robot_state_publisher',
        parameters=[{'robot_description': robot_description}]
    )
    joint_state_publisher_node = Node(
        package='joint_state_publisher',
        executable='joint_state_publisher',
        condition=UnlessCondition(LaunchConfiguration('gui'))
    )
    joint_state_publisher_gui_node = Node(
        package='joint_state_publisher_gui',
        executable='joint_state_publisher_gui',
        condition=IfCondition(LaunchConfiguration('gui'))
    )

    imu_filter_config = os.path.join(
        get_package_share_directory('yahboomcar_bringup'), 'param', 'imu_filter_param.yaml')

    driver_node = Node(package='yahboomcar_bringup', executable='Ackman_driver_R2')

    base_node = Node(
        package='yahboomcar_base_node',
        executable='base_node_R2',
        parameters=[{
            'pub_odom_tf': LaunchConfiguration('pub_odom_tf'),
            'linear_scale_x': 1.0,
            'linear_scale_y': 0.90,
        }]
    )

    imu_filter_node = Node(
        package='imu_filter_madgwick',
        executable='imu_filter_madgwick_node',
        parameters=[imu_filter_config]
    )

    # Same as robot_localization/launch/ekf_x1_x3_launch.py, except the parameter file.
    ekf_node = Node(
        package='robot_localization',
        executable='ekf_node',
        name='ekf_filter_node',
        output='screen',
        parameters=[LaunchConfiguration('ekf_params')],
        remappings=[('/odometry/filtered', '/odom')]
    )

    yahboom_joy_node = Node(package='yahboomcar_ctrl', executable='yahboom_joy_R2')
    joy_node = Node(package='joy', executable='joy_node')

    # ---- laser_bringup_launch.py (installed), R2 branch ----
    lidar_a1_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [os.path.join(get_package_share_directory('sllidar_ros2'), 'launch'),
             '/sllidar_launch.py']),
        condition=LaunchConfigurationEquals('rplidar_type', 'a1'))
    lidar_s2_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [os.path.join(get_package_share_directory('sllidar_ros2'), 'launch'),
             '/sllidar_s2_launch.py']),
        condition=LaunchConfigurationEquals('rplidar_type', 's2'))
    lidar_4ROS_launch = IncludeLaunchDescription(
        PythonLaunchDescriptionSource(
            [os.path.join(get_package_share_directory('ydlidar_ros2_driver'), 'launch'),
             '/ydlidar_raw_launch.py']),
        condition=LaunchConfigurationEquals('rplidar_type', '4ROS'))
    if rplidar_type == '4ROS':
        tf_base_link_to_laser = Node(
            package='tf2_ros', executable='static_transform_publisher',
            arguments=['0.0435', '5.258E-05', '0.11', '0.0', '0', '0', 'base_link', 'laser'])
    else:
        tf_base_link_to_laser = Node(
            package='tf2_ros', executable='static_transform_publisher',
            arguments=['0.0435', '5.258E-05', '0.11', '3.14', '0', '0', 'base_link', 'laser'])

    return LaunchDescription([
        ekf_arg,
        DeclareLaunchArgument('rplidar_type', default_value=os.getenv('RPLIDAR_TYPE', 'a1'),
                              choices=['a1', 's2', '4ROS']),
        LogInfo(msg=['[r2_python_bringup] EKF params file: ', LaunchConfiguration('ekf_params')]),
        gui_arg,
        model_arg,
        rviz_arg,
        pub_odom_tf_arg,
        joint_state_publisher_node,
        joint_state_publisher_gui_node,
        robot_state_publisher_node,
        driver_node,
        base_node,
        imu_filter_node,
        ekf_node,
        yahboom_joy_node,
        joy_node,
        lidar_a1_launch,
        lidar_s2_launch,
        lidar_4ROS_launch,
        tf_base_link_to_laser,
    ])
