"""GPU 3D TSDF/ESDF obstacle mapping via Isaac ROS nvblox_node (CAMERA_LAYER=nvblox).

Consumes Orbbec Astra Plus depth (/camera/depth/image_raw, uint16 mm, 160x120 @30 Hz)
and /camera/depth/camera_info, uses R2's existing TF tree (global_frame=odom, no Isaac VSLAM),
and publishes /nvblox_node/static_map_slice for Nav2 local_costmap NvbloxCostmapLayer.
"""

import os
from launch import LaunchDescription
from launch.actions import DeclareLaunchArgument
from launch.substitutions import LaunchConfiguration
from launch_ros.actions import Node


def generate_launch_description():
    script_dir = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
    default_params = os.path.join(script_dir, 'params', 'r2_nvblox.yaml')

    params_file_arg = DeclareLaunchArgument(
        'params_file',
        default_value=default_params,
        description='Path to nvblox_node parameter YAML file',
    )

    nvblox_node = Node(
        package='nvblox_ros',
        executable='nvblox_node',
        name='nvblox_node',
        output='screen',
        parameters=[LaunchConfiguration('params_file')],
        remappings=[
            ('camera_0/depth/image', '/camera/depth/image_raw'),
            ('camera_0/depth/camera_info', '/camera/depth/camera_info'),
        ],
    )

    return LaunchDescription([
        params_file_arg,
        nvblox_node,
    ])
