"""Orbbec Astra Plus depth camera for the Python-driver stack (USE_CAMERA=1, DRIVER=python).

Same settings as the use_camera block in r2_bringup/launch/r2_bringup.launch.py
(the ros2_control stack uses that block instead):
  - publish_tf:=false and static camera frames (the driver's dynamic /tf gave
    camera_color_frame two parents and the costmap dropped messages, 2026-11-24)
  - depth 320x240: the 640x480 cloud starved controller_server on the Orin
URDF owns base_link -> camera_link. Point cloud: /camera/depth/points (raw), /camera/depth/points_5hz (throttled copy used by
costmap, collision_monitor and bag recording, 2026-12-13).
Depth range of the Astra Pro Plus: 0.6 - 8 m (nothing closer than 0.6 m is seen).
"""

from ament_index_python.packages import get_package_share_directory
from launch import LaunchDescription
from launch.actions import IncludeLaunchDescription
from launch.launch_description_sources import AnyLaunchDescriptionSource
from launch_ros.actions import Node
import os

CAM_STATIC = [
    # parent, child, x, y, z, qx, qy, qz, qw  (values as r2_bringup.launch.py)
    ('camera_link', 'camera_depth_frame', '0', '0', '0', '0', '0', '0', '1'),
    ('camera_link', 'camera_color_frame', '-0.001407', '0.024868', '-0.000057',
     '0.000956', '0.004227', '0.001073', '0.999990'),
    ('camera_depth_frame', 'camera_depth_optical_frame', '0', '0', '0',
     '-0.5', '0.5', '-0.5', '0.5'),
    ('camera_color_frame', 'camera_color_optical_frame', '0', '0', '0',
     '-0.5', '0.5', '-0.5', '0.5'),
]


def generate_launch_description():
    actions = [IncludeLaunchDescription(
        AnyLaunchDescriptionSource(os.path.join(
            get_package_share_directory('astra_camera'), 'launch', 'astro_pro_plus.launch.xml')),
        # 2026-12-11 (user approved 12:33): same camera args as r2_bringup.launch.py.
        launch_arguments={'publish_tf': 'false',
                          # 2026-12-11 (user delegated 13:11): 160x120 @30, same as r2_bringup.launch.py.
                          'depth_width': '160', 'depth_height': '120',
                          # 2026-12-11 (user approved 13:01): same as r2_bringup.launch.py.
                          'use_uvc_camera': 'false',
                          'enable_color': 'false', 'enable_ir': 'false',
                          'enable_point_cloud': 'true',
                          'enable_colored_point_cloud': 'false'}.items())]
    # 2026-12-13 (Claude request, user approved): ONE 5 Hz copy of the point cloud. Costmap,
    # collision_monitor and the bag recorder read /camera/depth/points_5hz; the raw topic
    # (307 kB x 13-25/s) then has a single subscriber. a024: camera off -> total CPU 86.9 -> 52.4 %.
    # Node() runs /opt/ros/humble/lib/topic_tools/throttle directly (no 'ros2 run' wrapper, whose
    # child survived SIGINT as an orphan, 2026-12-13 10:38). Humble: <type> <input> <rate> <output>.
    actions.append(Node(
        package='topic_tools', executable='throttle', name='depth_points_throttle_5hz',
        output='screen',
        arguments=['messages', '/camera/depth/points', '5.0', '/camera/depth/points_5hz']))
    for parent, child, x, y, z, qx, qy, qz, qw in CAM_STATIC:
        actions.append(Node(
            package='tf2_ros', executable='static_transform_publisher',
            name=f'{child}_static_tf',
            arguments=['--x', x, '--y', y, '--z', z, '--qx', qx, '--qy', qy, '--qz', qz,
                       '--qw', qw, '--frame-id', parent, '--child-frame-id', child]))
    return LaunchDescription(actions)
