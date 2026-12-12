cmake_minimum_required(VERSION 3.16)
project(yahboom_r2_bringup CXX)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)

# C++ port of scripts/slip_stop.py (2026-12-11, user approved 14:09)
add_executable(slip_stop_node src/slip_stop_node.cpp)
target_compile_features(slip_stop_node PUBLIC cxx_std_17)
ament_target_dependencies(slip_stop_node rclcpp geometry_msgs nav_msgs std_msgs tf2 tf2_ros)
install(TARGETS slip_stop_node DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})
install(PROGRAMS scripts/cmd_vel_stamper.py scripts/lidar_avoid.py scripts/door_patrol.py DESTINATION lib/${PROJECT_NAME})

ament_package()
