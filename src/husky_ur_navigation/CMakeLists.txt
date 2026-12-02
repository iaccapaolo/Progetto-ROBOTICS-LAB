cmake_minimum_required(VERSION 3.8)
project(husky_ur_navigation)

find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(husky_ur_interfaces REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)

# C++ nodes
add_executable(laser_align_node src/laser_align_node.cpp)
ament_target_dependencies(
  laser_align_node 
  rclcpp
  rclcpp_action
  sensor_msgs 
  geometry_msgs 
  tf2 
  tf2_ros 
  tf2_geometry_msgs 
  husky_ur_interfaces
)

install(TARGETS laser_align_node
  DESTINATION lib/${PROJECT_NAME}
)

# Configuration, launch files, saved maps and RViz views (structure of the course package ros2_fra2mo)
install(DIRECTORY config launch maps rviz
  DESTINATION share/${PROJECT_NAME}
)

# Python nodes
install(PROGRAMS scripts/cmd_vel_relay.py scripts/blocked_passage.py scripts/mission_coordinator.py
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()