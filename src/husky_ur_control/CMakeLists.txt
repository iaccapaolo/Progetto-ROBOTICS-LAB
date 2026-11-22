cmake_minimum_required(VERSION 3.8)
project(husky_ur_control)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(orocos_kdl REQUIRED)
find_package(kdl_parser REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(geometry_msgs REQUIRED)       



# Arm control node, built with the KDL classes of the course package
add_executable(arm_control_node
  src/arm_control_node.cpp
  src/kdl_robot.cpp
  src/kdl_control.cpp
  src/kdl_planner.cpp)


target_include_directories(arm_control_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  ${EIGEN3_INCLUDE_DIRS})
target_compile_features(arm_control_node PUBLIC cxx_std_17)
ament_target_dependencies(arm_control_node
  rclcpp
  sensor_msgs
  std_msgs
  geometry_msgs
  orocos_kdl
  kdl_parser)

install(TARGETS arm_control_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

ament_package()