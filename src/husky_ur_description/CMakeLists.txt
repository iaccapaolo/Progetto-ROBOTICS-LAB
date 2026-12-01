cmake_minimum_required(VERSION 3.8)
project(husky_ur_description)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY config launch urdf worlds models
  DESTINATION share/${PROJECT_NAME}
)

ament_package()