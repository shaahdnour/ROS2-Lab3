cmake_minimum_required(VERSION 3.8)
project(arm_autonomous_simulation)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY
    urdf
    config
    worlds
    launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
