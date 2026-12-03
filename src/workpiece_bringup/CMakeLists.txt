cmake_minimum_required(VERSION 3.8)
project(workpiece_bringup)

find_package(ament_cmake REQUIRED)

# Install launch files, configuration and simulation worlds
install(
  DIRECTORY
    launch
    config
    worlds
  DESTINATION share/${PROJECT_NAME}
)

ament_package()