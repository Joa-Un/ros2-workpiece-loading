
cmake_minimum_required(VERSION 3.8)
project(workpiece_task)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(controller_manager_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(custom_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
add_executable(workpiece_task_node
  src/workpiece_task_node.cpp
)

target_include_directories(workpiece_task_node PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(workpiece_task_node
  rclcpp
  controller_manager_msgs
  geometry_msgs
  std_msgs
  tf2
  tf2_ros
  custom_msgs
  sensor_msgs 
)

install(TARGETS workpiece_task_node
  DESTINATION lib/${PROJECT_NAME}
)

ament_package()
