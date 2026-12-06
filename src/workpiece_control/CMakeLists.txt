cmake_minimum_required(VERSION 3.8)

project(workpiece_control)

set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(rcl_interfaces REQUIRED)
find_package(controller_interface REQUIRED)
find_package(pluginlib REQUIRED)
find_package(realtime_tools REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(tf2_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(custom_msgs REQUIRED)
find_package(control_msgs REQUIRED)
find_package(urdf REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(orocos_kdl_vendor REQUIRED)
find_package(kdl_parser REQUIRED)
find_package(franka_kdl REQUIRED)

add_library(workpiece_control SHARED
  src/admittance_controller.cpp
  src/potential_field_controller.cpp
)

target_include_directories(${PROJECT_NAME} PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>
)

ament_target_dependencies(${PROJECT_NAME}
  rclcpp
  rclcpp_lifecycle
  rcl_interfaces
  controller_interface
  pluginlib
  realtime_tools
  geometry_msgs
  sensor_msgs
  std_msgs
  tf2_msgs
  visualization_msgs
  custom_msgs
  control_msgs
  urdf
  orocos_kdl_vendor
  kdl_parser
  franka_kdl
)

target_link_libraries(${PROJECT_NAME}
  Eigen3::Eigen
)

install(TARGETS ${PROJECT_NAME}
  ARCHIVE DESTINATION lib
  LIBRARY DESTINATION lib
  RUNTIME DESTINATION bin
)

install(DIRECTORY include/ DESTINATION include)
install(FILES controllers_plugin.xml DESTINATION share/${PROJECT_NAME})

pluginlib_export_plugin_description_file(controller_interface controllers_plugin.xml)

ament_export_dependencies(
  rclcpp
  rclcpp_lifecycle
  rcl_interfaces
  controller_interface
  pluginlib
  realtime_tools
  geometry_msgs
  sensor_msgs
  std_msgs
  tf2_msgs
  visualization_msgs
  custom_msgs
  control_msgs
  urdf
  orocos_kdl_vendor
  kdl_parser
  franka_kdl
)
ament_export_include_directories(include)
ament_export_libraries(${PROJECT_NAME})

ament_package()
