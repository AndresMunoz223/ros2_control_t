cmake_minimum_required(VERSION 3.8)
project(agv_controllers)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_lifecycle REQUIRED)
find_package(pluginlib REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(controller_interface REQUIRED) 
find_package(control_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(realtime_tools REQUIRED)
find_package(Eigen3 REQUIRED)

include_directories(include)

add_library(
  ${PROJECT_NAME}
  SHARED
  src/agv_forward_controller.cpp
)

ament_target_dependencies(${PROJECT_NAME} rclcpp rclcpp_lifecycle pluginlib std_msgs geometry_msgs nav_msgs controller_interface control_msgs tf2 tf2_msgs tf2_ros realtime_tools Eigen3)

pluginlib_export_plugin_description_file(controller_interface agv_controllers.xml)


install(TARGETS ${PROJECT_NAME}
  DESTINATION lib
)


install(DIRECTORY include
  DESTINATION include
)


ament_export_libraries(
  ${PROJECT_NAME}
)

ament_export_dependencies(
  rclcpp
  rclcpp_lifecycle
  pluginlib
  std_msgs
  geometry_msgs
  nav_msgs
  controller_interface
  control_msgs
  tf2
  tf2_msgs
  tf2_ros
  realtime_tools
  Eigen3
)

ament_package()
