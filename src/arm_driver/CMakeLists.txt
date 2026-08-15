cmake_minimum_required(VERSION 3.8)
project(arm_driver)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Find Dependencies
find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(control_msgs REQUIRED)

# Executable Targets
add_executable(esp32_serial_node src/esp32_serial_node.cpp)
ament_target_dependencies(esp32_serial_node 
  rclcpp 
  sensor_msgs 
  std_msgs
)

add_executable(trajectory_converter_node src/trajectory_converter_node.cpp)
ament_target_dependencies(trajectory_converter_node 
  rclcpp 
  rclcpp_action
  std_msgs 
  trajectory_msgs
  control_msgs
  sensor_msgs
)

add_executable(safety_monitor_node src/safety_monitor_node.cpp)
ament_target_dependencies(safety_monitor_node 
  rclcpp 
  std_msgs
)

# Install Targets
install(TARGETS
  esp32_serial_node
  trajectory_converter_node
  safety_monitor_node
  DESTINATION lib/${PROJECT_NAME}
)

# Install Launch Directory
install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}/
)

ament_package()