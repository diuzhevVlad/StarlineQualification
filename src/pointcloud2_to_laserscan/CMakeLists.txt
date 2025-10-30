cmake_minimum_required(VERSION 3.8)
project(pointcloud2_to_laserscan)

if(CMAKE_CXX_COMPILER_ID MATCHES "Clang" OR CMAKE_COMPILER_IS_GNUCXX)
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# Use at least C++17
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)

add_executable(pc2_to_scan_node src/pc2_to_scan_node.cpp)
ament_target_dependencies(pc2_to_scan_node rclcpp sensor_msgs)

install(TARGETS pc2_to_scan_node
  RUNTIME DESTINATION lib/${PROJECT_NAME})

ament_package()
