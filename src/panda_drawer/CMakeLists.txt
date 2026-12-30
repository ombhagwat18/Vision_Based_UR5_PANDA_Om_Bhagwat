cmake_minimum_required(VERSION 3.8)
project(panda_drawer)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()
set(CMAKE_CXX_STANDARD 17)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(shape_msgs REQUIRED)
find_package(visualization_msgs REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(moveit_core REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(pattern_interfaces REQUIRED)
# Gazebo Fortress transport, used to spawn and remove the visible trace (/world/<name>/create and /remove).
find_package(ignition-transport11 REQUIRED)
find_package(ignition-msgs8 REQUIRED)

# Pure geometry (no ROS) so it can be unit-tested on its own.
add_library(pattern_generator STATIC src/pattern_generator.cpp)
target_include_directories(pattern_generator PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)

add_executable(pattern_drawer_node src/pattern_drawer_node.cpp)
target_link_libraries(pattern_drawer_node
  pattern_generator
  ignition-transport11::core
  ignition-msgs8::core)
ament_target_dependencies(pattern_drawer_node
  rclcpp geometry_msgs shape_msgs visualization_msgs moveit_msgs
  moveit_core moveit_ros_planning_interface tf2 tf2_ros pattern_interfaces)

install(TARGETS pattern_drawer_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_pattern_generator test/test_pattern_generator.cpp)
  target_link_libraries(test_pattern_generator pattern_generator)
endif()

ament_package()
