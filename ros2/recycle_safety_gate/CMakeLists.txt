cmake_minimum_required(VERSION 3.16)
project(recycle_safety_gate)
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(control_msgs REQUIRED)
find_package(recycle_interfaces REQUIRED)
find_package(recycle_kinematics REQUIRED)

# ROS 와 무관한 검사 로직 (gtest 대상)
add_library(safety_checks STATIC src/checks.cpp)
set_target_properties(safety_checks PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(safety_checks PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
target_link_libraries(safety_checks PUBLIC recycle_kinematics::recycle_kinematics)

add_executable(safety_gate src/safety_gate_node.cpp)
target_link_libraries(safety_gate safety_checks rclcpp::rclcpp rclcpp_action::rclcpp_action
  ${std_msgs_TARGETS} ${std_srvs_TARGETS} ${geometry_msgs_TARGETS} ${sensor_msgs_TARGETS}
  ${trajectory_msgs_TARGETS} ${control_msgs_TARGETS} ${recycle_interfaces_TARGETS})

install(TARGETS safety_gate DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_checks test/test_checks.cpp)
  target_link_libraries(test_checks safety_checks)
  target_compile_definitions(test_checks PRIVATE
    TEST_URDF="${CMAKE_CURRENT_SOURCE_DIR}/../../models/robot/turtlebot3_manipulation_9fbf0c1.urdf")
endif()

ament_package()
