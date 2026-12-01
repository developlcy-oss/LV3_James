cmake_minimum_required(VERSION 3.16)
project(recycle_manipulation)
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(trajectory_msgs REQUIRED)
find_package(control_msgs REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(recycle_interfaces REQUIRED)
find_package(recycle_kinematics REQUIRED)

add_library(arm_planner STATIC src/arm_planner.cpp)
set_target_properties(arm_planner PROPERTIES POSITION_INDEPENDENT_CODE ON)
target_include_directories(arm_planner PUBLIC $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
target_link_libraries(arm_planner PUBLIC recycle_kinematics::recycle_kinematics)

add_executable(arm_task_server src/arm_task_server.cpp)
target_link_libraries(arm_task_server arm_planner rclcpp::rclcpp rclcpp_action::rclcpp_action
  tf2_ros::tf2_ros ${tf2_geometry_msgs_TARGETS} ${std_msgs_TARGETS} ${geometry_msgs_TARGETS}
  ${sensor_msgs_TARGETS} ${trajectory_msgs_TARGETS} ${control_msgs_TARGETS} ${recycle_interfaces_TARGETS})

install(TARGETS arm_task_server DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_arm_planner test/test_arm_planner.cpp)
  target_link_libraries(test_arm_planner arm_planner)
  target_compile_definitions(test_arm_planner PRIVATE
    TEST_URDF="${CMAKE_CURRENT_SOURCE_DIR}/../../models/robot/turtlebot3_manipulation_9fbf0c1.urdf")
endif()

ament_package()
