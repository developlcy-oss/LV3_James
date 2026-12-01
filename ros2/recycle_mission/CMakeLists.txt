cmake_minimum_required(VERSION 3.16)
project(recycle_mission)
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(rclcpp_action REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(nav_msgs REQUIRED)
find_package(nav2_msgs REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(recycle_interfaces REQUIRED)
find_package(recycle_kinematics REQUIRED)

# 순수 로직 (ROS 의존 없음)
add_library(mission_logic src/mission_logic.cpp src/cycle_log.cpp src/grasp_check.cpp)
target_include_directories(mission_logic PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>)
target_link_libraries(mission_logic PUBLIC recycle_kinematics::recycle_kinematics)

# 파라미터 선언·검사 (노드와 테스트가 같이 씀)
add_library(mission_params src/mission_params.cpp)
target_link_libraries(mission_params PUBLIC mission_logic rclcpp::rclcpp)

add_executable(mission_manager src/mission_manager.cpp)
target_link_libraries(mission_manager mission_params
  rclcpp_action::rclcpp_action tf2::tf2 tf2_ros::tf2_ros tf2_geometry_msgs::tf2_geometry_msgs
  ${geometry_msgs_TARGETS} ${nav_msgs_TARGETS} ${nav2_msgs_TARGETS} ${sensor_msgs_TARGETS}
  ${std_msgs_TARGETS} ${std_srvs_TARGETS} ${recycle_interfaces_TARGETS})

install(TARGETS mission_logic mission_params ARCHIVE DESTINATION lib LIBRARY DESTINATION lib)
install(TARGETS mission_manager DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY config launch DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_mission_logic test/test_mission_logic.cpp)
  target_link_libraries(test_mission_logic mission_logic)

  # config/mission.yaml 의 grasp_cell 이 고정 커밋 URDF 에서 IK·KeepOut 검사를 통과하는지
  ament_add_gtest(test_mission_config test/test_mission_config.cpp)
  target_link_libraries(test_mission_config mission_params)
  target_compile_definitions(test_mission_config PRIVATE
    TEST_URDF="${CMAKE_CURRENT_SOURCE_DIR}/../../models/robot/turtlebot3_manipulation_9fbf0c1.urdf"
    MISSION_YAML="${CMAKE_CURRENT_SOURCE_DIR}/config/mission.yaml")
endif()

ament_package()
