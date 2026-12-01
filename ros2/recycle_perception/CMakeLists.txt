cmake_minimum_required(VERSION 3.16)
project(recycle_perception)
if(NOT CMAKE_CXX_STANDARD)
  set(CMAKE_CXX_STANDARD 17)
endif()
add_compile_options(-Wall -Wextra -Wpedantic)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(sensor_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(vision_msgs REQUIRED)
find_package(message_filters REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(recycle_interfaces REQUIRED)
find_package(tf2_eigen REQUIRED)
find_package(Eigen3 REQUIRED)

# 순수 계산 (ROS 의존 없음)
add_library(depth_projection src/depth_projection.cpp)
target_include_directories(depth_projection PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)

add_library(region_items src/region_items.cpp)
target_include_directories(region_items PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include/${PROJECT_NAME}>)
target_link_libraries(region_items PUBLIC Eigen3::Eigen)

add_executable(region_item_detector src/region_item_detector_node.cpp)
target_link_libraries(region_item_detector region_items depth_projection rclcpp::rclcpp tf2::tf2 tf2_ros::tf2_ros
  tf2_eigen::tf2_eigen ${sensor_msgs_TARGETS} ${recycle_interfaces_TARGETS})

add_executable(object_localizer src/object_localizer_node.cpp)
target_link_libraries(object_localizer depth_projection
  rclcpp::rclcpp message_filters::message_filters tf2::tf2 tf2_ros::tf2_ros
  tf2_geometry_msgs::tf2_geometry_msgs
  ${sensor_msgs_TARGETS} ${geometry_msgs_TARGETS} ${vision_msgs_TARGETS}
  ${recycle_interfaces_TARGETS})

install(DIRECTORY include/ DESTINATION include/${PROJECT_NAME})
install(TARGETS depth_projection region_items EXPORT export_${PROJECT_NAME}
  ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(TARGETS object_localizer region_item_detector DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})
ament_export_targets(export_${PROJECT_NAME} HAS_LIBRARY_TARGET)

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  ament_add_gtest(test_depth_projection test/test_depth_projection.cpp)
  ament_add_gtest(test_region_items test/test_region_items.cpp)
  target_link_libraries(test_region_items region_items)
  target_link_libraries(test_depth_projection depth_projection)
endif()

ament_package()
