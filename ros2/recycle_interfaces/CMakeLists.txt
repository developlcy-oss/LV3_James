cmake_minimum_required(VERSION 3.16)
project(recycle_interfaces)
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
rosidl_generate_interfaces(${PROJECT_NAME}
  msg/DetectedObject.msg
  msg/DetectedObjectArray.msg
  msg/SafetyEvent.msg
  msg/SafetyStatus.msg
  msg/MissionStatus.msg
  action/ArmTask.action
  srv/CheckObject.srv
  srv/Collect.srv
  DEPENDENCIES std_msgs geometry_msgs)
ament_export_dependencies(rosidl_default_runtime)
ament_package()
