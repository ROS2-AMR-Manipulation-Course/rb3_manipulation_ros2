cmake_minimum_required(VERSION 3.8)
project(rb3_vision_msgs)

find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(std_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(vision_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  msg/CutOffRegion.msg
  msg/TrackedBox.msg
  msg/TrackedBoxArray.msg
  DEPENDENCIES std_msgs geometry_msgs vision_msgs)

ament_export_dependencies(rosidl_default_runtime)
ament_package()
