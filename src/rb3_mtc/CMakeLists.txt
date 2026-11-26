cmake_minimum_required(VERSION 3.8)
project(rb3_mtc)
if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()
set(CMAKE_CXX_STANDARD 17)

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(moveit_task_constructor_core REQUIRED)
find_package(moveit_ros_planning_interface REQUIRED)
find_package(moveit_msgs REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(tf2_ros REQUIRED)

add_library(rb3_mtc_lib src/scene_utils.cpp src/config.cpp src/tasks.cpp src/perception.cpp)
target_include_directories(rb3_mtc_lib PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(rb3_mtc_lib PUBLIC rclcpp moveit_task_constructor_core moveit_ros_planning_interface
  moveit_msgs geometry_msgs tf2_geometry_msgs tf2_ros)

add_executable(rb3_mtc_node src/mtc_node.cpp)
target_link_libraries(rb3_mtc_node rb3_mtc_lib)

install(TARGETS rb3_mtc_lib EXPORT export_rb3_mtc_lib ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(TARGETS rb3_mtc_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(launch_testing_ament_cmake REQUIRED)
  ament_add_gtest(test_scene_utils test/test_scene_utils.cpp)
  target_link_libraries(test_scene_utils rb3_mtc_lib)
  add_launch_test(test/test_mtc_plan.py TIMEOUT 500)
  add_launch_test(test/test_mtc_execute.py TIMEOUT 900)
  add_launch_test(test/test_mtc_sequence.py TIMEOUT 1800)
  add_launch_test(test/test_mtc_perception.py TIMEOUT 400)
  add_launch_test(test/test_mtc_vision_pick.py TIMEOUT 1200)
endif()

ament_package()
