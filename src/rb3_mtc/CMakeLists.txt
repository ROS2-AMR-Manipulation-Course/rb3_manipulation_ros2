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
find_package(std_srvs REQUIRED)
find_package(std_msgs REQUIRED)
find_package(rb3_vision_msgs REQUIRED)

set(RB3_MTC_DEPS rclcpp moveit_task_constructor_core moveit_ros_planning_interface moveit_msgs geometry_msgs
  tf2_geometry_msgs tf2_ros)

# shared by both programs: planning-scene boxes, task and planner setup
add_library(rb3_mtc_common src/common/scene_utils.cpp src/common/task_utils.cpp)
target_include_directories(rb3_mtc_common PUBLIC
  $<BUILD_INTERFACE:${CMAKE_CURRENT_SOURCE_DIR}/include>
  $<INSTALL_INTERFACE:include>)
ament_target_dependencies(rb3_mtc_common PUBLIC ${RB3_MTC_DEPS})

# gripper pick-and-place (library, also used by the gtest) and its node
add_library(rb3_mtc_lib src/gripper/config.cpp src/gripper/tasks.cpp src/gripper/perception.cpp)
target_link_libraries(rb3_mtc_lib PUBLIC rb3_mtc_common)
ament_target_dependencies(rb3_mtc_lib PUBLIC ${RB3_MTC_DEPS})

add_executable(rb3_mtc_node src/gripper/mtc_node.cpp)
target_link_libraries(rb3_mtc_node rb3_mtc_lib)

# vacuum pick-and-place (warehouse world of rb3_sim)
add_executable(vacuum_mtc_node src/vacuum/node.cpp src/vacuum/config.cpp src/vacuum/tasks.cpp
  src/vacuum/vision_input.cpp src/vacuum/vision_source.cpp)
target_link_libraries(vacuum_mtc_node rb3_mtc_common)
ament_target_dependencies(vacuum_mtc_node ${RB3_MTC_DEPS} std_srvs std_msgs rb3_vision_msgs)

install(TARGETS rb3_mtc_common rb3_mtc_lib EXPORT export_rb3_mtc_lib ARCHIVE DESTINATION lib LIBRARY DESTINATION lib RUNTIME DESTINATION bin)
install(TARGETS rb3_mtc_node vacuum_mtc_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY include/ DESTINATION include)
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_gtest REQUIRED)
  find_package(launch_testing_ament_cmake REQUIRED)
  ament_add_gtest(test_scene_utils test/test_scene_utils.cpp)
  target_link_libraries(test_scene_utils rb3_mtc_lib)
  ament_add_gtest(test_vision_input test/test_vision_input.cpp src/vacuum/vision_input.cpp)
  target_link_libraries(test_vision_input rb3_mtc_common)
  ament_target_dependencies(test_vision_input rclcpp)
  add_launch_test(test/test_mtc_plan.py TIMEOUT 500)
  add_launch_test(test/test_mtc_execute.py TIMEOUT 900)
  add_launch_test(test/test_mtc_sequence.py TIMEOUT 1800)
  add_launch_test(test/test_mtc_perception.py TIMEOUT 400)
  add_launch_test(test/test_mtc_vision_pick.py TIMEOUT 1200)
  add_launch_test(test/test_vacuum_plan.py TIMEOUT 400)
  add_launch_test(test/test_vacuum_vision_plan.py TIMEOUT 900)
  add_launch_test(test/test_vacuum_vision_execute.py TIMEOUT 2400)
  add_launch_test(test/test_cell_stop_sim.py TIMEOUT 1200)
endif()

ament_package()
