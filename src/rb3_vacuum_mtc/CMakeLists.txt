cmake_minimum_required(VERSION 3.8)
project(rb3_vacuum_mtc)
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
find_package(std_srvs REQUIRED)

add_executable(vacuum_mtc_node src/node.cpp src/config.cpp src/tasks.cpp)
target_include_directories(vacuum_mtc_node PRIVATE include)
ament_target_dependencies(vacuum_mtc_node rclcpp moveit_task_constructor_core moveit_ros_planning_interface
  moveit_msgs geometry_msgs std_srvs)

install(TARGETS vacuum_mtc_node DESTINATION lib/${PROJECT_NAME})
install(DIRECTORY launch config DESTINATION share/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(launch_testing_ament_cmake REQUIRED)
  add_launch_test(test/test_vacuum_plan.py TIMEOUT 400)
endif()

ament_package()
