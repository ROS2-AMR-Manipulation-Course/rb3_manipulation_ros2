cmake_minimum_required(VERSION 3.8)
project(rb3_moveit_config)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

# shared MoveIt setup, imported by the launch files here and in rb3_mtc
ament_python_install_package(${PROJECT_NAME})

install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)
install(PROGRAMS scripts/compute_collision_matrix.py scripts/benchmark_ik.py
  DESTINATION lib/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(launch_testing_ament_cmake REQUIRED)
  add_launch_test(test/test_moveit_fake.py TIMEOUT 240)
  add_launch_test(test/test_moveit_sim.py TIMEOUT 300)
  add_launch_test(test/test_gripper_fake.py TIMEOUT 240)
  add_launch_test(test/test_gripper_sim.py TIMEOUT 300)
  add_launch_test(test/test_gripper_grasp_sim.py TIMEOUT 300)
  add_launch_test(test/test_planning_fake.py TIMEOUT 600)
  add_launch_test(test/test_tool_none_fake.py TIMEOUT 240)
  add_launch_test(test/test_tool_vacuum_fake.py TIMEOUT 240)
  add_launch_test(test/test_tool_marker_fake.py TIMEOUT 240)
  add_launch_test(test/test_tool_two_finger_fake.py TIMEOUT 240)
  add_launch_test(test/test_tool_vacuum_sim.py TIMEOUT 300)
  add_launch_test(test/test_vacuum_sim.py TIMEOUT 600)
  add_launch_test(test/test_drawing_reach_sim.py TIMEOUT 600)
  add_launch_test(test/test_tool_marker_sim.py TIMEOUT 300)
  add_launch_test(test/test_planning_sim.py TIMEOUT 300)
endif()

ament_package()
