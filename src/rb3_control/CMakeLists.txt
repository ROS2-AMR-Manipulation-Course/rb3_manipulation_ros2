cmake_minimum_required(VERSION 3.8)
project(rb3_control)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch config
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(launch_testing_ament_cmake REQUIRED)
  add_launch_test(test/test_fake_trajectory.py TIMEOUT 180)
  add_launch_test(test/test_sim_trajectory.py TIMEOUT 240)
endif()

ament_package()
