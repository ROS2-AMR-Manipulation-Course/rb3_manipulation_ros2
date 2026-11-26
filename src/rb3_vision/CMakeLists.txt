cmake_minimum_required(VERSION 3.8)
project(rb3_vision)

find_package(ament_cmake REQUIRED)

install(PROGRAMS scripts/cloud_frame_fix.py DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY launch models config rviz
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(launch_testing_ament_cmake REQUIRED)
  add_launch_test(test/test_camera_sim.py TIMEOUT 120)
endif()

ament_package()
