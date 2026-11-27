cmake_minimum_required(VERSION 3.8)
project(rb3_vision)

find_package(ament_cmake REQUIRED)
find_package(ament_cmake_python REQUIRED)

ament_python_install_package(${PROJECT_NAME})
install(PROGRAMS scripts/box_detector.py scripts/pick_zone_stopper.py DESTINATION lib/${PROJECT_NAME})

install(DIRECTORY launch config models rviz
  DESTINATION share/${PROJECT_NAME}
)

if(BUILD_TESTING)
  find_package(launch_testing_ament_cmake REQUIRED)
  find_package(ament_cmake_pytest REQUIRED)
  add_launch_test(test/test_camera_sim.py TIMEOUT 120)
  ament_add_pytest_test(test_box_geometry test/test_box_geometry.py TIMEOUT 120)
  ament_add_pytest_test(test_box_tracker test/test_box_tracker.py TIMEOUT 60)
  ament_add_pytest_test(test_zone_stopper test/test_zone_stopper.py TIMEOUT 60)
  add_launch_test(test/test_box_detector_sim.py TIMEOUT 400)
  add_launch_test(test/test_box_tracking_sim.py TIMEOUT 400)
  add_launch_test(test/test_pick_zone_sim.py TIMEOUT 600)
endif()

ament_package()
