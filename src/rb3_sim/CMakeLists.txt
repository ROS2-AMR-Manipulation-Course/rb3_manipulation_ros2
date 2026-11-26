cmake_minimum_required(VERSION 3.8)
project(rb3_sim)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch urdf config worlds
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS scripts/vacuum_node.py scripts/package_spawner.py DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(launch_testing_ament_cmake REQUIRED)
  add_launch_test(test/test_sim_launch.py TIMEOUT 120)
  add_launch_test(test/test_pick_place_world.py TIMEOUT 120)
  add_launch_test(test/test_conveyor_world.py TIMEOUT 400)
  add_launch_test(test/test_drawing_world.py TIMEOUT 300)
endif()

ament_package()
