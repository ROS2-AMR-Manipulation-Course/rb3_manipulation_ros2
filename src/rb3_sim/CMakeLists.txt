cmake_minimum_required(VERSION 3.8)
project(rb3_sim)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch urdf config worlds textures
  DESTINATION share/${PROJECT_NAME}
)

install(PROGRAMS scripts/conveyor_node.py scripts/cell_stop.py scripts/vacuum_node.py scripts/package_spawner.py scripts/cloud_frame_fix.py
  scripts/make_warehouse_world.py scripts/make_textures.py scripts/check_reach.py scripts/grab_screenshots.py
  DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(ament_cmake_pytest REQUIRED)
  find_package(launch_testing_ament_cmake REQUIRED)
  ament_add_pytest_test(test_world_presets test/test_world_presets.py)
  add_launch_test(test/test_sim_launch.py TIMEOUT 120)
  add_launch_test(test/test_pick_place_world.py TIMEOUT 120)
  add_launch_test(test/test_conveyor_world.py TIMEOUT 400)
  add_launch_test(test/test_drawing_world.py TIMEOUT 300)
  add_launch_test(test/test_warehouse_world.py TIMEOUT 240)
  add_launch_test(test/test_warehouse_belt.py TIMEOUT 400)
endif()

ament_package()
