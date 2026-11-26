cmake_minimum_required(VERSION 3.8)
project(rb3_warehouse)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch worlds textures urdf config
  DESTINATION share/${PROJECT_NAME}
)
install(PROGRAMS scripts/make_warehouse_world.py scripts/make_textures.py scripts/check_reach.py scripts/grab_screenshots.py scripts/warehouse_vacuum_node.py
  DESTINATION lib/${PROJECT_NAME})

if(BUILD_TESTING)
  find_package(launch_testing_ament_cmake REQUIRED)
  add_launch_test(test/test_warehouse_world.py TIMEOUT 240)
endif()

ament_package()
