cmake_minimum_required(VERSION 3.8)
project(rb3_description)

find_package(ament_cmake REQUIRED)
find_package(xacro REQUIRED)

install(DIRECTORY meshes robots launch rviz
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
