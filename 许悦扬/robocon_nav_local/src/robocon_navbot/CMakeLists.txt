cmake_minimum_required(VERSION 3.8)
project(robocon_navbot)

find_package(ament_cmake REQUIRED)

install(DIRECTORY models urdf worlds maps launch config rviz scripts
  DESTINATION share/${PROJECT_NAME})

ament_package()
