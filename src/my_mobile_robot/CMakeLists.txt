cmake_minimum_required(VERSION 3.8)
project(my_mobile_robot)

find_package(ament_cmake REQUIRED)

install(
  DIRECTORY urdf launch rviz worlds docs
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
