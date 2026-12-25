cmake_minimum_required(VERSION 3.8)
project(bringup_legacy)

find_package(ament_cmake REQUIRED)

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
)

ament_package()
