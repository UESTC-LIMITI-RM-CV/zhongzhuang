cmake_minimum_required(VERSION 3.10)
project(shtech_core)

# 参考工程原本是 C++14；这里用 C++17（ROS Jazzy 默认），移植代码本身不依赖 C++17 特性
set(CMAKE_CXX_STANDARD 17)
set(CMAKE_CXX_STANDARD_REQUIRED ON)

if(NOT CMAKE_BUILD_TYPE)
  set(CMAKE_BUILD_TYPE Release CACHE STRING "Build type" FORCE)
endif()

find_package(ament_cmake REQUIRED)
find_package(rclcpp REQUIRED)
find_package(builtin_interfaces REQUIRED)
find_package(geometry_msgs REQUIRED)
find_package(tf2 REQUIRED)
find_package(tf2_ros REQUIRED)
find_package(tf2_geometry_msgs REQUIRED)
find_package(std_srvs REQUIRED)
find_package(Eigen3 REQUIRED)
find_package(auto_aim_interfaces REQUIRED)
find_package(interface REQUIRED)
find_package(OpenCV REQUIRED)

add_library(shtech_tinympc STATIC
  src/tinympc/admm.cpp
  src/tinympc/tiny_api.cpp
  src/tinympc/codegen.cpp
  src/tinympc/rho_benchmark.cpp
)
target_include_directories(shtech_tinympc PUBLIC
  "${CMAKE_CURRENT_SOURCE_DIR}/src/tinympc"
  "${CMAKE_CURRENT_SOURCE_DIR}/include"
  "${CMAKE_CURRENT_SOURCE_DIR}/include/shtech_core/tinympc"
)
target_link_libraries(shtech_tinympc PUBLIC Eigen3::Eigen)

add_executable(shtech_tracker
  src/shtech_tracker_v2_node.cpp
  src/CoordTransformer.cpp
  src/Planner.cpp
  src/Tracker.cpp
)

target_include_directories(shtech_tracker PRIVATE
  include
  ${OpenCV_INCLUDE_DIRS}
)

target_link_libraries(shtech_tracker
  Eigen3::Eigen
  shtech_tinympc
  ${OpenCV_LIBS}
)

ament_target_dependencies(shtech_tracker
  rclcpp
  builtin_interfaces
  geometry_msgs
  tf2
  tf2_ros
  tf2_geometry_msgs
  std_srvs
  auto_aim_interfaces
  interface
)

install(TARGETS shtech_tracker
  DESTINATION lib/${PROJECT_NAME}
)

install(DIRECTORY include/
  DESTINATION include
)

install(DIRECTORY launch
  DESTINATION share/${PROJECT_NAME}
  OPTIONAL
)

install(DIRECTORY config
  DESTINATION share/${PROJECT_NAME}
)

ament_export_include_directories(include)
ament_export_dependencies(
  rclcpp
  Eigen3
  auto_aim_interfaces
  OpenCV
)

ament_package()
