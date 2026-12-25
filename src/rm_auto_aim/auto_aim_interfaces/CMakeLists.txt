cmake_minimum_required(VERSION 3.8)
project(auto_aim_interfaces)

if(CMAKE_COMPILER_IS_GNUCXX OR CMAKE_CXX_COMPILER_ID MATCHES "Clang")
  add_compile_options(-Wall -Wextra -Wpedantic)
endif()

# find dependencies
find_package(ament_cmake REQUIRED)
find_package(rosidl_default_generators REQUIRED)
find_package(geometry_msgs REQUIRED)

rosidl_generate_interfaces(${PROJECT_NAME}
  "msg/Armor.msg"
  "msg/Armors.msg"
  "msg/Target.msg"

  "msg/DebugLight.msg"
  "msg/DebugLights.msg"
  "msg/DebugArmor.msg"
  "msg/DebugArmors.msg"
  "msg/TrackerInfo.msg"

  "msg/TimeInfo.msg"
  "msg/Globalangle.msg" # 用于接受下位机传输的云台的yaw & pitch角度, 和是否有效
  "msg/SelectedArmor.msg"
  "msg/AimCommand.msg"
  "msg/FireCommand.msg"
  "msg/ImuEulerData.msg"

  DEPENDENCIES
    std_msgs
    geometry_msgs
)


ament_package()
