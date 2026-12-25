// generated from rosidl_generator_c/resource/idl__struct.h.em
// with input from auto_aim_interfaces:msg/AimCommand.idl
// generated code does not contain a copyright notice

// IWYU pragma: private, include "auto_aim_interfaces/msg/aim_command.h"


#ifndef AUTO_AIM_INTERFACES__MSG__DETAIL__AIM_COMMAND__STRUCT_H_
#define AUTO_AIM_INTERFACES__MSG__DETAIL__AIM_COMMAND__STRUCT_H_

#ifdef __cplusplus
extern "C"
{
#endif

#include <stdbool.h>
#include <stddef.h>
#include <stdint.h>

// Constants defined in the message

// Include directives for member types
// Member 'header'
#include "std_msgs/msg/detail/header__struct.h"
// Member 'target_id'
#include "rosidl_runtime_c/string.h"
// Member 'predicted_position'
#include "geometry_msgs/msg/detail/point__struct.h"

/// Struct defined in msg/AimCommand in the package auto_aim_interfaces.
typedef struct auto_aim_interfaces__msg__AimCommand
{
  std_msgs__msg__Header header;
  bool valid;
  rosidl_runtime_c__String target_id;
  int32_t armor_index;
  geometry_msgs__msg__Point predicted_position;
  double yaw;
  double pitch;
  double distance;
  double flight_time;
  double bullet_speed;
} auto_aim_interfaces__msg__AimCommand;

// Struct for a sequence of auto_aim_interfaces__msg__AimCommand.
typedef struct auto_aim_interfaces__msg__AimCommand__Sequence
{
  auto_aim_interfaces__msg__AimCommand * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} auto_aim_interfaces__msg__AimCommand__Sequence;

#ifdef __cplusplus
}
#endif

#endif  // AUTO_AIM_INTERFACES__MSG__DETAIL__AIM_COMMAND__STRUCT_H_
