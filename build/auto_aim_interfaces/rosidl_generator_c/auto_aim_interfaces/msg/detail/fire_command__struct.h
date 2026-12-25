// generated from rosidl_generator_c/resource/idl__struct.h.em
// with input from auto_aim_interfaces:msg/FireCommand.idl
// generated code does not contain a copyright notice

// IWYU pragma: private, include "auto_aim_interfaces/msg/fire_command.h"


#ifndef AUTO_AIM_INTERFACES__MSG__DETAIL__FIRE_COMMAND__STRUCT_H_
#define AUTO_AIM_INTERFACES__MSG__DETAIL__FIRE_COMMAND__STRUCT_H_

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

/// Struct defined in msg/FireCommand in the package auto_aim_interfaces.
typedef struct auto_aim_interfaces__msg__FireCommand
{
  std_msgs__msg__Header header;
  bool valid;
  bool fire_allowed;
  bool fire_trigger;
  rosidl_runtime_c__String target_id;
  int32_t armor_index;
  double yaw_error;
  double pitch_error;
  double stable_time;
  double aim_command_age;
} auto_aim_interfaces__msg__FireCommand;

// Struct for a sequence of auto_aim_interfaces__msg__FireCommand.
typedef struct auto_aim_interfaces__msg__FireCommand__Sequence
{
  auto_aim_interfaces__msg__FireCommand * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} auto_aim_interfaces__msg__FireCommand__Sequence;

#ifdef __cplusplus
}
#endif

#endif  // AUTO_AIM_INTERFACES__MSG__DETAIL__FIRE_COMMAND__STRUCT_H_
