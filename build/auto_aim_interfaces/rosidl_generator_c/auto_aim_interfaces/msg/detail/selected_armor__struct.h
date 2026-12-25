// generated from rosidl_generator_c/resource/idl__struct.h.em
// with input from auto_aim_interfaces:msg/SelectedArmor.idl
// generated code does not contain a copyright notice

// IWYU pragma: private, include "auto_aim_interfaces/msg/selected_armor.h"


#ifndef AUTO_AIM_INTERFACES__MSG__DETAIL__SELECTED_ARMOR__STRUCT_H_
#define AUTO_AIM_INTERFACES__MSG__DETAIL__SELECTED_ARMOR__STRUCT_H_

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
// Member 'pose'
#include "geometry_msgs/msg/detail/pose__struct.h"

/// Struct defined in msg/SelectedArmor in the package auto_aim_interfaces.
typedef struct auto_aim_interfaces__msg__SelectedArmor
{
  std_msgs__msg__Header header;
  bool valid;
  rosidl_runtime_c__String target_id;
  int32_t armor_index;
  int32_t armors_num;
  geometry_msgs__msg__Pose pose;
  double predicted_yaw;
  double priority;
} auto_aim_interfaces__msg__SelectedArmor;

// Struct for a sequence of auto_aim_interfaces__msg__SelectedArmor.
typedef struct auto_aim_interfaces__msg__SelectedArmor__Sequence
{
  auto_aim_interfaces__msg__SelectedArmor * data;
  /// The number of valid items in data
  size_t size;
  /// The number of allocated items in data
  size_t capacity;
} auto_aim_interfaces__msg__SelectedArmor__Sequence;

#ifdef __cplusplus
}
#endif

#endif  // AUTO_AIM_INTERFACES__MSG__DETAIL__SELECTED_ARMOR__STRUCT_H_
