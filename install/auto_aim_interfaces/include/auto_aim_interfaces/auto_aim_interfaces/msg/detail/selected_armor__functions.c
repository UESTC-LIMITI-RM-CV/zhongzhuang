// generated from rosidl_generator_c/resource/idl__functions.c.em
// with input from auto_aim_interfaces:msg/SelectedArmor.idl
// generated code does not contain a copyright notice
#include "auto_aim_interfaces/msg/detail/selected_armor__functions.h"

#include <assert.h>
#include <stdbool.h>
#include <stdlib.h>
#include <string.h>

#include "rcutils/allocator.h"


// Include directives for member types
// Member `header`
#include "std_msgs/msg/detail/header__functions.h"
// Member `target_id`
#include "rosidl_runtime_c/string_functions.h"
// Member `pose`
#include "geometry_msgs/msg/detail/pose__functions.h"

bool
auto_aim_interfaces__msg__SelectedArmor__init(auto_aim_interfaces__msg__SelectedArmor * msg)
{
  if (!msg) {
    return false;
  }
  // header
  if (!std_msgs__msg__Header__init(&msg->header)) {
    auto_aim_interfaces__msg__SelectedArmor__fini(msg);
    return false;
  }
  // valid
  // target_id
  if (!rosidl_runtime_c__String__init(&msg->target_id)) {
    auto_aim_interfaces__msg__SelectedArmor__fini(msg);
    return false;
  }
  // armor_index
  // armors_num
  // pose
  if (!geometry_msgs__msg__Pose__init(&msg->pose)) {
    auto_aim_interfaces__msg__SelectedArmor__fini(msg);
    return false;
  }
  // predicted_yaw
  // priority
  return true;
}

void
auto_aim_interfaces__msg__SelectedArmor__fini(auto_aim_interfaces__msg__SelectedArmor * msg)
{
  if (!msg) {
    return;
  }
  // header
  std_msgs__msg__Header__fini(&msg->header);
  // valid
  // target_id
  rosidl_runtime_c__String__fini(&msg->target_id);
  // armor_index
  // armors_num
  // pose
  geometry_msgs__msg__Pose__fini(&msg->pose);
  // predicted_yaw
  // priority
}

bool
auto_aim_interfaces__msg__SelectedArmor__are_equal(const auto_aim_interfaces__msg__SelectedArmor * lhs, const auto_aim_interfaces__msg__SelectedArmor * rhs)
{
  if (!lhs || !rhs) {
    return false;
  }
  // header
  if (!std_msgs__msg__Header__are_equal(
      &(lhs->header), &(rhs->header)))
  {
    return false;
  }
  // valid
  if (lhs->valid != rhs->valid) {
    return false;
  }
  // target_id
  if (!rosidl_runtime_c__String__are_equal(
      &(lhs->target_id), &(rhs->target_id)))
  {
    return false;
  }
  // armor_index
  if (lhs->armor_index != rhs->armor_index) {
    return false;
  }
  // armors_num
  if (lhs->armors_num != rhs->armors_num) {
    return false;
  }
  // pose
  if (!geometry_msgs__msg__Pose__are_equal(
      &(lhs->pose), &(rhs->pose)))
  {
    return false;
  }
  // predicted_yaw
  if (lhs->predicted_yaw != rhs->predicted_yaw) {
    return false;
  }
  // priority
  if (lhs->priority != rhs->priority) {
    return false;
  }
  return true;
}

bool
auto_aim_interfaces__msg__SelectedArmor__copy(
  const auto_aim_interfaces__msg__SelectedArmor * input,
  auto_aim_interfaces__msg__SelectedArmor * output)
{
  if (!input || !output) {
    return false;
  }
  // header
  if (!std_msgs__msg__Header__copy(
      &(input->header), &(output->header)))
  {
    return false;
  }
  // valid
  output->valid = input->valid;
  // target_id
  if (!rosidl_runtime_c__String__copy(
      &(input->target_id), &(output->target_id)))
  {
    return false;
  }
  // armor_index
  output->armor_index = input->armor_index;
  // armors_num
  output->armors_num = input->armors_num;
  // pose
  if (!geometry_msgs__msg__Pose__copy(
      &(input->pose), &(output->pose)))
  {
    return false;
  }
  // predicted_yaw
  output->predicted_yaw = input->predicted_yaw;
  // priority
  output->priority = input->priority;
  return true;
}

auto_aim_interfaces__msg__SelectedArmor *
auto_aim_interfaces__msg__SelectedArmor__create(void)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  auto_aim_interfaces__msg__SelectedArmor * msg = (auto_aim_interfaces__msg__SelectedArmor *)allocator.allocate(sizeof(auto_aim_interfaces__msg__SelectedArmor), allocator.state);
  if (!msg) {
    return NULL;
  }
  memset(msg, 0, sizeof(auto_aim_interfaces__msg__SelectedArmor));
  bool success = auto_aim_interfaces__msg__SelectedArmor__init(msg);
  if (!success) {
    allocator.deallocate(msg, allocator.state);
    return NULL;
  }
  return msg;
}

void
auto_aim_interfaces__msg__SelectedArmor__destroy(auto_aim_interfaces__msg__SelectedArmor * msg)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (msg) {
    auto_aim_interfaces__msg__SelectedArmor__fini(msg);
  }
  allocator.deallocate(msg, allocator.state);
}


bool
auto_aim_interfaces__msg__SelectedArmor__Sequence__init(auto_aim_interfaces__msg__SelectedArmor__Sequence * array, size_t size)
{
  if (!array) {
    return false;
  }
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  auto_aim_interfaces__msg__SelectedArmor * data = NULL;

  if (size) {
    if (size > SIZE_MAX / sizeof(auto_aim_interfaces__msg__SelectedArmor)) {
      return false;
    }
    data = (auto_aim_interfaces__msg__SelectedArmor *)allocator.zero_allocate(size, sizeof(auto_aim_interfaces__msg__SelectedArmor), allocator.state);
    if (!data) {
      return false;
    }
    // initialize all array elements
    size_t i;
    for (i = 0; i < size; ++i) {
      bool success = auto_aim_interfaces__msg__SelectedArmor__init(&data[i]);
      if (!success) {
        break;
      }
    }
    if (i < size) {
      // if initialization failed finalize the already initialized array elements
      for (; i > 0; --i) {
        auto_aim_interfaces__msg__SelectedArmor__fini(&data[i - 1]);
      }
      allocator.deallocate(data, allocator.state);
      return false;
    }
  }
  array->data = data;
  array->size = size;
  array->capacity = size;
  return true;
}

void
auto_aim_interfaces__msg__SelectedArmor__Sequence__fini(auto_aim_interfaces__msg__SelectedArmor__Sequence * array)
{
  if (!array) {
    return;
  }
  rcutils_allocator_t allocator = rcutils_get_default_allocator();

  if (array->data) {
    // ensure that data and capacity values are consistent
    assert(array->capacity > 0);
    // finalize all array elements
    for (size_t i = 0; i < array->capacity; ++i) {
      auto_aim_interfaces__msg__SelectedArmor__fini(&array->data[i]);
    }
    allocator.deallocate(array->data, allocator.state);
    array->data = NULL;
    array->size = 0;
    array->capacity = 0;
  } else {
    // ensure that data, size, and capacity values are consistent
    assert(0 == array->size);
    assert(0 == array->capacity);
  }
}

auto_aim_interfaces__msg__SelectedArmor__Sequence *
auto_aim_interfaces__msg__SelectedArmor__Sequence__create(size_t size)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  auto_aim_interfaces__msg__SelectedArmor__Sequence * array = (auto_aim_interfaces__msg__SelectedArmor__Sequence *)allocator.allocate(sizeof(auto_aim_interfaces__msg__SelectedArmor__Sequence), allocator.state);
  if (!array) {
    return NULL;
  }
  bool success = auto_aim_interfaces__msg__SelectedArmor__Sequence__init(array, size);
  if (!success) {
    allocator.deallocate(array, allocator.state);
    return NULL;
  }
  return array;
}

void
auto_aim_interfaces__msg__SelectedArmor__Sequence__destroy(auto_aim_interfaces__msg__SelectedArmor__Sequence * array)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (array) {
    auto_aim_interfaces__msg__SelectedArmor__Sequence__fini(array);
  }
  allocator.deallocate(array, allocator.state);
}

bool
auto_aim_interfaces__msg__SelectedArmor__Sequence__are_equal(const auto_aim_interfaces__msg__SelectedArmor__Sequence * lhs, const auto_aim_interfaces__msg__SelectedArmor__Sequence * rhs)
{
  if (!lhs || !rhs) {
    return false;
  }
  if (lhs->size != rhs->size) {
    return false;
  }
  for (size_t i = 0; i < lhs->size; ++i) {
    if (!auto_aim_interfaces__msg__SelectedArmor__are_equal(&(lhs->data[i]), &(rhs->data[i]))) {
      return false;
    }
  }
  return true;
}

bool
auto_aim_interfaces__msg__SelectedArmor__Sequence__copy(
  const auto_aim_interfaces__msg__SelectedArmor__Sequence * input,
  auto_aim_interfaces__msg__SelectedArmor__Sequence * output)
{
  if (!input || !output) {
    return false;
  }
  if (output->capacity < input->size) {
    if (input->size > SIZE_MAX / sizeof(auto_aim_interfaces__msg__SelectedArmor)) {
      return false;
    }
    const size_t allocation_size =
      input->size * sizeof(auto_aim_interfaces__msg__SelectedArmor);
    rcutils_allocator_t allocator = rcutils_get_default_allocator();
    auto_aim_interfaces__msg__SelectedArmor * data =
      (auto_aim_interfaces__msg__SelectedArmor *)allocator.reallocate(
      output->data, allocation_size, allocator.state);
    if (!data) {
      return false;
    }
    // If reallocation succeeded, memory may or may not have been moved
    // to fulfill the allocation request, invalidating output->data.
    output->data = data;
    for (size_t i = output->capacity; i < input->size; ++i) {
      if (!auto_aim_interfaces__msg__SelectedArmor__init(&output->data[i])) {
        // If initialization of any new item fails, roll back
        // all previously initialized items. Existing items
        // in output are to be left unmodified.
        for (; i-- > output->capacity; ) {
          auto_aim_interfaces__msg__SelectedArmor__fini(&output->data[i]);
        }
        return false;
      }
    }
    output->capacity = input->size;
  }
  output->size = input->size;
  for (size_t i = 0; i < input->size; ++i) {
    if (!auto_aim_interfaces__msg__SelectedArmor__copy(
        &(input->data[i]), &(output->data[i])))
    {
      return false;
    }
  }
  return true;
}
