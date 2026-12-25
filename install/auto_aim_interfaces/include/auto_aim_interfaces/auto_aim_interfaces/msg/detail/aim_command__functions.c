// generated from rosidl_generator_c/resource/idl__functions.c.em
// with input from auto_aim_interfaces:msg/AimCommand.idl
// generated code does not contain a copyright notice
#include "auto_aim_interfaces/msg/detail/aim_command__functions.h"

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
// Member `predicted_position`
#include "geometry_msgs/msg/detail/point__functions.h"

bool
auto_aim_interfaces__msg__AimCommand__init(auto_aim_interfaces__msg__AimCommand * msg)
{
  if (!msg) {
    return false;
  }
  // header
  if (!std_msgs__msg__Header__init(&msg->header)) {
    auto_aim_interfaces__msg__AimCommand__fini(msg);
    return false;
  }
  // valid
  // target_id
  if (!rosidl_runtime_c__String__init(&msg->target_id)) {
    auto_aim_interfaces__msg__AimCommand__fini(msg);
    return false;
  }
  // armor_index
  // predicted_position
  if (!geometry_msgs__msg__Point__init(&msg->predicted_position)) {
    auto_aim_interfaces__msg__AimCommand__fini(msg);
    return false;
  }
  // yaw
  // pitch
  // distance
  // flight_time
  // bullet_speed
  return true;
}

void
auto_aim_interfaces__msg__AimCommand__fini(auto_aim_interfaces__msg__AimCommand * msg)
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
  // predicted_position
  geometry_msgs__msg__Point__fini(&msg->predicted_position);
  // yaw
  // pitch
  // distance
  // flight_time
  // bullet_speed
}

bool
auto_aim_interfaces__msg__AimCommand__are_equal(const auto_aim_interfaces__msg__AimCommand * lhs, const auto_aim_interfaces__msg__AimCommand * rhs)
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
  // predicted_position
  if (!geometry_msgs__msg__Point__are_equal(
      &(lhs->predicted_position), &(rhs->predicted_position)))
  {
    return false;
  }
  // yaw
  if (lhs->yaw != rhs->yaw) {
    return false;
  }
  // pitch
  if (lhs->pitch != rhs->pitch) {
    return false;
  }
  // distance
  if (lhs->distance != rhs->distance) {
    return false;
  }
  // flight_time
  if (lhs->flight_time != rhs->flight_time) {
    return false;
  }
  // bullet_speed
  if (lhs->bullet_speed != rhs->bullet_speed) {
    return false;
  }
  return true;
}

bool
auto_aim_interfaces__msg__AimCommand__copy(
  const auto_aim_interfaces__msg__AimCommand * input,
  auto_aim_interfaces__msg__AimCommand * output)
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
  // predicted_position
  if (!geometry_msgs__msg__Point__copy(
      &(input->predicted_position), &(output->predicted_position)))
  {
    return false;
  }
  // yaw
  output->yaw = input->yaw;
  // pitch
  output->pitch = input->pitch;
  // distance
  output->distance = input->distance;
  // flight_time
  output->flight_time = input->flight_time;
  // bullet_speed
  output->bullet_speed = input->bullet_speed;
  return true;
}

auto_aim_interfaces__msg__AimCommand *
auto_aim_interfaces__msg__AimCommand__create(void)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  auto_aim_interfaces__msg__AimCommand * msg = (auto_aim_interfaces__msg__AimCommand *)allocator.allocate(sizeof(auto_aim_interfaces__msg__AimCommand), allocator.state);
  if (!msg) {
    return NULL;
  }
  memset(msg, 0, sizeof(auto_aim_interfaces__msg__AimCommand));
  bool success = auto_aim_interfaces__msg__AimCommand__init(msg);
  if (!success) {
    allocator.deallocate(msg, allocator.state);
    return NULL;
  }
  return msg;
}

void
auto_aim_interfaces__msg__AimCommand__destroy(auto_aim_interfaces__msg__AimCommand * msg)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (msg) {
    auto_aim_interfaces__msg__AimCommand__fini(msg);
  }
  allocator.deallocate(msg, allocator.state);
}


bool
auto_aim_interfaces__msg__AimCommand__Sequence__init(auto_aim_interfaces__msg__AimCommand__Sequence * array, size_t size)
{
  if (!array) {
    return false;
  }
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  auto_aim_interfaces__msg__AimCommand * data = NULL;

  if (size) {
    if (size > SIZE_MAX / sizeof(auto_aim_interfaces__msg__AimCommand)) {
      return false;
    }
    data = (auto_aim_interfaces__msg__AimCommand *)allocator.zero_allocate(size, sizeof(auto_aim_interfaces__msg__AimCommand), allocator.state);
    if (!data) {
      return false;
    }
    // initialize all array elements
    size_t i;
    for (i = 0; i < size; ++i) {
      bool success = auto_aim_interfaces__msg__AimCommand__init(&data[i]);
      if (!success) {
        break;
      }
    }
    if (i < size) {
      // if initialization failed finalize the already initialized array elements
      for (; i > 0; --i) {
        auto_aim_interfaces__msg__AimCommand__fini(&data[i - 1]);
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
auto_aim_interfaces__msg__AimCommand__Sequence__fini(auto_aim_interfaces__msg__AimCommand__Sequence * array)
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
      auto_aim_interfaces__msg__AimCommand__fini(&array->data[i]);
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

auto_aim_interfaces__msg__AimCommand__Sequence *
auto_aim_interfaces__msg__AimCommand__Sequence__create(size_t size)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  auto_aim_interfaces__msg__AimCommand__Sequence * array = (auto_aim_interfaces__msg__AimCommand__Sequence *)allocator.allocate(sizeof(auto_aim_interfaces__msg__AimCommand__Sequence), allocator.state);
  if (!array) {
    return NULL;
  }
  bool success = auto_aim_interfaces__msg__AimCommand__Sequence__init(array, size);
  if (!success) {
    allocator.deallocate(array, allocator.state);
    return NULL;
  }
  return array;
}

void
auto_aim_interfaces__msg__AimCommand__Sequence__destroy(auto_aim_interfaces__msg__AimCommand__Sequence * array)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (array) {
    auto_aim_interfaces__msg__AimCommand__Sequence__fini(array);
  }
  allocator.deallocate(array, allocator.state);
}

bool
auto_aim_interfaces__msg__AimCommand__Sequence__are_equal(const auto_aim_interfaces__msg__AimCommand__Sequence * lhs, const auto_aim_interfaces__msg__AimCommand__Sequence * rhs)
{
  if (!lhs || !rhs) {
    return false;
  }
  if (lhs->size != rhs->size) {
    return false;
  }
  for (size_t i = 0; i < lhs->size; ++i) {
    if (!auto_aim_interfaces__msg__AimCommand__are_equal(&(lhs->data[i]), &(rhs->data[i]))) {
      return false;
    }
  }
  return true;
}

bool
auto_aim_interfaces__msg__AimCommand__Sequence__copy(
  const auto_aim_interfaces__msg__AimCommand__Sequence * input,
  auto_aim_interfaces__msg__AimCommand__Sequence * output)
{
  if (!input || !output) {
    return false;
  }
  if (output->capacity < input->size) {
    if (input->size > SIZE_MAX / sizeof(auto_aim_interfaces__msg__AimCommand)) {
      return false;
    }
    const size_t allocation_size =
      input->size * sizeof(auto_aim_interfaces__msg__AimCommand);
    rcutils_allocator_t allocator = rcutils_get_default_allocator();
    auto_aim_interfaces__msg__AimCommand * data =
      (auto_aim_interfaces__msg__AimCommand *)allocator.reallocate(
      output->data, allocation_size, allocator.state);
    if (!data) {
      return false;
    }
    // If reallocation succeeded, memory may or may not have been moved
    // to fulfill the allocation request, invalidating output->data.
    output->data = data;
    for (size_t i = output->capacity; i < input->size; ++i) {
      if (!auto_aim_interfaces__msg__AimCommand__init(&output->data[i])) {
        // If initialization of any new item fails, roll back
        // all previously initialized items. Existing items
        // in output are to be left unmodified.
        for (; i-- > output->capacity; ) {
          auto_aim_interfaces__msg__AimCommand__fini(&output->data[i]);
        }
        return false;
      }
    }
    output->capacity = input->size;
  }
  output->size = input->size;
  for (size_t i = 0; i < input->size; ++i) {
    if (!auto_aim_interfaces__msg__AimCommand__copy(
        &(input->data[i]), &(output->data[i])))
    {
      return false;
    }
  }
  return true;
}
