// generated from rosidl_generator_c/resource/idl__functions.c.em
// with input from auto_aim_interfaces:msg/ImuEulerData.idl
// generated code does not contain a copyright notice
#include "auto_aim_interfaces/msg/detail/imu_euler_data__functions.h"

#include <assert.h>
#include <stdbool.h>
#include <stdlib.h>
#include <string.h>

#include "rcutils/allocator.h"


// Include directives for member types
// Member `header`
#include "std_msgs/msg/detail/header__functions.h"

bool
auto_aim_interfaces__msg__ImuEulerData__init(auto_aim_interfaces__msg__ImuEulerData * msg)
{
  if (!msg) {
    return false;
  }
  // header
  if (!std_msgs__msg__Header__init(&msg->header)) {
    auto_aim_interfaces__msg__ImuEulerData__fini(msg);
    return false;
  }
  // roll
  // pitch
  // yaw
  // angular_velocity_x
  // angular_velocity_y
  // angular_velocity_z
  // linear_acceleration_x
  // linear_acceleration_y
  // linear_acceleration_z
  return true;
}

void
auto_aim_interfaces__msg__ImuEulerData__fini(auto_aim_interfaces__msg__ImuEulerData * msg)
{
  if (!msg) {
    return;
  }
  // header
  std_msgs__msg__Header__fini(&msg->header);
  // roll
  // pitch
  // yaw
  // angular_velocity_x
  // angular_velocity_y
  // angular_velocity_z
  // linear_acceleration_x
  // linear_acceleration_y
  // linear_acceleration_z
}

bool
auto_aim_interfaces__msg__ImuEulerData__are_equal(const auto_aim_interfaces__msg__ImuEulerData * lhs, const auto_aim_interfaces__msg__ImuEulerData * rhs)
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
  // roll
  if (lhs->roll != rhs->roll) {
    return false;
  }
  // pitch
  if (lhs->pitch != rhs->pitch) {
    return false;
  }
  // yaw
  if (lhs->yaw != rhs->yaw) {
    return false;
  }
  // angular_velocity_x
  if (lhs->angular_velocity_x != rhs->angular_velocity_x) {
    return false;
  }
  // angular_velocity_y
  if (lhs->angular_velocity_y != rhs->angular_velocity_y) {
    return false;
  }
  // angular_velocity_z
  if (lhs->angular_velocity_z != rhs->angular_velocity_z) {
    return false;
  }
  // linear_acceleration_x
  if (lhs->linear_acceleration_x != rhs->linear_acceleration_x) {
    return false;
  }
  // linear_acceleration_y
  if (lhs->linear_acceleration_y != rhs->linear_acceleration_y) {
    return false;
  }
  // linear_acceleration_z
  if (lhs->linear_acceleration_z != rhs->linear_acceleration_z) {
    return false;
  }
  return true;
}

bool
auto_aim_interfaces__msg__ImuEulerData__copy(
  const auto_aim_interfaces__msg__ImuEulerData * input,
  auto_aim_interfaces__msg__ImuEulerData * output)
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
  // roll
  output->roll = input->roll;
  // pitch
  output->pitch = input->pitch;
  // yaw
  output->yaw = input->yaw;
  // angular_velocity_x
  output->angular_velocity_x = input->angular_velocity_x;
  // angular_velocity_y
  output->angular_velocity_y = input->angular_velocity_y;
  // angular_velocity_z
  output->angular_velocity_z = input->angular_velocity_z;
  // linear_acceleration_x
  output->linear_acceleration_x = input->linear_acceleration_x;
  // linear_acceleration_y
  output->linear_acceleration_y = input->linear_acceleration_y;
  // linear_acceleration_z
  output->linear_acceleration_z = input->linear_acceleration_z;
  return true;
}

auto_aim_interfaces__msg__ImuEulerData *
auto_aim_interfaces__msg__ImuEulerData__create(void)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  auto_aim_interfaces__msg__ImuEulerData * msg = (auto_aim_interfaces__msg__ImuEulerData *)allocator.allocate(sizeof(auto_aim_interfaces__msg__ImuEulerData), allocator.state);
  if (!msg) {
    return NULL;
  }
  memset(msg, 0, sizeof(auto_aim_interfaces__msg__ImuEulerData));
  bool success = auto_aim_interfaces__msg__ImuEulerData__init(msg);
  if (!success) {
    allocator.deallocate(msg, allocator.state);
    return NULL;
  }
  return msg;
}

void
auto_aim_interfaces__msg__ImuEulerData__destroy(auto_aim_interfaces__msg__ImuEulerData * msg)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (msg) {
    auto_aim_interfaces__msg__ImuEulerData__fini(msg);
  }
  allocator.deallocate(msg, allocator.state);
}


bool
auto_aim_interfaces__msg__ImuEulerData__Sequence__init(auto_aim_interfaces__msg__ImuEulerData__Sequence * array, size_t size)
{
  if (!array) {
    return false;
  }
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  auto_aim_interfaces__msg__ImuEulerData * data = NULL;

  if (size) {
    if (size > SIZE_MAX / sizeof(auto_aim_interfaces__msg__ImuEulerData)) {
      return false;
    }
    data = (auto_aim_interfaces__msg__ImuEulerData *)allocator.zero_allocate(size, sizeof(auto_aim_interfaces__msg__ImuEulerData), allocator.state);
    if (!data) {
      return false;
    }
    // initialize all array elements
    size_t i;
    for (i = 0; i < size; ++i) {
      bool success = auto_aim_interfaces__msg__ImuEulerData__init(&data[i]);
      if (!success) {
        break;
      }
    }
    if (i < size) {
      // if initialization failed finalize the already initialized array elements
      for (; i > 0; --i) {
        auto_aim_interfaces__msg__ImuEulerData__fini(&data[i - 1]);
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
auto_aim_interfaces__msg__ImuEulerData__Sequence__fini(auto_aim_interfaces__msg__ImuEulerData__Sequence * array)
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
      auto_aim_interfaces__msg__ImuEulerData__fini(&array->data[i]);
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

auto_aim_interfaces__msg__ImuEulerData__Sequence *
auto_aim_interfaces__msg__ImuEulerData__Sequence__create(size_t size)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  auto_aim_interfaces__msg__ImuEulerData__Sequence * array = (auto_aim_interfaces__msg__ImuEulerData__Sequence *)allocator.allocate(sizeof(auto_aim_interfaces__msg__ImuEulerData__Sequence), allocator.state);
  if (!array) {
    return NULL;
  }
  bool success = auto_aim_interfaces__msg__ImuEulerData__Sequence__init(array, size);
  if (!success) {
    allocator.deallocate(array, allocator.state);
    return NULL;
  }
  return array;
}

void
auto_aim_interfaces__msg__ImuEulerData__Sequence__destroy(auto_aim_interfaces__msg__ImuEulerData__Sequence * array)
{
  rcutils_allocator_t allocator = rcutils_get_default_allocator();
  if (array) {
    auto_aim_interfaces__msg__ImuEulerData__Sequence__fini(array);
  }
  allocator.deallocate(array, allocator.state);
}

bool
auto_aim_interfaces__msg__ImuEulerData__Sequence__are_equal(const auto_aim_interfaces__msg__ImuEulerData__Sequence * lhs, const auto_aim_interfaces__msg__ImuEulerData__Sequence * rhs)
{
  if (!lhs || !rhs) {
    return false;
  }
  if (lhs->size != rhs->size) {
    return false;
  }
  for (size_t i = 0; i < lhs->size; ++i) {
    if (!auto_aim_interfaces__msg__ImuEulerData__are_equal(&(lhs->data[i]), &(rhs->data[i]))) {
      return false;
    }
  }
  return true;
}

bool
auto_aim_interfaces__msg__ImuEulerData__Sequence__copy(
  const auto_aim_interfaces__msg__ImuEulerData__Sequence * input,
  auto_aim_interfaces__msg__ImuEulerData__Sequence * output)
{
  if (!input || !output) {
    return false;
  }
  if (output->capacity < input->size) {
    if (input->size > SIZE_MAX / sizeof(auto_aim_interfaces__msg__ImuEulerData)) {
      return false;
    }
    const size_t allocation_size =
      input->size * sizeof(auto_aim_interfaces__msg__ImuEulerData);
    rcutils_allocator_t allocator = rcutils_get_default_allocator();
    auto_aim_interfaces__msg__ImuEulerData * data =
      (auto_aim_interfaces__msg__ImuEulerData *)allocator.reallocate(
      output->data, allocation_size, allocator.state);
    if (!data) {
      return false;
    }
    // If reallocation succeeded, memory may or may not have been moved
    // to fulfill the allocation request, invalidating output->data.
    output->data = data;
    for (size_t i = output->capacity; i < input->size; ++i) {
      if (!auto_aim_interfaces__msg__ImuEulerData__init(&output->data[i])) {
        // If initialization of any new item fails, roll back
        // all previously initialized items. Existing items
        // in output are to be left unmodified.
        for (; i-- > output->capacity; ) {
          auto_aim_interfaces__msg__ImuEulerData__fini(&output->data[i]);
        }
        return false;
      }
    }
    output->capacity = input->size;
  }
  output->size = input->size;
  for (size_t i = 0; i < input->size; ++i) {
    if (!auto_aim_interfaces__msg__ImuEulerData__copy(
        &(input->data[i]), &(output->data[i])))
    {
      return false;
    }
  }
  return true;
}
