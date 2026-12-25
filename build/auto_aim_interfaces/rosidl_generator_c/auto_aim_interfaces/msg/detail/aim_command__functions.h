// generated from rosidl_generator_c/resource/idl__functions.h.em
// with input from auto_aim_interfaces:msg/AimCommand.idl
// generated code does not contain a copyright notice

// IWYU pragma: private, include "auto_aim_interfaces/msg/aim_command.h"


#ifndef AUTO_AIM_INTERFACES__MSG__DETAIL__AIM_COMMAND__FUNCTIONS_H_
#define AUTO_AIM_INTERFACES__MSG__DETAIL__AIM_COMMAND__FUNCTIONS_H_

#ifdef __cplusplus
extern "C"
{
#endif

#include <stdbool.h>
#include <stdlib.h>

#include "rosidl_runtime_c/action_type_support_struct.h"
#include "rosidl_runtime_c/message_type_support_struct.h"
#include "rosidl_runtime_c/service_type_support_struct.h"
#include "rosidl_runtime_c/type_description/type_description__struct.h"
#include "rosidl_runtime_c/type_description/type_source__struct.h"
#include "rosidl_runtime_c/type_hash.h"
#include "rosidl_runtime_c/visibility_control.h"
#include "auto_aim_interfaces/msg/rosidl_generator_c__visibility_control.h"

#include "auto_aim_interfaces/msg/detail/aim_command__struct.h"

/// Initialize msg/AimCommand message.
/**
 * If the init function is called twice for the same message without
 * calling fini inbetween previously allocated memory will be leaked.
 * \param[in,out] msg The previously allocated message pointer.
 * Fields without a default value will not be initialized by this function.
 * You might want to call memset(msg, 0, sizeof(
 * auto_aim_interfaces__msg__AimCommand
 * )) before or use
 * auto_aim_interfaces__msg__AimCommand__create()
 * to allocate and initialize the message.
 * \return true if initialization was successful, otherwise false
 */
ROSIDL_GENERATOR_C_PUBLIC_auto_aim_interfaces
bool
auto_aim_interfaces__msg__AimCommand__init(auto_aim_interfaces__msg__AimCommand * msg);

/// Finalize msg/AimCommand message.
/**
 * \param[in,out] msg The allocated message pointer.
 */
ROSIDL_GENERATOR_C_PUBLIC_auto_aim_interfaces
void
auto_aim_interfaces__msg__AimCommand__fini(auto_aim_interfaces__msg__AimCommand * msg);

/// Create msg/AimCommand message.
/**
 * It allocates the memory for the message, sets the memory to zero, and
 * calls
 * auto_aim_interfaces__msg__AimCommand__init().
 * \return The pointer to the initialized message if successful,
 * otherwise NULL
 */
ROSIDL_GENERATOR_C_PUBLIC_auto_aim_interfaces
auto_aim_interfaces__msg__AimCommand *
auto_aim_interfaces__msg__AimCommand__create(void);

/// Destroy msg/AimCommand message.
/**
 * It calls
 * auto_aim_interfaces__msg__AimCommand__fini()
 * and frees the memory of the message.
 * \param[in,out] msg The allocated message pointer.
 */
ROSIDL_GENERATOR_C_PUBLIC_auto_aim_interfaces
void
auto_aim_interfaces__msg__AimCommand__destroy(auto_aim_interfaces__msg__AimCommand * msg);

/// Check for msg/AimCommand message equality.
/**
 * \param[in] lhs The message on the left hand size of the equality operator.
 * \param[in] rhs The message on the right hand size of the equality operator.
 * \return true if messages are equal, otherwise false.
 */
ROSIDL_GENERATOR_C_PUBLIC_auto_aim_interfaces
bool
auto_aim_interfaces__msg__AimCommand__are_equal(const auto_aim_interfaces__msg__AimCommand * lhs, const auto_aim_interfaces__msg__AimCommand * rhs);

/// Copy a msg/AimCommand message.
/**
 * This functions performs a deep copy, as opposed to the shallow copy that
 * plain assignment yields.
 *
 * \param[in] input The source message pointer.
 * \param[out] output The target message pointer, which must
 *   have been initialized before calling this function.
 * \return true if successful, or false if either pointer is null
 *   or memory allocation fails.
 */
ROSIDL_GENERATOR_C_PUBLIC_auto_aim_interfaces
bool
auto_aim_interfaces__msg__AimCommand__copy(
  const auto_aim_interfaces__msg__AimCommand * input,
  auto_aim_interfaces__msg__AimCommand * output);

/// Retrieve pointer to the hash of the description of this type.
ROSIDL_GENERATOR_C_PUBLIC_auto_aim_interfaces
const rosidl_type_hash_t *
auto_aim_interfaces__msg__AimCommand__get_type_hash(
  const rosidl_message_type_support_t * type_support);

/// Retrieve pointer to the description of this type.
ROSIDL_GENERATOR_C_PUBLIC_auto_aim_interfaces
const rosidl_runtime_c__type_description__TypeDescription *
auto_aim_interfaces__msg__AimCommand__get_type_description(
  const rosidl_message_type_support_t * type_support);

/// Retrieve pointer to the single raw source text that defined this type.
ROSIDL_GENERATOR_C_PUBLIC_auto_aim_interfaces
const rosidl_runtime_c__type_description__TypeSource *
auto_aim_interfaces__msg__AimCommand__get_individual_type_description_source(
  const rosidl_message_type_support_t * type_support);

/// Retrieve pointer to the recursive raw sources that defined the description of this type.
ROSIDL_GENERATOR_C_PUBLIC_auto_aim_interfaces
const rosidl_runtime_c__type_description__TypeSource__Sequence *
auto_aim_interfaces__msg__AimCommand__get_type_description_sources(
  const rosidl_message_type_support_t * type_support);

/// Initialize array of msg/AimCommand messages.
/**
 * It allocates the memory for the number of elements and calls
 * auto_aim_interfaces__msg__AimCommand__init()
 * for each element of the array.
 * \param[in,out] array The allocated array pointer.
 * \param[in] size The size / capacity of the array.
 * \return true if initialization was successful, otherwise false
 * If the array pointer is valid and the size is zero it is guaranteed
 # to return true.
 */
ROSIDL_GENERATOR_C_PUBLIC_auto_aim_interfaces
bool
auto_aim_interfaces__msg__AimCommand__Sequence__init(auto_aim_interfaces__msg__AimCommand__Sequence * array, size_t size);

/// Finalize array of msg/AimCommand messages.
/**
 * It calls
 * auto_aim_interfaces__msg__AimCommand__fini()
 * for each element of the array and frees the memory for the number of
 * elements.
 * \param[in,out] array The initialized array pointer.
 */
ROSIDL_GENERATOR_C_PUBLIC_auto_aim_interfaces
void
auto_aim_interfaces__msg__AimCommand__Sequence__fini(auto_aim_interfaces__msg__AimCommand__Sequence * array);

/// Create array of msg/AimCommand messages.
/**
 * It allocates the memory for the array and calls
 * auto_aim_interfaces__msg__AimCommand__Sequence__init().
 * \param[in] size The size / capacity of the array.
 * \return The pointer to the initialized array if successful, otherwise NULL
 */
ROSIDL_GENERATOR_C_PUBLIC_auto_aim_interfaces
auto_aim_interfaces__msg__AimCommand__Sequence *
auto_aim_interfaces__msg__AimCommand__Sequence__create(size_t size);

/// Destroy array of msg/AimCommand messages.
/**
 * It calls
 * auto_aim_interfaces__msg__AimCommand__Sequence__fini()
 * on the array,
 * and frees the memory of the array.
 * \param[in,out] array The initialized array pointer.
 */
ROSIDL_GENERATOR_C_PUBLIC_auto_aim_interfaces
void
auto_aim_interfaces__msg__AimCommand__Sequence__destroy(auto_aim_interfaces__msg__AimCommand__Sequence * array);

/// Check for msg/AimCommand message array equality.
/**
 * \param[in] lhs The message array on the left hand size of the equality operator.
 * \param[in] rhs The message array on the right hand size of the equality operator.
 * \return true if message arrays are equal in size and content, otherwise false.
 */
ROSIDL_GENERATOR_C_PUBLIC_auto_aim_interfaces
bool
auto_aim_interfaces__msg__AimCommand__Sequence__are_equal(const auto_aim_interfaces__msg__AimCommand__Sequence * lhs, const auto_aim_interfaces__msg__AimCommand__Sequence * rhs);

/// Copy an array of msg/AimCommand messages.
/**
 * This functions performs a deep copy, as opposed to the shallow copy that
 * plain assignment yields.
 *
 * \param[in] input The source array pointer.
 * \param[out] output The target array pointer, which must
 *   have been initialized before calling this function.
 * \return true if successful, or false if either pointer
 *   is null or memory allocation fails.
 */
ROSIDL_GENERATOR_C_PUBLIC_auto_aim_interfaces
bool
auto_aim_interfaces__msg__AimCommand__Sequence__copy(
  const auto_aim_interfaces__msg__AimCommand__Sequence * input,
  auto_aim_interfaces__msg__AimCommand__Sequence * output);

#ifdef __cplusplus
}
#endif

#endif  // AUTO_AIM_INTERFACES__MSG__DETAIL__AIM_COMMAND__FUNCTIONS_H_
