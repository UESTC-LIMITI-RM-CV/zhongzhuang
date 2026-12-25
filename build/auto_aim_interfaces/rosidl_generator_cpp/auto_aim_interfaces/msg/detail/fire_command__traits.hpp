// generated from rosidl_generator_cpp/resource/idl__traits.hpp.em
// with input from auto_aim_interfaces:msg/FireCommand.idl
// generated code does not contain a copyright notice

// IWYU pragma: private, include "auto_aim_interfaces/msg/fire_command.hpp"


#ifndef AUTO_AIM_INTERFACES__MSG__DETAIL__FIRE_COMMAND__TRAITS_HPP_
#define AUTO_AIM_INTERFACES__MSG__DETAIL__FIRE_COMMAND__TRAITS_HPP_

#include <stdint.h>

#include <sstream>
#include <string>
#include <type_traits>

#include "auto_aim_interfaces/msg/detail/fire_command__struct.hpp"
#include "rosidl_runtime_cpp/traits.hpp"

// Include directives for member types
// Member 'header'
#include "std_msgs/msg/detail/header__traits.hpp"

namespace auto_aim_interfaces
{

namespace msg
{

inline void to_flow_style_yaml(
  const FireCommand & msg,
  std::ostream & out)
{
  out << "{";
  // member: header
  {
    out << "header: ";
    to_flow_style_yaml(msg.header, out);
    out << ", ";
  }

  // member: valid
  {
    out << "valid: ";
    rosidl_generator_traits::value_to_yaml(msg.valid, out);
    out << ", ";
  }

  // member: fire_allowed
  {
    out << "fire_allowed: ";
    rosidl_generator_traits::value_to_yaml(msg.fire_allowed, out);
    out << ", ";
  }

  // member: fire_trigger
  {
    out << "fire_trigger: ";
    rosidl_generator_traits::value_to_yaml(msg.fire_trigger, out);
    out << ", ";
  }

  // member: target_id
  {
    out << "target_id: ";
    rosidl_generator_traits::value_to_yaml(msg.target_id, out);
    out << ", ";
  }

  // member: armor_index
  {
    out << "armor_index: ";
    rosidl_generator_traits::value_to_yaml(msg.armor_index, out);
    out << ", ";
  }

  // member: yaw_error
  {
    out << "yaw_error: ";
    rosidl_generator_traits::value_to_yaml(msg.yaw_error, out);
    out << ", ";
  }

  // member: pitch_error
  {
    out << "pitch_error: ";
    rosidl_generator_traits::value_to_yaml(msg.pitch_error, out);
    out << ", ";
  }

  // member: stable_time
  {
    out << "stable_time: ";
    rosidl_generator_traits::value_to_yaml(msg.stable_time, out);
    out << ", ";
  }

  // member: aim_command_age
  {
    out << "aim_command_age: ";
    rosidl_generator_traits::value_to_yaml(msg.aim_command_age, out);
  }
  out << "}";
}  // NOLINT(readability/fn_size)

inline void to_block_style_yaml(
  const FireCommand & msg,
  std::ostream & out, size_t indentation = 0)
{
  // member: header
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "header:\n";
    to_block_style_yaml(msg.header, out, indentation + 2);
  }

  // member: valid
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "valid: ";
    rosidl_generator_traits::value_to_yaml(msg.valid, out);
    out << "\n";
  }

  // member: fire_allowed
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "fire_allowed: ";
    rosidl_generator_traits::value_to_yaml(msg.fire_allowed, out);
    out << "\n";
  }

  // member: fire_trigger
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "fire_trigger: ";
    rosidl_generator_traits::value_to_yaml(msg.fire_trigger, out);
    out << "\n";
  }

  // member: target_id
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "target_id: ";
    rosidl_generator_traits::value_to_yaml(msg.target_id, out);
    out << "\n";
  }

  // member: armor_index
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "armor_index: ";
    rosidl_generator_traits::value_to_yaml(msg.armor_index, out);
    out << "\n";
  }

  // member: yaw_error
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "yaw_error: ";
    rosidl_generator_traits::value_to_yaml(msg.yaw_error, out);
    out << "\n";
  }

  // member: pitch_error
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "pitch_error: ";
    rosidl_generator_traits::value_to_yaml(msg.pitch_error, out);
    out << "\n";
  }

  // member: stable_time
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "stable_time: ";
    rosidl_generator_traits::value_to_yaml(msg.stable_time, out);
    out << "\n";
  }

  // member: aim_command_age
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "aim_command_age: ";
    rosidl_generator_traits::value_to_yaml(msg.aim_command_age, out);
    out << "\n";
  }
}  // NOLINT(readability/fn_size)

inline std::string to_yaml(const FireCommand & msg, bool use_flow_style = false)
{
  std::ostringstream out;
  if (use_flow_style) {
    to_flow_style_yaml(msg, out);
  } else {
    to_block_style_yaml(msg, out);
  }
  return out.str();
}

}  // namespace msg

}  // namespace auto_aim_interfaces

namespace rosidl_generator_traits
{

[[deprecated("use auto_aim_interfaces::msg::to_block_style_yaml() instead")]]
inline void to_yaml(
  const auto_aim_interfaces::msg::FireCommand & msg,
  std::ostream & out, size_t indentation = 0)
{
  auto_aim_interfaces::msg::to_block_style_yaml(msg, out, indentation);
}

[[deprecated("use auto_aim_interfaces::msg::to_yaml() instead")]]
inline std::string to_yaml(const auto_aim_interfaces::msg::FireCommand & msg)
{
  return auto_aim_interfaces::msg::to_yaml(msg);
}

template<>
inline const char * data_type<auto_aim_interfaces::msg::FireCommand>()
{
  return "auto_aim_interfaces::msg::FireCommand";
}

template<>
inline const char * name<auto_aim_interfaces::msg::FireCommand>()
{
  return "auto_aim_interfaces/msg/FireCommand";
}

template<>
struct has_fixed_size<auto_aim_interfaces::msg::FireCommand>
  : std::integral_constant<bool, false> {};

template<>
struct has_bounded_size<auto_aim_interfaces::msg::FireCommand>
  : std::integral_constant<bool, false> {};

template<>
struct is_message<auto_aim_interfaces::msg::FireCommand>
  : std::true_type {};

}  // namespace rosidl_generator_traits

#endif  // AUTO_AIM_INTERFACES__MSG__DETAIL__FIRE_COMMAND__TRAITS_HPP_
