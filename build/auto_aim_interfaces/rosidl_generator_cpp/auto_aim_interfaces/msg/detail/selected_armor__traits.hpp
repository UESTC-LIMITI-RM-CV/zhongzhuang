// generated from rosidl_generator_cpp/resource/idl__traits.hpp.em
// with input from auto_aim_interfaces:msg/SelectedArmor.idl
// generated code does not contain a copyright notice

// IWYU pragma: private, include "auto_aim_interfaces/msg/selected_armor.hpp"


#ifndef AUTO_AIM_INTERFACES__MSG__DETAIL__SELECTED_ARMOR__TRAITS_HPP_
#define AUTO_AIM_INTERFACES__MSG__DETAIL__SELECTED_ARMOR__TRAITS_HPP_

#include <stdint.h>

#include <sstream>
#include <string>
#include <type_traits>

#include "auto_aim_interfaces/msg/detail/selected_armor__struct.hpp"
#include "rosidl_runtime_cpp/traits.hpp"

// Include directives for member types
// Member 'header'
#include "std_msgs/msg/detail/header__traits.hpp"
// Member 'pose'
#include "geometry_msgs/msg/detail/pose__traits.hpp"

namespace auto_aim_interfaces
{

namespace msg
{

inline void to_flow_style_yaml(
  const SelectedArmor & msg,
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

  // member: armors_num
  {
    out << "armors_num: ";
    rosidl_generator_traits::value_to_yaml(msg.armors_num, out);
    out << ", ";
  }

  // member: pose
  {
    out << "pose: ";
    to_flow_style_yaml(msg.pose, out);
    out << ", ";
  }

  // member: predicted_yaw
  {
    out << "predicted_yaw: ";
    rosidl_generator_traits::value_to_yaml(msg.predicted_yaw, out);
    out << ", ";
  }

  // member: priority
  {
    out << "priority: ";
    rosidl_generator_traits::value_to_yaml(msg.priority, out);
  }
  out << "}";
}  // NOLINT(readability/fn_size)

inline void to_block_style_yaml(
  const SelectedArmor & msg,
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

  // member: armors_num
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "armors_num: ";
    rosidl_generator_traits::value_to_yaml(msg.armors_num, out);
    out << "\n";
  }

  // member: pose
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "pose:\n";
    to_block_style_yaml(msg.pose, out, indentation + 2);
  }

  // member: predicted_yaw
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "predicted_yaw: ";
    rosidl_generator_traits::value_to_yaml(msg.predicted_yaw, out);
    out << "\n";
  }

  // member: priority
  {
    if (indentation > 0) {
      out << std::string(indentation, ' ');
    }
    out << "priority: ";
    rosidl_generator_traits::value_to_yaml(msg.priority, out);
    out << "\n";
  }
}  // NOLINT(readability/fn_size)

inline std::string to_yaml(const SelectedArmor & msg, bool use_flow_style = false)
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
  const auto_aim_interfaces::msg::SelectedArmor & msg,
  std::ostream & out, size_t indentation = 0)
{
  auto_aim_interfaces::msg::to_block_style_yaml(msg, out, indentation);
}

[[deprecated("use auto_aim_interfaces::msg::to_yaml() instead")]]
inline std::string to_yaml(const auto_aim_interfaces::msg::SelectedArmor & msg)
{
  return auto_aim_interfaces::msg::to_yaml(msg);
}

template<>
inline const char * data_type<auto_aim_interfaces::msg::SelectedArmor>()
{
  return "auto_aim_interfaces::msg::SelectedArmor";
}

template<>
inline const char * name<auto_aim_interfaces::msg::SelectedArmor>()
{
  return "auto_aim_interfaces/msg/SelectedArmor";
}

template<>
struct has_fixed_size<auto_aim_interfaces::msg::SelectedArmor>
  : std::integral_constant<bool, false> {};

template<>
struct has_bounded_size<auto_aim_interfaces::msg::SelectedArmor>
  : std::integral_constant<bool, false> {};

template<>
struct is_message<auto_aim_interfaces::msg::SelectedArmor>
  : std::true_type {};

}  // namespace rosidl_generator_traits

#endif  // AUTO_AIM_INTERFACES__MSG__DETAIL__SELECTED_ARMOR__TRAITS_HPP_
