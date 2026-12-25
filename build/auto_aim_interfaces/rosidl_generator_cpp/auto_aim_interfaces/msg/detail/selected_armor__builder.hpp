// generated from rosidl_generator_cpp/resource/idl__builder.hpp.em
// with input from auto_aim_interfaces:msg/SelectedArmor.idl
// generated code does not contain a copyright notice

// IWYU pragma: private, include "auto_aim_interfaces/msg/selected_armor.hpp"


#ifndef AUTO_AIM_INTERFACES__MSG__DETAIL__SELECTED_ARMOR__BUILDER_HPP_
#define AUTO_AIM_INTERFACES__MSG__DETAIL__SELECTED_ARMOR__BUILDER_HPP_

#include <algorithm>
#include <utility>

#include "auto_aim_interfaces/msg/detail/selected_armor__struct.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


namespace auto_aim_interfaces
{

namespace msg
{

namespace builder
{

class Init_SelectedArmor_priority
{
public:
  explicit Init_SelectedArmor_priority(::auto_aim_interfaces::msg::SelectedArmor & msg)
  : msg_(msg)
  {}
  ::auto_aim_interfaces::msg::SelectedArmor priority(::auto_aim_interfaces::msg::SelectedArmor::_priority_type arg)
  {
    msg_.priority = std::move(arg);
    return std::move(msg_);
  }

private:
  ::auto_aim_interfaces::msg::SelectedArmor msg_;
};

class Init_SelectedArmor_predicted_yaw
{
public:
  explicit Init_SelectedArmor_predicted_yaw(::auto_aim_interfaces::msg::SelectedArmor & msg)
  : msg_(msg)
  {}
  Init_SelectedArmor_priority predicted_yaw(::auto_aim_interfaces::msg::SelectedArmor::_predicted_yaw_type arg)
  {
    msg_.predicted_yaw = std::move(arg);
    return Init_SelectedArmor_priority(msg_);
  }

private:
  ::auto_aim_interfaces::msg::SelectedArmor msg_;
};

class Init_SelectedArmor_pose
{
public:
  explicit Init_SelectedArmor_pose(::auto_aim_interfaces::msg::SelectedArmor & msg)
  : msg_(msg)
  {}
  Init_SelectedArmor_predicted_yaw pose(::auto_aim_interfaces::msg::SelectedArmor::_pose_type arg)
  {
    msg_.pose = std::move(arg);
    return Init_SelectedArmor_predicted_yaw(msg_);
  }

private:
  ::auto_aim_interfaces::msg::SelectedArmor msg_;
};

class Init_SelectedArmor_armors_num
{
public:
  explicit Init_SelectedArmor_armors_num(::auto_aim_interfaces::msg::SelectedArmor & msg)
  : msg_(msg)
  {}
  Init_SelectedArmor_pose armors_num(::auto_aim_interfaces::msg::SelectedArmor::_armors_num_type arg)
  {
    msg_.armors_num = std::move(arg);
    return Init_SelectedArmor_pose(msg_);
  }

private:
  ::auto_aim_interfaces::msg::SelectedArmor msg_;
};

class Init_SelectedArmor_armor_index
{
public:
  explicit Init_SelectedArmor_armor_index(::auto_aim_interfaces::msg::SelectedArmor & msg)
  : msg_(msg)
  {}
  Init_SelectedArmor_armors_num armor_index(::auto_aim_interfaces::msg::SelectedArmor::_armor_index_type arg)
  {
    msg_.armor_index = std::move(arg);
    return Init_SelectedArmor_armors_num(msg_);
  }

private:
  ::auto_aim_interfaces::msg::SelectedArmor msg_;
};

class Init_SelectedArmor_target_id
{
public:
  explicit Init_SelectedArmor_target_id(::auto_aim_interfaces::msg::SelectedArmor & msg)
  : msg_(msg)
  {}
  Init_SelectedArmor_armor_index target_id(::auto_aim_interfaces::msg::SelectedArmor::_target_id_type arg)
  {
    msg_.target_id = std::move(arg);
    return Init_SelectedArmor_armor_index(msg_);
  }

private:
  ::auto_aim_interfaces::msg::SelectedArmor msg_;
};

class Init_SelectedArmor_valid
{
public:
  explicit Init_SelectedArmor_valid(::auto_aim_interfaces::msg::SelectedArmor & msg)
  : msg_(msg)
  {}
  Init_SelectedArmor_target_id valid(::auto_aim_interfaces::msg::SelectedArmor::_valid_type arg)
  {
    msg_.valid = std::move(arg);
    return Init_SelectedArmor_target_id(msg_);
  }

private:
  ::auto_aim_interfaces::msg::SelectedArmor msg_;
};

class Init_SelectedArmor_header
{
public:
  Init_SelectedArmor_header()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  Init_SelectedArmor_valid header(::auto_aim_interfaces::msg::SelectedArmor::_header_type arg)
  {
    msg_.header = std::move(arg);
    return Init_SelectedArmor_valid(msg_);
  }

private:
  ::auto_aim_interfaces::msg::SelectedArmor msg_;
};

}  // namespace builder

}  // namespace msg

template<typename MessageType>
auto build();

template<>
inline
auto build<::auto_aim_interfaces::msg::SelectedArmor>()
{
  return auto_aim_interfaces::msg::builder::Init_SelectedArmor_header();
}

}  // namespace auto_aim_interfaces

#endif  // AUTO_AIM_INTERFACES__MSG__DETAIL__SELECTED_ARMOR__BUILDER_HPP_
