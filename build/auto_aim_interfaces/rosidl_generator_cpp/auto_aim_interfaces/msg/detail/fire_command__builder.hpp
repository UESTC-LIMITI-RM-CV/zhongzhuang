// generated from rosidl_generator_cpp/resource/idl__builder.hpp.em
// with input from auto_aim_interfaces:msg/FireCommand.idl
// generated code does not contain a copyright notice

// IWYU pragma: private, include "auto_aim_interfaces/msg/fire_command.hpp"


#ifndef AUTO_AIM_INTERFACES__MSG__DETAIL__FIRE_COMMAND__BUILDER_HPP_
#define AUTO_AIM_INTERFACES__MSG__DETAIL__FIRE_COMMAND__BUILDER_HPP_

#include <algorithm>
#include <utility>

#include "auto_aim_interfaces/msg/detail/fire_command__struct.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


namespace auto_aim_interfaces
{

namespace msg
{

namespace builder
{

class Init_FireCommand_aim_command_age
{
public:
  explicit Init_FireCommand_aim_command_age(::auto_aim_interfaces::msg::FireCommand & msg)
  : msg_(msg)
  {}
  ::auto_aim_interfaces::msg::FireCommand aim_command_age(::auto_aim_interfaces::msg::FireCommand::_aim_command_age_type arg)
  {
    msg_.aim_command_age = std::move(arg);
    return std::move(msg_);
  }

private:
  ::auto_aim_interfaces::msg::FireCommand msg_;
};

class Init_FireCommand_stable_time
{
public:
  explicit Init_FireCommand_stable_time(::auto_aim_interfaces::msg::FireCommand & msg)
  : msg_(msg)
  {}
  Init_FireCommand_aim_command_age stable_time(::auto_aim_interfaces::msg::FireCommand::_stable_time_type arg)
  {
    msg_.stable_time = std::move(arg);
    return Init_FireCommand_aim_command_age(msg_);
  }

private:
  ::auto_aim_interfaces::msg::FireCommand msg_;
};

class Init_FireCommand_pitch_error
{
public:
  explicit Init_FireCommand_pitch_error(::auto_aim_interfaces::msg::FireCommand & msg)
  : msg_(msg)
  {}
  Init_FireCommand_stable_time pitch_error(::auto_aim_interfaces::msg::FireCommand::_pitch_error_type arg)
  {
    msg_.pitch_error = std::move(arg);
    return Init_FireCommand_stable_time(msg_);
  }

private:
  ::auto_aim_interfaces::msg::FireCommand msg_;
};

class Init_FireCommand_yaw_error
{
public:
  explicit Init_FireCommand_yaw_error(::auto_aim_interfaces::msg::FireCommand & msg)
  : msg_(msg)
  {}
  Init_FireCommand_pitch_error yaw_error(::auto_aim_interfaces::msg::FireCommand::_yaw_error_type arg)
  {
    msg_.yaw_error = std::move(arg);
    return Init_FireCommand_pitch_error(msg_);
  }

private:
  ::auto_aim_interfaces::msg::FireCommand msg_;
};

class Init_FireCommand_armor_index
{
public:
  explicit Init_FireCommand_armor_index(::auto_aim_interfaces::msg::FireCommand & msg)
  : msg_(msg)
  {}
  Init_FireCommand_yaw_error armor_index(::auto_aim_interfaces::msg::FireCommand::_armor_index_type arg)
  {
    msg_.armor_index = std::move(arg);
    return Init_FireCommand_yaw_error(msg_);
  }

private:
  ::auto_aim_interfaces::msg::FireCommand msg_;
};

class Init_FireCommand_target_id
{
public:
  explicit Init_FireCommand_target_id(::auto_aim_interfaces::msg::FireCommand & msg)
  : msg_(msg)
  {}
  Init_FireCommand_armor_index target_id(::auto_aim_interfaces::msg::FireCommand::_target_id_type arg)
  {
    msg_.target_id = std::move(arg);
    return Init_FireCommand_armor_index(msg_);
  }

private:
  ::auto_aim_interfaces::msg::FireCommand msg_;
};

class Init_FireCommand_fire_trigger
{
public:
  explicit Init_FireCommand_fire_trigger(::auto_aim_interfaces::msg::FireCommand & msg)
  : msg_(msg)
  {}
  Init_FireCommand_target_id fire_trigger(::auto_aim_interfaces::msg::FireCommand::_fire_trigger_type arg)
  {
    msg_.fire_trigger = std::move(arg);
    return Init_FireCommand_target_id(msg_);
  }

private:
  ::auto_aim_interfaces::msg::FireCommand msg_;
};

class Init_FireCommand_fire_allowed
{
public:
  explicit Init_FireCommand_fire_allowed(::auto_aim_interfaces::msg::FireCommand & msg)
  : msg_(msg)
  {}
  Init_FireCommand_fire_trigger fire_allowed(::auto_aim_interfaces::msg::FireCommand::_fire_allowed_type arg)
  {
    msg_.fire_allowed = std::move(arg);
    return Init_FireCommand_fire_trigger(msg_);
  }

private:
  ::auto_aim_interfaces::msg::FireCommand msg_;
};

class Init_FireCommand_valid
{
public:
  explicit Init_FireCommand_valid(::auto_aim_interfaces::msg::FireCommand & msg)
  : msg_(msg)
  {}
  Init_FireCommand_fire_allowed valid(::auto_aim_interfaces::msg::FireCommand::_valid_type arg)
  {
    msg_.valid = std::move(arg);
    return Init_FireCommand_fire_allowed(msg_);
  }

private:
  ::auto_aim_interfaces::msg::FireCommand msg_;
};

class Init_FireCommand_header
{
public:
  Init_FireCommand_header()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  Init_FireCommand_valid header(::auto_aim_interfaces::msg::FireCommand::_header_type arg)
  {
    msg_.header = std::move(arg);
    return Init_FireCommand_valid(msg_);
  }

private:
  ::auto_aim_interfaces::msg::FireCommand msg_;
};

}  // namespace builder

}  // namespace msg

template<typename MessageType>
auto build();

template<>
inline
auto build<::auto_aim_interfaces::msg::FireCommand>()
{
  return auto_aim_interfaces::msg::builder::Init_FireCommand_header();
}

}  // namespace auto_aim_interfaces

#endif  // AUTO_AIM_INTERFACES__MSG__DETAIL__FIRE_COMMAND__BUILDER_HPP_
