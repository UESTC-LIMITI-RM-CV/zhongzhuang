// generated from rosidl_generator_cpp/resource/idl__builder.hpp.em
// with input from auto_aim_interfaces:msg/AimCommand.idl
// generated code does not contain a copyright notice

// IWYU pragma: private, include "auto_aim_interfaces/msg/aim_command.hpp"


#ifndef AUTO_AIM_INTERFACES__MSG__DETAIL__AIM_COMMAND__BUILDER_HPP_
#define AUTO_AIM_INTERFACES__MSG__DETAIL__AIM_COMMAND__BUILDER_HPP_

#include <algorithm>
#include <utility>

#include "auto_aim_interfaces/msg/detail/aim_command__struct.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


namespace auto_aim_interfaces
{

namespace msg
{

namespace builder
{

class Init_AimCommand_bullet_speed
{
public:
  explicit Init_AimCommand_bullet_speed(::auto_aim_interfaces::msg::AimCommand & msg)
  : msg_(msg)
  {}
  ::auto_aim_interfaces::msg::AimCommand bullet_speed(::auto_aim_interfaces::msg::AimCommand::_bullet_speed_type arg)
  {
    msg_.bullet_speed = std::move(arg);
    return std::move(msg_);
  }

private:
  ::auto_aim_interfaces::msg::AimCommand msg_;
};

class Init_AimCommand_flight_time
{
public:
  explicit Init_AimCommand_flight_time(::auto_aim_interfaces::msg::AimCommand & msg)
  : msg_(msg)
  {}
  Init_AimCommand_bullet_speed flight_time(::auto_aim_interfaces::msg::AimCommand::_flight_time_type arg)
  {
    msg_.flight_time = std::move(arg);
    return Init_AimCommand_bullet_speed(msg_);
  }

private:
  ::auto_aim_interfaces::msg::AimCommand msg_;
};

class Init_AimCommand_distance
{
public:
  explicit Init_AimCommand_distance(::auto_aim_interfaces::msg::AimCommand & msg)
  : msg_(msg)
  {}
  Init_AimCommand_flight_time distance(::auto_aim_interfaces::msg::AimCommand::_distance_type arg)
  {
    msg_.distance = std::move(arg);
    return Init_AimCommand_flight_time(msg_);
  }

private:
  ::auto_aim_interfaces::msg::AimCommand msg_;
};

class Init_AimCommand_pitch
{
public:
  explicit Init_AimCommand_pitch(::auto_aim_interfaces::msg::AimCommand & msg)
  : msg_(msg)
  {}
  Init_AimCommand_distance pitch(::auto_aim_interfaces::msg::AimCommand::_pitch_type arg)
  {
    msg_.pitch = std::move(arg);
    return Init_AimCommand_distance(msg_);
  }

private:
  ::auto_aim_interfaces::msg::AimCommand msg_;
};

class Init_AimCommand_yaw
{
public:
  explicit Init_AimCommand_yaw(::auto_aim_interfaces::msg::AimCommand & msg)
  : msg_(msg)
  {}
  Init_AimCommand_pitch yaw(::auto_aim_interfaces::msg::AimCommand::_yaw_type arg)
  {
    msg_.yaw = std::move(arg);
    return Init_AimCommand_pitch(msg_);
  }

private:
  ::auto_aim_interfaces::msg::AimCommand msg_;
};

class Init_AimCommand_predicted_position
{
public:
  explicit Init_AimCommand_predicted_position(::auto_aim_interfaces::msg::AimCommand & msg)
  : msg_(msg)
  {}
  Init_AimCommand_yaw predicted_position(::auto_aim_interfaces::msg::AimCommand::_predicted_position_type arg)
  {
    msg_.predicted_position = std::move(arg);
    return Init_AimCommand_yaw(msg_);
  }

private:
  ::auto_aim_interfaces::msg::AimCommand msg_;
};

class Init_AimCommand_armor_index
{
public:
  explicit Init_AimCommand_armor_index(::auto_aim_interfaces::msg::AimCommand & msg)
  : msg_(msg)
  {}
  Init_AimCommand_predicted_position armor_index(::auto_aim_interfaces::msg::AimCommand::_armor_index_type arg)
  {
    msg_.armor_index = std::move(arg);
    return Init_AimCommand_predicted_position(msg_);
  }

private:
  ::auto_aim_interfaces::msg::AimCommand msg_;
};

class Init_AimCommand_target_id
{
public:
  explicit Init_AimCommand_target_id(::auto_aim_interfaces::msg::AimCommand & msg)
  : msg_(msg)
  {}
  Init_AimCommand_armor_index target_id(::auto_aim_interfaces::msg::AimCommand::_target_id_type arg)
  {
    msg_.target_id = std::move(arg);
    return Init_AimCommand_armor_index(msg_);
  }

private:
  ::auto_aim_interfaces::msg::AimCommand msg_;
};

class Init_AimCommand_valid
{
public:
  explicit Init_AimCommand_valid(::auto_aim_interfaces::msg::AimCommand & msg)
  : msg_(msg)
  {}
  Init_AimCommand_target_id valid(::auto_aim_interfaces::msg::AimCommand::_valid_type arg)
  {
    msg_.valid = std::move(arg);
    return Init_AimCommand_target_id(msg_);
  }

private:
  ::auto_aim_interfaces::msg::AimCommand msg_;
};

class Init_AimCommand_header
{
public:
  Init_AimCommand_header()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  Init_AimCommand_valid header(::auto_aim_interfaces::msg::AimCommand::_header_type arg)
  {
    msg_.header = std::move(arg);
    return Init_AimCommand_valid(msg_);
  }

private:
  ::auto_aim_interfaces::msg::AimCommand msg_;
};

}  // namespace builder

}  // namespace msg

template<typename MessageType>
auto build();

template<>
inline
auto build<::auto_aim_interfaces::msg::AimCommand>()
{
  return auto_aim_interfaces::msg::builder::Init_AimCommand_header();
}

}  // namespace auto_aim_interfaces

#endif  // AUTO_AIM_INTERFACES__MSG__DETAIL__AIM_COMMAND__BUILDER_HPP_
