// generated from rosidl_generator_cpp/resource/idl__builder.hpp.em
// with input from auto_aim_interfaces:msg/Globalangle.idl
// generated code does not contain a copyright notice

// IWYU pragma: private, include "auto_aim_interfaces/msg/globalangle.hpp"


#ifndef AUTO_AIM_INTERFACES__MSG__DETAIL__GLOBALANGLE__BUILDER_HPP_
#define AUTO_AIM_INTERFACES__MSG__DETAIL__GLOBALANGLE__BUILDER_HPP_

#include <algorithm>
#include <utility>

#include "auto_aim_interfaces/msg/detail/globalangle__struct.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


namespace auto_aim_interfaces
{

namespace msg
{

namespace builder
{

class Init_Globalangle_valid
{
public:
  explicit Init_Globalangle_valid(::auto_aim_interfaces::msg::Globalangle & msg)
  : msg_(msg)
  {}
  ::auto_aim_interfaces::msg::Globalangle valid(::auto_aim_interfaces::msg::Globalangle::_valid_type arg)
  {
    msg_.valid = std::move(arg);
    return std::move(msg_);
  }

private:
  ::auto_aim_interfaces::msg::Globalangle msg_;
};

class Init_Globalangle_pitch
{
public:
  explicit Init_Globalangle_pitch(::auto_aim_interfaces::msg::Globalangle & msg)
  : msg_(msg)
  {}
  Init_Globalangle_valid pitch(::auto_aim_interfaces::msg::Globalangle::_pitch_type arg)
  {
    msg_.pitch = std::move(arg);
    return Init_Globalangle_valid(msg_);
  }

private:
  ::auto_aim_interfaces::msg::Globalangle msg_;
};

class Init_Globalangle_yaw
{
public:
  explicit Init_Globalangle_yaw(::auto_aim_interfaces::msg::Globalangle & msg)
  : msg_(msg)
  {}
  Init_Globalangle_pitch yaw(::auto_aim_interfaces::msg::Globalangle::_yaw_type arg)
  {
    msg_.yaw = std::move(arg);
    return Init_Globalangle_pitch(msg_);
  }

private:
  ::auto_aim_interfaces::msg::Globalangle msg_;
};

class Init_Globalangle_header
{
public:
  Init_Globalangle_header()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  Init_Globalangle_yaw header(::auto_aim_interfaces::msg::Globalangle::_header_type arg)
  {
    msg_.header = std::move(arg);
    return Init_Globalangle_yaw(msg_);
  }

private:
  ::auto_aim_interfaces::msg::Globalangle msg_;
};

}  // namespace builder

}  // namespace msg

template<typename MessageType>
auto build();

template<>
inline
auto build<::auto_aim_interfaces::msg::Globalangle>()
{
  return auto_aim_interfaces::msg::builder::Init_Globalangle_header();
}

}  // namespace auto_aim_interfaces

#endif  // AUTO_AIM_INTERFACES__MSG__DETAIL__GLOBALANGLE__BUILDER_HPP_
