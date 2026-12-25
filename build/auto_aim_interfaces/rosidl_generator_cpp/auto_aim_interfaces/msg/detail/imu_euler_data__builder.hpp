// generated from rosidl_generator_cpp/resource/idl__builder.hpp.em
// with input from auto_aim_interfaces:msg/ImuEulerData.idl
// generated code does not contain a copyright notice

// IWYU pragma: private, include "auto_aim_interfaces/msg/imu_euler_data.hpp"


#ifndef AUTO_AIM_INTERFACES__MSG__DETAIL__IMU_EULER_DATA__BUILDER_HPP_
#define AUTO_AIM_INTERFACES__MSG__DETAIL__IMU_EULER_DATA__BUILDER_HPP_

#include <algorithm>
#include <utility>

#include "auto_aim_interfaces/msg/detail/imu_euler_data__struct.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


namespace auto_aim_interfaces
{

namespace msg
{

namespace builder
{

class Init_ImuEulerData_linear_acceleration_z
{
public:
  explicit Init_ImuEulerData_linear_acceleration_z(::auto_aim_interfaces::msg::ImuEulerData & msg)
  : msg_(msg)
  {}
  ::auto_aim_interfaces::msg::ImuEulerData linear_acceleration_z(::auto_aim_interfaces::msg::ImuEulerData::_linear_acceleration_z_type arg)
  {
    msg_.linear_acceleration_z = std::move(arg);
    return std::move(msg_);
  }

private:
  ::auto_aim_interfaces::msg::ImuEulerData msg_;
};

class Init_ImuEulerData_linear_acceleration_y
{
public:
  explicit Init_ImuEulerData_linear_acceleration_y(::auto_aim_interfaces::msg::ImuEulerData & msg)
  : msg_(msg)
  {}
  Init_ImuEulerData_linear_acceleration_z linear_acceleration_y(::auto_aim_interfaces::msg::ImuEulerData::_linear_acceleration_y_type arg)
  {
    msg_.linear_acceleration_y = std::move(arg);
    return Init_ImuEulerData_linear_acceleration_z(msg_);
  }

private:
  ::auto_aim_interfaces::msg::ImuEulerData msg_;
};

class Init_ImuEulerData_linear_acceleration_x
{
public:
  explicit Init_ImuEulerData_linear_acceleration_x(::auto_aim_interfaces::msg::ImuEulerData & msg)
  : msg_(msg)
  {}
  Init_ImuEulerData_linear_acceleration_y linear_acceleration_x(::auto_aim_interfaces::msg::ImuEulerData::_linear_acceleration_x_type arg)
  {
    msg_.linear_acceleration_x = std::move(arg);
    return Init_ImuEulerData_linear_acceleration_y(msg_);
  }

private:
  ::auto_aim_interfaces::msg::ImuEulerData msg_;
};

class Init_ImuEulerData_angular_velocity_z
{
public:
  explicit Init_ImuEulerData_angular_velocity_z(::auto_aim_interfaces::msg::ImuEulerData & msg)
  : msg_(msg)
  {}
  Init_ImuEulerData_linear_acceleration_x angular_velocity_z(::auto_aim_interfaces::msg::ImuEulerData::_angular_velocity_z_type arg)
  {
    msg_.angular_velocity_z = std::move(arg);
    return Init_ImuEulerData_linear_acceleration_x(msg_);
  }

private:
  ::auto_aim_interfaces::msg::ImuEulerData msg_;
};

class Init_ImuEulerData_angular_velocity_y
{
public:
  explicit Init_ImuEulerData_angular_velocity_y(::auto_aim_interfaces::msg::ImuEulerData & msg)
  : msg_(msg)
  {}
  Init_ImuEulerData_angular_velocity_z angular_velocity_y(::auto_aim_interfaces::msg::ImuEulerData::_angular_velocity_y_type arg)
  {
    msg_.angular_velocity_y = std::move(arg);
    return Init_ImuEulerData_angular_velocity_z(msg_);
  }

private:
  ::auto_aim_interfaces::msg::ImuEulerData msg_;
};

class Init_ImuEulerData_angular_velocity_x
{
public:
  explicit Init_ImuEulerData_angular_velocity_x(::auto_aim_interfaces::msg::ImuEulerData & msg)
  : msg_(msg)
  {}
  Init_ImuEulerData_angular_velocity_y angular_velocity_x(::auto_aim_interfaces::msg::ImuEulerData::_angular_velocity_x_type arg)
  {
    msg_.angular_velocity_x = std::move(arg);
    return Init_ImuEulerData_angular_velocity_y(msg_);
  }

private:
  ::auto_aim_interfaces::msg::ImuEulerData msg_;
};

class Init_ImuEulerData_yaw
{
public:
  explicit Init_ImuEulerData_yaw(::auto_aim_interfaces::msg::ImuEulerData & msg)
  : msg_(msg)
  {}
  Init_ImuEulerData_angular_velocity_x yaw(::auto_aim_interfaces::msg::ImuEulerData::_yaw_type arg)
  {
    msg_.yaw = std::move(arg);
    return Init_ImuEulerData_angular_velocity_x(msg_);
  }

private:
  ::auto_aim_interfaces::msg::ImuEulerData msg_;
};

class Init_ImuEulerData_pitch
{
public:
  explicit Init_ImuEulerData_pitch(::auto_aim_interfaces::msg::ImuEulerData & msg)
  : msg_(msg)
  {}
  Init_ImuEulerData_yaw pitch(::auto_aim_interfaces::msg::ImuEulerData::_pitch_type arg)
  {
    msg_.pitch = std::move(arg);
    return Init_ImuEulerData_yaw(msg_);
  }

private:
  ::auto_aim_interfaces::msg::ImuEulerData msg_;
};

class Init_ImuEulerData_roll
{
public:
  explicit Init_ImuEulerData_roll(::auto_aim_interfaces::msg::ImuEulerData & msg)
  : msg_(msg)
  {}
  Init_ImuEulerData_pitch roll(::auto_aim_interfaces::msg::ImuEulerData::_roll_type arg)
  {
    msg_.roll = std::move(arg);
    return Init_ImuEulerData_pitch(msg_);
  }

private:
  ::auto_aim_interfaces::msg::ImuEulerData msg_;
};

class Init_ImuEulerData_header
{
public:
  Init_ImuEulerData_header()
  : msg_(::rosidl_runtime_cpp::MessageInitialization::SKIP)
  {}
  Init_ImuEulerData_roll header(::auto_aim_interfaces::msg::ImuEulerData::_header_type arg)
  {
    msg_.header = std::move(arg);
    return Init_ImuEulerData_roll(msg_);
  }

private:
  ::auto_aim_interfaces::msg::ImuEulerData msg_;
};

}  // namespace builder

}  // namespace msg

template<typename MessageType>
auto build();

template<>
inline
auto build<::auto_aim_interfaces::msg::ImuEulerData>()
{
  return auto_aim_interfaces::msg::builder::Init_ImuEulerData_header();
}

}  // namespace auto_aim_interfaces

#endif  // AUTO_AIM_INTERFACES__MSG__DETAIL__IMU_EULER_DATA__BUILDER_HPP_
