// generated from rosidl_generator_cpp/resource/idl__struct.hpp.em
// with input from auto_aim_interfaces:msg/ImuEulerData.idl
// generated code does not contain a copyright notice

// IWYU pragma: private, include "auto_aim_interfaces/msg/imu_euler_data.hpp"


#ifndef AUTO_AIM_INTERFACES__MSG__DETAIL__IMU_EULER_DATA__STRUCT_HPP_
#define AUTO_AIM_INTERFACES__MSG__DETAIL__IMU_EULER_DATA__STRUCT_HPP_

#include <algorithm>
#include <array>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "rosidl_runtime_cpp/bounded_vector.hpp"
#include "rosidl_runtime_cpp/message_initialization.hpp"


// Include directives for member types
// Member 'header'
#include "std_msgs/msg/detail/header__struct.hpp"

#ifndef _WIN32
# define DEPRECATED__auto_aim_interfaces__msg__ImuEulerData __attribute__((deprecated))
#else
# define DEPRECATED__auto_aim_interfaces__msg__ImuEulerData __declspec(deprecated)
#endif

namespace auto_aim_interfaces
{

namespace msg
{

// message struct
template<class ContainerAllocator>
struct ImuEulerData_
{
  using Type = ImuEulerData_<ContainerAllocator>;

  explicit ImuEulerData_(rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  : header(_init)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->roll = 0.0f;
      this->pitch = 0.0f;
      this->yaw = 0.0f;
      this->angular_velocity_x = 0.0f;
      this->angular_velocity_y = 0.0f;
      this->angular_velocity_z = 0.0f;
      this->linear_acceleration_x = 0.0f;
      this->linear_acceleration_y = 0.0f;
      this->linear_acceleration_z = 0.0f;
    }
  }

  explicit ImuEulerData_(const ContainerAllocator & _alloc, rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  : header(_alloc, _init)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->roll = 0.0f;
      this->pitch = 0.0f;
      this->yaw = 0.0f;
      this->angular_velocity_x = 0.0f;
      this->angular_velocity_y = 0.0f;
      this->angular_velocity_z = 0.0f;
      this->linear_acceleration_x = 0.0f;
      this->linear_acceleration_y = 0.0f;
      this->linear_acceleration_z = 0.0f;
    }
  }

  // field types and members
  using _header_type =
    std_msgs::msg::Header_<ContainerAllocator>;
  _header_type header;
  using _roll_type =
    float;
  _roll_type roll;
  using _pitch_type =
    float;
  _pitch_type pitch;
  using _yaw_type =
    float;
  _yaw_type yaw;
  using _angular_velocity_x_type =
    float;
  _angular_velocity_x_type angular_velocity_x;
  using _angular_velocity_y_type =
    float;
  _angular_velocity_y_type angular_velocity_y;
  using _angular_velocity_z_type =
    float;
  _angular_velocity_z_type angular_velocity_z;
  using _linear_acceleration_x_type =
    float;
  _linear_acceleration_x_type linear_acceleration_x;
  using _linear_acceleration_y_type =
    float;
  _linear_acceleration_y_type linear_acceleration_y;
  using _linear_acceleration_z_type =
    float;
  _linear_acceleration_z_type linear_acceleration_z;

  // setters for named parameter idiom
  Type & set__header(
    const std_msgs::msg::Header_<ContainerAllocator> & _arg)
  {
    this->header = _arg;
    return *this;
  }
  Type & set__roll(
    const float & _arg)
  {
    this->roll = _arg;
    return *this;
  }
  Type & set__pitch(
    const float & _arg)
  {
    this->pitch = _arg;
    return *this;
  }
  Type & set__yaw(
    const float & _arg)
  {
    this->yaw = _arg;
    return *this;
  }
  Type & set__angular_velocity_x(
    const float & _arg)
  {
    this->angular_velocity_x = _arg;
    return *this;
  }
  Type & set__angular_velocity_y(
    const float & _arg)
  {
    this->angular_velocity_y = _arg;
    return *this;
  }
  Type & set__angular_velocity_z(
    const float & _arg)
  {
    this->angular_velocity_z = _arg;
    return *this;
  }
  Type & set__linear_acceleration_x(
    const float & _arg)
  {
    this->linear_acceleration_x = _arg;
    return *this;
  }
  Type & set__linear_acceleration_y(
    const float & _arg)
  {
    this->linear_acceleration_y = _arg;
    return *this;
  }
  Type & set__linear_acceleration_z(
    const float & _arg)
  {
    this->linear_acceleration_z = _arg;
    return *this;
  }

  // constant declarations

  // pointer types
  using RawPtr =
    auto_aim_interfaces::msg::ImuEulerData_<ContainerAllocator> *;
  using ConstRawPtr =
    const auto_aim_interfaces::msg::ImuEulerData_<ContainerAllocator> *;
  using SharedPtr =
    std::shared_ptr<auto_aim_interfaces::msg::ImuEulerData_<ContainerAllocator>>;
  using ConstSharedPtr =
    std::shared_ptr<auto_aim_interfaces::msg::ImuEulerData_<ContainerAllocator> const>;

  template<typename Deleter = std::default_delete<
      auto_aim_interfaces::msg::ImuEulerData_<ContainerAllocator>>>
  using UniquePtrWithDeleter =
    std::unique_ptr<auto_aim_interfaces::msg::ImuEulerData_<ContainerAllocator>, Deleter>;

  using UniquePtr = UniquePtrWithDeleter<>;

  template<typename Deleter = std::default_delete<
      auto_aim_interfaces::msg::ImuEulerData_<ContainerAllocator>>>
  using ConstUniquePtrWithDeleter =
    std::unique_ptr<auto_aim_interfaces::msg::ImuEulerData_<ContainerAllocator> const, Deleter>;
  using ConstUniquePtr = ConstUniquePtrWithDeleter<>;

  using WeakPtr =
    std::weak_ptr<auto_aim_interfaces::msg::ImuEulerData_<ContainerAllocator>>;
  using ConstWeakPtr =
    std::weak_ptr<auto_aim_interfaces::msg::ImuEulerData_<ContainerAllocator> const>;

  // pointer types similar to ROS 1, use SharedPtr / ConstSharedPtr instead
  // NOTE: Can't use 'using' here because GNU C++ can't parse attributes properly
  typedef DEPRECATED__auto_aim_interfaces__msg__ImuEulerData
    std::shared_ptr<auto_aim_interfaces::msg::ImuEulerData_<ContainerAllocator>>
    Ptr;
  typedef DEPRECATED__auto_aim_interfaces__msg__ImuEulerData
    std::shared_ptr<auto_aim_interfaces::msg::ImuEulerData_<ContainerAllocator> const>
    ConstPtr;

  // comparison operators
  bool operator==(const ImuEulerData_ & other) const
  {
    if (this->header != other.header) {
      return false;
    }
    if (this->roll != other.roll) {
      return false;
    }
    if (this->pitch != other.pitch) {
      return false;
    }
    if (this->yaw != other.yaw) {
      return false;
    }
    if (this->angular_velocity_x != other.angular_velocity_x) {
      return false;
    }
    if (this->angular_velocity_y != other.angular_velocity_y) {
      return false;
    }
    if (this->angular_velocity_z != other.angular_velocity_z) {
      return false;
    }
    if (this->linear_acceleration_x != other.linear_acceleration_x) {
      return false;
    }
    if (this->linear_acceleration_y != other.linear_acceleration_y) {
      return false;
    }
    if (this->linear_acceleration_z != other.linear_acceleration_z) {
      return false;
    }
    return true;
  }
  bool operator!=(const ImuEulerData_ & other) const
  {
    return !this->operator==(other);
  }
};  // struct ImuEulerData_

// alias to use template instance with default allocator
using ImuEulerData =
  auto_aim_interfaces::msg::ImuEulerData_<std::allocator<void>>;

// constant definitions

}  // namespace msg

}  // namespace auto_aim_interfaces

#endif  // AUTO_AIM_INTERFACES__MSG__DETAIL__IMU_EULER_DATA__STRUCT_HPP_
