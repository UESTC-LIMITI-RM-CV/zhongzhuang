// generated from rosidl_generator_cpp/resource/idl__struct.hpp.em
// with input from auto_aim_interfaces:msg/AimCommand.idl
// generated code does not contain a copyright notice

// IWYU pragma: private, include "auto_aim_interfaces/msg/aim_command.hpp"


#ifndef AUTO_AIM_INTERFACES__MSG__DETAIL__AIM_COMMAND__STRUCT_HPP_
#define AUTO_AIM_INTERFACES__MSG__DETAIL__AIM_COMMAND__STRUCT_HPP_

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
// Member 'predicted_position'
#include "geometry_msgs/msg/detail/point__struct.hpp"

#ifndef _WIN32
# define DEPRECATED__auto_aim_interfaces__msg__AimCommand __attribute__((deprecated))
#else
# define DEPRECATED__auto_aim_interfaces__msg__AimCommand __declspec(deprecated)
#endif

namespace auto_aim_interfaces
{

namespace msg
{

// message struct
template<class ContainerAllocator>
struct AimCommand_
{
  using Type = AimCommand_<ContainerAllocator>;

  explicit AimCommand_(rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  : header(_init),
    predicted_position(_init)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->valid = false;
      this->target_id = "";
      this->armor_index = 0l;
      this->yaw = 0.0;
      this->pitch = 0.0;
      this->distance = 0.0;
      this->flight_time = 0.0;
      this->bullet_speed = 0.0;
    }
  }

  explicit AimCommand_(const ContainerAllocator & _alloc, rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  : header(_alloc, _init),
    target_id(_alloc),
    predicted_position(_alloc, _init)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->valid = false;
      this->target_id = "";
      this->armor_index = 0l;
      this->yaw = 0.0;
      this->pitch = 0.0;
      this->distance = 0.0;
      this->flight_time = 0.0;
      this->bullet_speed = 0.0;
    }
  }

  // field types and members
  using _header_type =
    std_msgs::msg::Header_<ContainerAllocator>;
  _header_type header;
  using _valid_type =
    bool;
  _valid_type valid;
  using _target_id_type =
    std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>>;
  _target_id_type target_id;
  using _armor_index_type =
    int32_t;
  _armor_index_type armor_index;
  using _predicted_position_type =
    geometry_msgs::msg::Point_<ContainerAllocator>;
  _predicted_position_type predicted_position;
  using _yaw_type =
    double;
  _yaw_type yaw;
  using _pitch_type =
    double;
  _pitch_type pitch;
  using _distance_type =
    double;
  _distance_type distance;
  using _flight_time_type =
    double;
  _flight_time_type flight_time;
  using _bullet_speed_type =
    double;
  _bullet_speed_type bullet_speed;

  // setters for named parameter idiom
  Type & set__header(
    const std_msgs::msg::Header_<ContainerAllocator> & _arg)
  {
    this->header = _arg;
    return *this;
  }
  Type & set__valid(
    const bool & _arg)
  {
    this->valid = _arg;
    return *this;
  }
  Type & set__target_id(
    const std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>> & _arg)
  {
    this->target_id = _arg;
    return *this;
  }
  Type & set__armor_index(
    const int32_t & _arg)
  {
    this->armor_index = _arg;
    return *this;
  }
  Type & set__predicted_position(
    const geometry_msgs::msg::Point_<ContainerAllocator> & _arg)
  {
    this->predicted_position = _arg;
    return *this;
  }
  Type & set__yaw(
    const double & _arg)
  {
    this->yaw = _arg;
    return *this;
  }
  Type & set__pitch(
    const double & _arg)
  {
    this->pitch = _arg;
    return *this;
  }
  Type & set__distance(
    const double & _arg)
  {
    this->distance = _arg;
    return *this;
  }
  Type & set__flight_time(
    const double & _arg)
  {
    this->flight_time = _arg;
    return *this;
  }
  Type & set__bullet_speed(
    const double & _arg)
  {
    this->bullet_speed = _arg;
    return *this;
  }

  // constant declarations

  // pointer types
  using RawPtr =
    auto_aim_interfaces::msg::AimCommand_<ContainerAllocator> *;
  using ConstRawPtr =
    const auto_aim_interfaces::msg::AimCommand_<ContainerAllocator> *;
  using SharedPtr =
    std::shared_ptr<auto_aim_interfaces::msg::AimCommand_<ContainerAllocator>>;
  using ConstSharedPtr =
    std::shared_ptr<auto_aim_interfaces::msg::AimCommand_<ContainerAllocator> const>;

  template<typename Deleter = std::default_delete<
      auto_aim_interfaces::msg::AimCommand_<ContainerAllocator>>>
  using UniquePtrWithDeleter =
    std::unique_ptr<auto_aim_interfaces::msg::AimCommand_<ContainerAllocator>, Deleter>;

  using UniquePtr = UniquePtrWithDeleter<>;

  template<typename Deleter = std::default_delete<
      auto_aim_interfaces::msg::AimCommand_<ContainerAllocator>>>
  using ConstUniquePtrWithDeleter =
    std::unique_ptr<auto_aim_interfaces::msg::AimCommand_<ContainerAllocator> const, Deleter>;
  using ConstUniquePtr = ConstUniquePtrWithDeleter<>;

  using WeakPtr =
    std::weak_ptr<auto_aim_interfaces::msg::AimCommand_<ContainerAllocator>>;
  using ConstWeakPtr =
    std::weak_ptr<auto_aim_interfaces::msg::AimCommand_<ContainerAllocator> const>;

  // pointer types similar to ROS 1, use SharedPtr / ConstSharedPtr instead
  // NOTE: Can't use 'using' here because GNU C++ can't parse attributes properly
  typedef DEPRECATED__auto_aim_interfaces__msg__AimCommand
    std::shared_ptr<auto_aim_interfaces::msg::AimCommand_<ContainerAllocator>>
    Ptr;
  typedef DEPRECATED__auto_aim_interfaces__msg__AimCommand
    std::shared_ptr<auto_aim_interfaces::msg::AimCommand_<ContainerAllocator> const>
    ConstPtr;

  // comparison operators
  bool operator==(const AimCommand_ & other) const
  {
    if (this->header != other.header) {
      return false;
    }
    if (this->valid != other.valid) {
      return false;
    }
    if (this->target_id != other.target_id) {
      return false;
    }
    if (this->armor_index != other.armor_index) {
      return false;
    }
    if (this->predicted_position != other.predicted_position) {
      return false;
    }
    if (this->yaw != other.yaw) {
      return false;
    }
    if (this->pitch != other.pitch) {
      return false;
    }
    if (this->distance != other.distance) {
      return false;
    }
    if (this->flight_time != other.flight_time) {
      return false;
    }
    if (this->bullet_speed != other.bullet_speed) {
      return false;
    }
    return true;
  }
  bool operator!=(const AimCommand_ & other) const
  {
    return !this->operator==(other);
  }
};  // struct AimCommand_

// alias to use template instance with default allocator
using AimCommand =
  auto_aim_interfaces::msg::AimCommand_<std::allocator<void>>;

// constant definitions

}  // namespace msg

}  // namespace auto_aim_interfaces

#endif  // AUTO_AIM_INTERFACES__MSG__DETAIL__AIM_COMMAND__STRUCT_HPP_
