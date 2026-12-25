// generated from rosidl_generator_cpp/resource/idl__struct.hpp.em
// with input from auto_aim_interfaces:msg/FireCommand.idl
// generated code does not contain a copyright notice

// IWYU pragma: private, include "auto_aim_interfaces/msg/fire_command.hpp"


#ifndef AUTO_AIM_INTERFACES__MSG__DETAIL__FIRE_COMMAND__STRUCT_HPP_
#define AUTO_AIM_INTERFACES__MSG__DETAIL__FIRE_COMMAND__STRUCT_HPP_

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
# define DEPRECATED__auto_aim_interfaces__msg__FireCommand __attribute__((deprecated))
#else
# define DEPRECATED__auto_aim_interfaces__msg__FireCommand __declspec(deprecated)
#endif

namespace auto_aim_interfaces
{

namespace msg
{

// message struct
template<class ContainerAllocator>
struct FireCommand_
{
  using Type = FireCommand_<ContainerAllocator>;

  explicit FireCommand_(rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  : header(_init)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->valid = false;
      this->fire_allowed = false;
      this->fire_trigger = false;
      this->target_id = "";
      this->armor_index = 0l;
      this->yaw_error = 0.0;
      this->pitch_error = 0.0;
      this->stable_time = 0.0;
      this->aim_command_age = 0.0;
    }
  }

  explicit FireCommand_(const ContainerAllocator & _alloc, rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  : header(_alloc, _init),
    target_id(_alloc)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->valid = false;
      this->fire_allowed = false;
      this->fire_trigger = false;
      this->target_id = "";
      this->armor_index = 0l;
      this->yaw_error = 0.0;
      this->pitch_error = 0.0;
      this->stable_time = 0.0;
      this->aim_command_age = 0.0;
    }
  }

  // field types and members
  using _header_type =
    std_msgs::msg::Header_<ContainerAllocator>;
  _header_type header;
  using _valid_type =
    bool;
  _valid_type valid;
  using _fire_allowed_type =
    bool;
  _fire_allowed_type fire_allowed;
  using _fire_trigger_type =
    bool;
  _fire_trigger_type fire_trigger;
  using _target_id_type =
    std::basic_string<char, std::char_traits<char>, typename std::allocator_traits<ContainerAllocator>::template rebind_alloc<char>>;
  _target_id_type target_id;
  using _armor_index_type =
    int32_t;
  _armor_index_type armor_index;
  using _yaw_error_type =
    double;
  _yaw_error_type yaw_error;
  using _pitch_error_type =
    double;
  _pitch_error_type pitch_error;
  using _stable_time_type =
    double;
  _stable_time_type stable_time;
  using _aim_command_age_type =
    double;
  _aim_command_age_type aim_command_age;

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
  Type & set__fire_allowed(
    const bool & _arg)
  {
    this->fire_allowed = _arg;
    return *this;
  }
  Type & set__fire_trigger(
    const bool & _arg)
  {
    this->fire_trigger = _arg;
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
  Type & set__yaw_error(
    const double & _arg)
  {
    this->yaw_error = _arg;
    return *this;
  }
  Type & set__pitch_error(
    const double & _arg)
  {
    this->pitch_error = _arg;
    return *this;
  }
  Type & set__stable_time(
    const double & _arg)
  {
    this->stable_time = _arg;
    return *this;
  }
  Type & set__aim_command_age(
    const double & _arg)
  {
    this->aim_command_age = _arg;
    return *this;
  }

  // constant declarations

  // pointer types
  using RawPtr =
    auto_aim_interfaces::msg::FireCommand_<ContainerAllocator> *;
  using ConstRawPtr =
    const auto_aim_interfaces::msg::FireCommand_<ContainerAllocator> *;
  using SharedPtr =
    std::shared_ptr<auto_aim_interfaces::msg::FireCommand_<ContainerAllocator>>;
  using ConstSharedPtr =
    std::shared_ptr<auto_aim_interfaces::msg::FireCommand_<ContainerAllocator> const>;

  template<typename Deleter = std::default_delete<
      auto_aim_interfaces::msg::FireCommand_<ContainerAllocator>>>
  using UniquePtrWithDeleter =
    std::unique_ptr<auto_aim_interfaces::msg::FireCommand_<ContainerAllocator>, Deleter>;

  using UniquePtr = UniquePtrWithDeleter<>;

  template<typename Deleter = std::default_delete<
      auto_aim_interfaces::msg::FireCommand_<ContainerAllocator>>>
  using ConstUniquePtrWithDeleter =
    std::unique_ptr<auto_aim_interfaces::msg::FireCommand_<ContainerAllocator> const, Deleter>;
  using ConstUniquePtr = ConstUniquePtrWithDeleter<>;

  using WeakPtr =
    std::weak_ptr<auto_aim_interfaces::msg::FireCommand_<ContainerAllocator>>;
  using ConstWeakPtr =
    std::weak_ptr<auto_aim_interfaces::msg::FireCommand_<ContainerAllocator> const>;

  // pointer types similar to ROS 1, use SharedPtr / ConstSharedPtr instead
  // NOTE: Can't use 'using' here because GNU C++ can't parse attributes properly
  typedef DEPRECATED__auto_aim_interfaces__msg__FireCommand
    std::shared_ptr<auto_aim_interfaces::msg::FireCommand_<ContainerAllocator>>
    Ptr;
  typedef DEPRECATED__auto_aim_interfaces__msg__FireCommand
    std::shared_ptr<auto_aim_interfaces::msg::FireCommand_<ContainerAllocator> const>
    ConstPtr;

  // comparison operators
  bool operator==(const FireCommand_ & other) const
  {
    if (this->header != other.header) {
      return false;
    }
    if (this->valid != other.valid) {
      return false;
    }
    if (this->fire_allowed != other.fire_allowed) {
      return false;
    }
    if (this->fire_trigger != other.fire_trigger) {
      return false;
    }
    if (this->target_id != other.target_id) {
      return false;
    }
    if (this->armor_index != other.armor_index) {
      return false;
    }
    if (this->yaw_error != other.yaw_error) {
      return false;
    }
    if (this->pitch_error != other.pitch_error) {
      return false;
    }
    if (this->stable_time != other.stable_time) {
      return false;
    }
    if (this->aim_command_age != other.aim_command_age) {
      return false;
    }
    return true;
  }
  bool operator!=(const FireCommand_ & other) const
  {
    return !this->operator==(other);
  }
};  // struct FireCommand_

// alias to use template instance with default allocator
using FireCommand =
  auto_aim_interfaces::msg::FireCommand_<std::allocator<void>>;

// constant definitions

}  // namespace msg

}  // namespace auto_aim_interfaces

#endif  // AUTO_AIM_INTERFACES__MSG__DETAIL__FIRE_COMMAND__STRUCT_HPP_
