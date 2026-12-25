// generated from rosidl_generator_cpp/resource/idl__struct.hpp.em
// with input from auto_aim_interfaces:msg/SelectedArmor.idl
// generated code does not contain a copyright notice

// IWYU pragma: private, include "auto_aim_interfaces/msg/selected_armor.hpp"


#ifndef AUTO_AIM_INTERFACES__MSG__DETAIL__SELECTED_ARMOR__STRUCT_HPP_
#define AUTO_AIM_INTERFACES__MSG__DETAIL__SELECTED_ARMOR__STRUCT_HPP_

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
// Member 'pose'
#include "geometry_msgs/msg/detail/pose__struct.hpp"

#ifndef _WIN32
# define DEPRECATED__auto_aim_interfaces__msg__SelectedArmor __attribute__((deprecated))
#else
# define DEPRECATED__auto_aim_interfaces__msg__SelectedArmor __declspec(deprecated)
#endif

namespace auto_aim_interfaces
{

namespace msg
{

// message struct
template<class ContainerAllocator>
struct SelectedArmor_
{
  using Type = SelectedArmor_<ContainerAllocator>;

  explicit SelectedArmor_(rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  : header(_init),
    pose(_init)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->valid = false;
      this->target_id = "";
      this->armor_index = 0l;
      this->armors_num = 0l;
      this->predicted_yaw = 0.0;
      this->priority = 0.0;
    }
  }

  explicit SelectedArmor_(const ContainerAllocator & _alloc, rosidl_runtime_cpp::MessageInitialization _init = rosidl_runtime_cpp::MessageInitialization::ALL)
  : header(_alloc, _init),
    target_id(_alloc),
    pose(_alloc, _init)
  {
    if (rosidl_runtime_cpp::MessageInitialization::ALL == _init ||
      rosidl_runtime_cpp::MessageInitialization::ZERO == _init)
    {
      this->valid = false;
      this->target_id = "";
      this->armor_index = 0l;
      this->armors_num = 0l;
      this->predicted_yaw = 0.0;
      this->priority = 0.0;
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
  using _armors_num_type =
    int32_t;
  _armors_num_type armors_num;
  using _pose_type =
    geometry_msgs::msg::Pose_<ContainerAllocator>;
  _pose_type pose;
  using _predicted_yaw_type =
    double;
  _predicted_yaw_type predicted_yaw;
  using _priority_type =
    double;
  _priority_type priority;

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
  Type & set__armors_num(
    const int32_t & _arg)
  {
    this->armors_num = _arg;
    return *this;
  }
  Type & set__pose(
    const geometry_msgs::msg::Pose_<ContainerAllocator> & _arg)
  {
    this->pose = _arg;
    return *this;
  }
  Type & set__predicted_yaw(
    const double & _arg)
  {
    this->predicted_yaw = _arg;
    return *this;
  }
  Type & set__priority(
    const double & _arg)
  {
    this->priority = _arg;
    return *this;
  }

  // constant declarations

  // pointer types
  using RawPtr =
    auto_aim_interfaces::msg::SelectedArmor_<ContainerAllocator> *;
  using ConstRawPtr =
    const auto_aim_interfaces::msg::SelectedArmor_<ContainerAllocator> *;
  using SharedPtr =
    std::shared_ptr<auto_aim_interfaces::msg::SelectedArmor_<ContainerAllocator>>;
  using ConstSharedPtr =
    std::shared_ptr<auto_aim_interfaces::msg::SelectedArmor_<ContainerAllocator> const>;

  template<typename Deleter = std::default_delete<
      auto_aim_interfaces::msg::SelectedArmor_<ContainerAllocator>>>
  using UniquePtrWithDeleter =
    std::unique_ptr<auto_aim_interfaces::msg::SelectedArmor_<ContainerAllocator>, Deleter>;

  using UniquePtr = UniquePtrWithDeleter<>;

  template<typename Deleter = std::default_delete<
      auto_aim_interfaces::msg::SelectedArmor_<ContainerAllocator>>>
  using ConstUniquePtrWithDeleter =
    std::unique_ptr<auto_aim_interfaces::msg::SelectedArmor_<ContainerAllocator> const, Deleter>;
  using ConstUniquePtr = ConstUniquePtrWithDeleter<>;

  using WeakPtr =
    std::weak_ptr<auto_aim_interfaces::msg::SelectedArmor_<ContainerAllocator>>;
  using ConstWeakPtr =
    std::weak_ptr<auto_aim_interfaces::msg::SelectedArmor_<ContainerAllocator> const>;

  // pointer types similar to ROS 1, use SharedPtr / ConstSharedPtr instead
  // NOTE: Can't use 'using' here because GNU C++ can't parse attributes properly
  typedef DEPRECATED__auto_aim_interfaces__msg__SelectedArmor
    std::shared_ptr<auto_aim_interfaces::msg::SelectedArmor_<ContainerAllocator>>
    Ptr;
  typedef DEPRECATED__auto_aim_interfaces__msg__SelectedArmor
    std::shared_ptr<auto_aim_interfaces::msg::SelectedArmor_<ContainerAllocator> const>
    ConstPtr;

  // comparison operators
  bool operator==(const SelectedArmor_ & other) const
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
    if (this->armors_num != other.armors_num) {
      return false;
    }
    if (this->pose != other.pose) {
      return false;
    }
    if (this->predicted_yaw != other.predicted_yaw) {
      return false;
    }
    if (this->priority != other.priority) {
      return false;
    }
    return true;
  }
  bool operator!=(const SelectedArmor_ & other) const
  {
    return !this->operator==(other);
  }
};  // struct SelectedArmor_

// alias to use template instance with default allocator
using SelectedArmor =
  auto_aim_interfaces::msg::SelectedArmor_<std::allocator<void>>;

// constant definitions

}  // namespace msg

}  // namespace auto_aim_interfaces

#endif  // AUTO_AIM_INTERFACES__MSG__DETAIL__SELECTED_ARMOR__STRUCT_HPP_
