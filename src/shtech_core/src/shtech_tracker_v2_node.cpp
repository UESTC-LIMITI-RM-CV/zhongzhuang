#include <rclcpp/rclcpp.hpp>

#include <builtin_interfaces/msg/time.hpp>
#include <std_msgs/msg/header.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include <Eigen/Dense>
#include <opencv2/core.hpp>

#include "auto_aim_interfaces/msg/aim_command.hpp"
#include "auto_aim_interfaces/msg/armors.hpp"
#include "auto_aim_interfaces/msg/globalangle.hpp"
#include "auto_aim_interfaces/msg/selected_armor.hpp"
#include "auto_aim_interfaces/msg/target.hpp"
#include "auto_aim_interfaces/msg/tracker_info.hpp"
#include "shtech_core/CoordTransformer.hpp"
#include "shtech_core/Planner.hpp"
#include "shtech_core/Tracker.hpp"
#include "shtech_core/core_types.hpp"
#include "interface/msg/gimbal_feedback.hpp"

namespace shtech_core
{

namespace
{
constexpr int kTrackerCount = 3;
}

struct ObservedArmor
{
  predict::bbox_t armor;
  Eigen::Matrix<double, 4, 1> measurement = Eigen::Matrix<double, 4, 1>::Zero();
  Eigen::Vector3d xyz = Eigen::Vector3d::Zero();
  double distance_to_center{0.0};
  std::string number;
};

struct TrackerSlot
{
  predict::Tracker tracker;
  std::string number;
  Eigen::Matrix<double, 4, 1> last_measurement = Eigen::Matrix<double, 4, 1>::Zero();
  Eigen::Vector3d last_xyz = Eigen::Vector3d::Zero();
  bool has_measurement{false};
  int frame_count{0};
};

class ShtechTrackerNode : public rclcpp::Node
{
public:
  ShtechTrackerNode()
  : Node("shtech_tracker")
  {
    max_armor_distance_ = declare_parameter<double>("max_armor_distance", 4.5);
    min_armor_distance_ = declare_parameter<double>("min_armor_distance", 1.0);
    target_switch_cooldown_s_ =
      declare_parameter<double>("target_switch_cooldown", 0.6);
    max_armor_height_ = declare_parameter<double>("max_armor_height", 1.5);
    max_yaw_camera_ = declare_parameter<double>("max_yaw_camera", 0.85);
    target_frame_ = declare_parameter<std::string>("target_frame", "odom");
    armor_topic_ = declare_parameter<std::string>("armor_topic", "/detector/armors_raw");
    attitude_topic_ = declare_parameter<std::string>(
      "attitude_topic", "/gimbal_feedback");
    camera_param_ = declare_parameter<std::string>("camera_param", "");
    target_topic_ = declare_parameter<std::string>("target_topic", "/tracker/target");
    info_topic_ = declare_parameter<std::string>("info_topic", "/tracker/info");
    selected_topic_ = declare_parameter<std::string>(
      "selected_topic", "/choose_Armor/selected_armor");
    aim_topic_ = declare_parameter<std::string>(
      "aim_topic", "/aim_solver/aim_command");
    temp_lost_time_s_ = declare_parameter<double>("temp_lost_time", 0.40);
    reset_after_gap_s_ = declare_parameter<double>("reset_after_gap", 0.30);
    bullet_speed_ = declare_parameter<double>("bullet_speed", 14.0);
    max_target_age_ = declare_parameter<double>("max_target_age", 0.12);
    aim_rate_hz_ = declare_parameter<double>("aim_rate", 100.0);
    if (!std::isfinite(aim_rate_hz_) || aim_rate_hz_ <= 0.0) {
      aim_rate_hz_ = 100.0;
    }
    aim_rate_hz_ = std::clamp(aim_rate_hz_, 20.0, 400.0);
    if (!std::isfinite(min_armor_distance_) || min_armor_distance_ < 0.0) {
      min_armor_distance_ = 1.0;
    }
    if (min_armor_distance_ >= max_armor_distance_) {
      min_armor_distance_ = 0.0;
      RCLCPP_WARN(
        get_logger(),
        "min_armor_distance must be smaller than max_armor_distance; disabled");
    }
    if (!std::isfinite(target_switch_cooldown_s_) || target_switch_cooldown_s_ < 0.0) {
      target_switch_cooldown_s_ = 0.6;
    }
    if (camera_param_.empty()) {
      throw std::invalid_argument("camera_param must point to the reference camera YAML");
    }
    mathutils::CoordTransformer::Init(camera_param_, false);

    predict::PlannerConfig planner_config;
    planner_config.comm_latency =
      declare_parameter<double>("planner.comm_latency", 0.005);
    planner_config.single_shoot_latency =
      declare_parameter<double>("planner.single_shoot_latency", 0.110);
    planner_config.continue_shoot_latency =
      declare_parameter<double>("planner.continue_shoot_latency", 0.045);
    planner_config.same_trace_threshold =
      declare_parameter<double>("planner.same_trace_threshold", 0.0035);
    planner_config.pitch_comp =
      declare_parameter<double>("planner.pitch_comp", 0.0);
    planner_config.yaw_comp =
      declare_parameter<double>("planner.yaw_comp", 0.0);
    planner_config.disable_vehicle_center_shoot_mode =
      declare_parameter<bool>("planner.disable_vehicle_center_shoot_mode", false);
    planner_config.disable_armor_with_vehicle_shoot_mode =
      declare_parameter<bool>("planner.disable_armor_with_vehicle_shoot_mode", false);
    planner_config.consider_air_resistence =
      declare_parameter<bool>("planner.consider_air_resistence", false);
    planner_config.max_yaw_acc =
      declare_parameter<double>("planner.max_yaw_acc", 50.0);
    planner_config.max_pitch_acc =
      declare_parameter<double>("planner.max_pitch_acc", 100.0);
    planner_ = std::make_unique<predict::Planner>(planner_config, false);

    target_pub_ = create_publisher<auto_aim_interfaces::msg::Target>(
      target_topic_, rclcpp::SensorDataQoS());
    aim_pub_ = create_publisher<auto_aim_interfaces::msg::AimCommand>(
      aim_topic_, 10);
    info_pub_ = create_publisher<auto_aim_interfaces::msg::TrackerInfo>(
      info_topic_, 10);
    selected_pub_ = create_publisher<auto_aim_interfaces::msg::SelectedArmor>(
      selected_topic_, 10);

    armors_sub_ = create_subscription<auto_aim_interfaces::msg::Armors>(
      armor_topic_, rclcpp::SensorDataQoS(),
      std::bind(&ShtechTrackerNode::armorsCallback, this, std::placeholders::_1));
    attitude_sub_ = create_subscription<interface::msg::GimbalFeedback>(
      attitude_topic_, 10,
      std::bind(&ShtechTrackerNode::attitudeCallback, this, std::placeholders::_1));

    reset_srv_ = create_service<std_srvs::srv::Trigger>(
      "/tracker/reset",
      [this](
        const std_srvs::srv::Trigger::Request::SharedPtr,
        std_srvs::srv::Trigger::Response::SharedPtr response) {
        resetAllSlots();
        response->success = true;
      });
    change_srv_ = create_service<std_srvs::srv::Trigger>(
      "/tracker/change",
      [this](
        const std_srvs::srv::Trigger::Request::SharedPtr,
        std_srvs::srv::Trigger::Response::SharedPtr response) {
        fixed_slot_ = -1;
        selected_valid_ = false;
        response->success = true;
      });

    aim_timer_ = create_wall_timer(
      std::chrono::duration<double>(1.0 / aim_rate_hz_),
      std::bind(&ShtechTrackerNode::aimTimerCallback, this));

    RCLCPP_INFO(
      get_logger(),
      "shtech_reference started: reference PnP + 3 trackers + Planner/tinyMPC, %.1f Hz",
      aim_rate_hz_);
  }

private:
  using TP = predict::Tracker::TP;

  double max_armor_distance_;
  double min_armor_distance_;
  double target_switch_cooldown_s_;
  double max_armor_height_;
  double max_yaw_camera_;
  std::string target_frame_;
  std::string armor_topic_;
  std::string attitude_topic_;
  std::string camera_param_;
  std::string target_topic_;
  std::string info_topic_;
  std::string selected_topic_;
  std::string aim_topic_;
  double temp_lost_time_s_;
  double reset_after_gap_s_;
  double bullet_speed_;
  double max_target_age_;
  double aim_rate_hz_;

  std::array<TrackerSlot, kTrackerCount> slots_;
  int fixed_slot_{-1};
  std::optional<rclcpp::Time> last_fixed_valid_time_;
  bool selected_valid_{false};
  std::string selected_number_;
  predict::Target selected_target_;
  rclcpp::Time selected_time_{0, 0, RCL_ROS_TIME};

  bool has_last_image_time_{false};
  rclcpp::Time last_image_time_{0, 0, RCL_ROS_TIME};

  double attitude_yaw_{0.0};
  double attitude_pitch_{0.0};
  double attitude_roll_{0.0};
  bool has_attitude_{false};
  rclcpp::Time last_attitude_time_{0, 0, RCL_ROS_TIME};

  std::unique_ptr<predict::Planner> planner_;
  rclcpp::Subscription<auto_aim_interfaces::msg::Armors>::SharedPtr armors_sub_;
  rclcpp::Subscription<interface::msg::GimbalFeedback>::SharedPtr attitude_sub_;
  rclcpp::Publisher<auto_aim_interfaces::msg::Target>::SharedPtr target_pub_;
  rclcpp::Publisher<auto_aim_interfaces::msg::AimCommand>::SharedPtr aim_pub_;
  rclcpp::Publisher<auto_aim_interfaces::msg::TrackerInfo>::SharedPtr info_pub_;
  rclcpp::Publisher<auto_aim_interfaces::msg::SelectedArmor>::SharedPtr selected_pub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reset_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr change_srv_;
  rclcpp::TimerBase::SharedPtr aim_timer_;

  static double limitRad(double angle)
  {
    return std::atan2(std::sin(angle), std::cos(angle));
  }

  static int tagIdFromNumber(const std::string & number)
  {
    if (number == "outpost") return 8;
    if (number == "base" || number == "base_big") return 9;
    if (number == "sentry") return 7;
    if (!number.empty() && number[0] >= '1' && number[0] <= '9') {
      return number[0] - '0';
    }
    return 0;
  }

  bool preferArmorModel(const predict::Target & target) const
  {
    return target.updating_model_type == predict::UpdatingModelType::ARMOR_MODEL ||
           !target.vehicle_model_trust;
  }

  void attitudeCallback(
    const interface::msg::GimbalFeedback::SharedPtr message)
  {
    if (!message ||
      !std::isfinite(message->x) ||
      !std::isfinite(message->y) ||
      !std::isfinite(message->z))
    {
      return;
    }
    attitude_roll_ = message->x;
    attitude_pitch_ = message->y;
    attitude_yaw_ = message->z;
    has_attitude_ = true;
    last_attitude_time_ = now();
  }

  predict::Attitude currentAttitude() const
  {
    constexpr double radians_to_degrees = 180.0 / M_PI;
    // MCU raw convention is yaw-left-positive / pitch-down-positive.
    // Attitude expects internal yaw-right-positive / pitch-up-positive.
    return predict::Attitude(
      static_cast<float>(-attitude_yaw_ * radians_to_degrees),
      static_cast<float>(-attitude_pitch_ * radians_to_degrees),
      static_cast<float>(attitude_roll_ * radians_to_degrees));
  }

  bool buildReferenceMeasurements(
    const auto_aim_interfaces::msg::Armors & armors_msg,
    std::vector<ObservedArmor> & out)
  {
    out.clear();
    out.reserve(armors_msg.armors.size());
    if (!has_attitude_) {
      return false;
    }

    const auto attitude = currentAttitude();
    auto & transformer = mathutils::CoordTransformer::Get();
    for (const auto & armor : armors_msg.armors) {
      if (armor.kpts.size() != 4 || armor.number.empty()) {
        continue;
      }

      cv::Point2f points[4];
      for (int i = 0; i < 4; ++i) {
        points[i] = cv::Point2f(
          static_cast<float>(armor.kpts[i].x),
          static_cast<float>(armor.kpts[i].y));
      }

      float yaw_in_camera = 0.0F;
      Eigen::Vector4d measurement = Eigen::Vector4d::Zero();
      const bool success = transformer.pnp_get_measurement(
        points, tagIdFromNumber(armor.number), static_cast<int>(armor.color),
        attitude.yaw(), attitude.R_world2imu(), yaw_in_camera, measurement);
      if (!success || !measurement.allFinite()) {
        continue;
      }

      const double distance = std::sqrt(
        measurement(0, 0) * measurement(0, 0) +
        measurement(1, 0) * measurement(1, 0) +
        measurement(2, 0) * measurement(2, 0));
      if (distance < min_armor_distance_ ||
        distance >= max_armor_distance_ ||
        std::abs(measurement(2, 0)) >= max_armor_height_ ||
        std::abs(yaw_in_camera) >= max_yaw_camera_)
      {
        continue;
      }

      ObservedArmor observed;
      observed.armor.tag_id = tagIdFromNumber(armor.number);
      observed.armor.color_id = static_cast<int>(armor.color);
      observed.armor.source = predict::DetectionSource::NEURAL_NETWORK;
      observed.measurement = measurement;
      observed.xyz = Eigen::Vector3d(
        measurement(1, 0), measurement(0, 0), measurement(2, 0));
      observed.distance_to_center = armor.distance_to_image_center;
      observed.number = armor.number;
      out.push_back(observed);
    }
    return true;
  }

  void resetAllSlots()
  {
    for (auto & slot : slots_) {
      slot.tracker.force_idle();
      slot.number.clear();
      slot.has_measurement = false;
      slot.frame_count = 0;
    }
    fixed_slot_ = -1;
    last_fixed_valid_time_.reset();
    selected_valid_ = false;
    selected_number_.clear();
  }

  bool numberUsedByActiveSlot(const std::string & number, int except_slot) const
  {
    for (int i = 0; i < kTrackerCount; ++i) {
      if (i == except_slot) continue;
      if (slots_[i].number == number &&
        slots_[i].tracker.get_tracker_state() != predict::TrackingState::IDLE)
      {
        return true;
      }
    }
    return false;
  }

  const ObservedArmor * selectNewArmor(
    const std::vector<ObservedArmor> & armors, int slot_index) const
  {
    const ObservedArmor * best = nullptr;
    for (const auto & armor : armors) {
      if (armor.number.empty() || numberUsedByActiveSlot(armor.number, slot_index)) {
        continue;
      }
      if (!best || armor.distance_to_center < best->distance_to_center) {
        best = &armor;
      }
    }
    return best;
  }

  void updateSlot(
    TrackerSlot & slot, int slot_index, const std::vector<ObservedArmor> & armors,
    const TP & tp, double image_time_s)
  {
    if (slot.tracker.get_tracker_state() == predict::TrackingState::IDLE) {
      const auto * initial = selectNewArmor(armors, slot_index);
      if (!initial) {
        slot.number.clear();
        slot.has_measurement = false;
        return;
      }
      slot.number = initial->number;
      slot.last_measurement = initial->measurement;
      slot.last_xyz = initial->xyz;
      slot.has_measurement = true;
      TP tp_copy = tp;
      slot.tracker.reset_target(slot.last_measurement, tp_copy);
      return;
    }

    std::vector<const ObservedArmor *> same_id;
    for (const auto & armor : armors) {
      if (armor.number == slot.number) {
        same_id.push_back(&armor);
        if (same_id.size() >= 2) break;
      }
    }

    Eigen::Matrix<double, 4, 1> measurement = slot.last_measurement;
    if (!same_id.empty()) {
      const ObservedArmor * main_armor = same_id.front();
      if (slot.has_measurement) {
        double best_distance = std::numeric_limits<double>::max();
        for (const auto * armor : same_id) {
          const double distance = (armor->xyz - slot.last_xyz).squaredNorm();
          if (distance < best_distance) {
            best_distance = distance;
            main_armor = armor;
          }
        }
      }
      measurement = main_armor->measurement;
      slot.last_measurement = measurement;
      slot.last_xyz = main_armor->xyz;
      slot.has_measurement = true;
    }

    slot.frame_count++;
    if (slot.frame_count % 32 == 0) {
      const double dt = slot.tracker.get_dt();
      if (dt > 1e-4) {
        slot.tracker.set_temp_lost_threshold(
          std::max(1, static_cast<int>(std::lround(temp_lost_time_s_ / dt))));
      }
    }

    TP tp_copy = tp;
    slot.tracker.track(
      measurement, measurement, static_cast<int>(same_id.size()),
      tagIdFromNumber(slot.number), tp_copy, 0.0);

    if (slot.tracker.get_tracker_state() == predict::TrackingState::IDLE) {
      slot.number.clear();
      slot.has_measurement = false;
      slot.frame_count = 0;
    }
  }

  void updateFixedTarget(
    const std::vector<ObservedArmor> & armors, const rclcpp::Time & image_time)
  {
    if (fixed_slot_ >= 0) {
      const auto state = slots_[fixed_slot_].tracker.get_tracker_state();
      if (state != predict::TrackingState::IDLE) {
        last_fixed_valid_time_ = image_time;
        return;
      }
      fixed_slot_ = -1;
    }

    if (last_fixed_valid_time_ && target_switch_cooldown_s_ > 0.0 &&
      (image_time - *last_fixed_valid_time_).seconds() < target_switch_cooldown_s_)
    {
      return;
    }

    double best_score = std::numeric_limits<double>::max();
    int best_slot = -1;
    for (int i = 0; i < kTrackerCount; ++i) {
      if (slots_[i].tracker.get_tracker_state() == predict::TrackingState::IDLE) {
        continue;
      }
      double image_distance = 1000.0;
      for (const auto & armor : armors) {
        if (armor.number == slots_[i].number) {
          image_distance = std::min(image_distance, armor.distance_to_center);
        }
      }
      const auto & target = slots_[i].tracker.get_target();
      const Eigen::Vector3d position(
        target.armor_x_state(0, 0),
        target.armor_y_state(0, 0),
        target.armor_z_state(0, 0));
      const double score =
        0.7 * image_distance / 1000.0 +
        0.3 * std::hypot(position.x(), position.y()) / max_armor_distance_;
      if (score < best_score) {
        best_score = score;
        best_slot = i;
      }
    }
    if (best_slot >= 0) {
      fixed_slot_ = best_slot;
      last_fixed_valid_time_ = image_time;
    }
  }

  void armorsCallback(const auto_aim_interfaces::msg::Armors::SharedPtr armors_msg)
  {
    const rclcpp::Time image_time(armors_msg->header.stamp);
    if (has_last_image_time_ && image_time <= last_image_time_) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "Ignoring out-of-order armor frame");
      return;
    }
    if (has_last_image_time_ &&
      (image_time - last_image_time_).seconds() > reset_after_gap_s_)
    {
      resetAllSlots();
    }

    std::vector<ObservedArmor> armors;
    if (!buildReferenceMeasurements(*armors_msg, armors)) {
      return;
    }

    const TP tp{std::chrono::duration_cast<TP::duration>(
        std::chrono::nanoseconds(image_time.nanoseconds()))};
    for (int i = 0; i < kTrackerCount; ++i) {
      updateSlot(slots_[i], i, armors, tp, image_time.seconds());
    }
    updateFixedTarget(armors, image_time);

    if (fixed_slot_ < 0 ||
      slots_[fixed_slot_].tracker.get_tracker_state() == predict::TrackingState::IDLE)
    {
      selected_valid_ = false;
      auto_aim_interfaces::msg::Target target_msg;
      target_msg.header = armors_msg->header;
      target_msg.header.frame_id = target_frame_;
      target_msg.tracking = false;
      target_pub_->publish(target_msg);
    } else {
      selected_target_ = slots_[fixed_slot_].tracker.get_target();
      selected_number_ = slots_[fixed_slot_].number;
      selected_time_ = image_time;
      selected_valid_ =
        selected_target_.predictor_state == predict::TrackingState::TRACKING ||
        selected_target_.predictor_state == predict::TrackingState::TEMP_LOST;
      publishTarget(selected_target_, selected_number_, image_time);
      publishSelected(selected_target_, selected_number_, image_time);
      publishInfo(slots_[fixed_slot_]);
    }

    last_image_time_ = image_time;
    has_last_image_time_ = true;
  }

  void publishTarget(
    const predict::Target & target, const std::string & number,
    const rclcpp::Time & time)
  {
    auto_aim_interfaces::msg::Target message;
    message.header.stamp = time;
    message.header.frame_id = target_frame_;
    message.id = number;
    message.tracking =
      target.predictor_state == predict::TrackingState::TRACKING ||
      target.predictor_state == predict::TrackingState::TEMP_LOST;
    if (!message.tracking) {
      target_pub_->publish(message);
      return;
    }

    if (preferArmorModel(target)) {
      const auto & x = target.armor_x_state;
      const auto & y = target.armor_y_state;
      const auto & z = target.armor_z_state;
      const auto & yaw = target.yaw_state;
      message.armors_num = 1;
      message.position.x = x(0, 0);
      message.position.y = y(0, 0);
      message.position.z = -z(0, 0);
      message.velocity.x = x(1, 0);
      message.velocity.y = y(1, 0);
      message.velocity.z = -z(1, 0);
      message.yaw = limitRad(M_PI_2 - yaw(0, 0));
      message.v_yaw = -yaw(1, 0);
    } else {
      const auto & s = target.tracked_state;
      message.armors_num = 4;
      message.position.x = s(2, 0);
      message.position.y = s(0, 0);
      message.position.z = -s(4, 0);
      message.velocity.x = s(3, 0);
      message.velocity.y = s(1, 0);
      message.velocity.z = -s(5, 0);
      message.yaw = limitRad(M_PI_2 - s(6, 0));
      message.v_yaw = -s(7, 0);
      message.radius_1 = s(8, 0);
      message.radius_2 = s(8, 0) + s(9, 0);
      message.dz = s(10, 0);
    }
    target_pub_->publish(message);
  }

  void publishSelected(
    const predict::Target & target, const std::string & number,
    const rclcpp::Time & time)
  {
    auto_aim_interfaces::msg::SelectedArmor message;
    message.header.stamp = time;
    message.header.frame_id = target_frame_;
    message.target_id = number;
    message.valid = false;
    if (target.predictor_state != predict::TrackingState::TRACKING &&
      target.predictor_state != predict::TrackingState::TEMP_LOST)
    {
      selected_pub_->publish(message);
      return;
    }

    message.valid = true;
    message.armor_index = 0;
    message.armors_num = preferArmorModel(target) ? 1 : 4;
    if (message.armors_num == 1) {
      message.pose.position.x = target.armor_x_state(0, 0);
      message.pose.position.y = target.armor_y_state(0, 0);
      message.pose.position.z = -target.armor_z_state(0, 0);
      message.predicted_yaw = limitRad(M_PI_2 - target.yaw_state(0, 0));
    } else {
      message.pose.position.x = target.tracked_state(2, 0);
      message.pose.position.y = target.tracked_state(0, 0);
      message.pose.position.z = -target.tracked_state(4, 0);
      message.predicted_yaw = limitRad(M_PI_2 - target.tracked_state(6, 0));
    }
    tf2::Quaternion orientation;
    orientation.setRPY(0.0, 0.0, message.predicted_yaw);
    message.pose.orientation = tf2::toMsg(orientation);
    selected_pub_->publish(message);
  }

  void publishInfo(const TrackerSlot & slot)
  {
    auto_aim_interfaces::msg::TrackerInfo message;
    const auto & state = slot.tracker.get_target().tracked_state;
    message.position_diff =
      (slot.last_xyz - Eigen::Vector3d(
        state(2, 0), state(0, 0), state(4, 0))).norm();
    message.yaw_diff = std::abs(limitRad(
        slot.last_measurement(3, 0) - state(6, 0)));
    message.position.x = slot.last_xyz.x();
    message.position.y = slot.last_xyz.y();
    message.position.z = -slot.last_xyz.z();
    message.yaw = limitRad(M_PI_2 - slot.last_measurement(3, 0));
    info_pub_->publish(message);
  }

  void publishInvalidAim()
  {
    auto_aim_interfaces::msg::AimCommand message;
    message.header.stamp = now();
    message.header.frame_id = target_frame_;
    message.target_id = selected_number_;
    message.valid = false;
    message.bullet_speed = bullet_speed_;
    aim_pub_->publish(message);
  }

  void aimTimerCallback()
  {
    const bool attitude_fresh = has_attitude_ &&
      (now() - last_attitude_time_).seconds() <= 0.15;
    if (!selected_valid_ || fixed_slot_ < 0 || !attitude_fresh) {
      planner_->planner_reset();
      publishInvalidAim();
      return;
    }

    const double target_age = std::max(0.0, (now() - selected_time_).seconds());
    if (target_age > max_target_age_) {
      planner_->planner_reset();
      publishInvalidAim();
      return;
    }

    const TP target_time{std::chrono::duration_cast<TP::duration>(
        std::chrono::nanoseconds(selected_time_.nanoseconds()))};
    const auto attitude = currentAttitude();
    constexpr double degrees_to_radians = M_PI / 180.0;
    const auto & plan = planner_->make_plan(
      selected_target_, static_cast<float>(bullet_speed_),
      attitude.yaw() * degrees_to_radians,
      attitude.pitch() * degrees_to_radians,
      attitude.R_world2imu(), target_time);

    if (plan.aimed_target_type == predict::AimedTargetType::NONE) {
      publishInvalidAim();
      return;
    }

    auto_aim_interfaces::msg::AimCommand message;
    message.header.stamp = now();
    message.header.frame_id = target_frame_;
    message.valid = true;
    message.target_id = selected_number_;
    message.armor_index = 0;
    message.predicted_position.x = plan.aimed_armor_pos.y();
    message.predicted_position.y = plan.aimed_armor_pos.x();
    message.predicted_position.z = -plan.aimed_armor_pos.z();
    message.yaw = -plan.target_yaw;
    message.pitch = plan.target_pitch;
    message.distance = plan.target_distance;
    message.flight_time = 0.0;
    message.bullet_speed = bullet_speed_;
    aim_pub_->publish(message);

    RCLCPP_INFO_THROTTLE(
      get_logger(), *get_clock(), 1000,
      "MPC aim: target=%s yaw=%.4f pitch=%.4f distance=%.2f age=%.3fs",
      selected_number_.c_str(), message.yaw, message.pitch,
      message.distance, target_age);
  }
};

}  // namespace shtech_core

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<shtech_core::ShtechTrackerNode>());
  rclcpp::shutdown();
  return 0;
}
