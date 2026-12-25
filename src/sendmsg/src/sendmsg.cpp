#include <rclcpp/rclcpp.hpp>

#include "auto_aim_interfaces/msg/aim_command.hpp"
#include "auto_aim_interfaces/msg/fire_command.hpp"
#include "auto_aim_interfaces/msg/globalangle.hpp"
#include "interface/msg/fire_command.hpp"

#include <chrono>
#include <cmath>
#include <functional>
#include <memory>

namespace sendmsg {

class SendMsg : public rclcpp::Node {
public:
  SendMsg() : Node("sendmsg") {
    publish_rate_hz_ = declare_parameter<double>("publish_rate_hz", 100.0);
    target_timeout_s_ = declare_parameter<double>("target_timeout_s", 0.15);
    fire_timeout_s_ = declare_parameter<double>("fire_timeout_s", 0.10);
    target_yaw_sign_ = declare_parameter<double>("target_yaw_sign", 1.0);
    target_pitch_sign_ = declare_parameter<double>("target_pitch_sign", -1.0);
    idle_yaw_ = declare_parameter<double>("idle_yaw", 0.0);
    idle_pitch_ = declare_parameter<double>("idle_pitch", 0.0);
    if (publish_rate_hz_ <= 0.0) {
      publish_rate_hz_ = 100.0;
    }
    if (target_timeout_s_ <= 0.0) {
      target_timeout_s_ = 0.15;
    }

    publisher_ =
        create_publisher<interface::msg::FireCommand>("/fire_command", 10);
    aim_subscription_ =
        create_subscription<auto_aim_interfaces::msg::AimCommand>(
            "/aim_solver/aim_command", 10,
            std::bind(&SendMsg::aimCommandCallback, this,
                      std::placeholders::_1));
    fire_subscription_ =
        create_subscription<auto_aim_interfaces::msg::FireCommand>(
            "/fire_control/fire_command", 10,
            std::bind(&SendMsg::fireCommandCallback, this,
                      std::placeholders::_1));
    gimbal_subscription_ =
        create_subscription<auto_aim_interfaces::msg::Globalangle>(
            "/gimbal/global_angle", 10,
            std::bind(&SendMsg::gimbalCallback, this, std::placeholders::_1));

    timer_ =
        create_wall_timer(std::chrono::duration<double>(1.0 / publish_rate_hz_),
                          std::bind(&SendMsg::publishLatest, this));

    RCLCPP_INFO(get_logger(),
                "sendmsg started: /aim_solver/aim_command + "
                "/fire_control/fire_command -> "
                "/fire_command at %.1f Hz; idle command = (%.3f, %.3f) rad",
                publish_rate_hz_, idle_yaw_, idle_pitch_);
  }

private:
  void aimCommandCallback(
      const auto_aim_interfaces::msg::AimCommand::SharedPtr message) {
    if (!message->valid || !std::isfinite(message->yaw) ||
        !std::isfinite(message->pitch)) {
      return;
    }

    yaw_ = message->yaw;
    pitch_ = message->pitch;
    last_aim_update_ = now();
    has_aim_ = true;
  }

  void gimbalCallback(
      const auto_aim_interfaces::msg::Globalangle::SharedPtr message) {
    if (!message->valid || !std::isfinite(message->yaw) ||
        !std::isfinite(message->pitch)) {
      return;
    }

    last_gimbal_update_ = now();
    has_gimbal_ = true;
  }

  void fireCommandCallback(
      const auto_aim_interfaces::msg::FireCommand::SharedPtr message) {
    if (!message) {
      return;
    }

    last_fire_update_ = now();
    has_fire_ = true;
    fire_allowed_ = message->valid && message->fire_allowed;

    if (message->valid && message->fire_trigger) {
      fire_trigger_latched_ = true;
    }
  }

  void publishLatest() {
    interface::msg::FireCommand output;
    output.fire_allowed = 0;
    output.fire = 0;

    const bool aim_valid =
        has_aim_ && (now() - last_aim_update_).seconds() <= target_timeout_s_;
    const bool gimbal_valid =
        has_gimbal_ &&
        (now() - last_gimbal_update_).seconds() <= target_timeout_s_;
    const bool fire_valid =
        has_fire_ && (now() - last_fire_update_).seconds() <= fire_timeout_s_;

    if (aim_valid) {
      output.tar_yaw = static_cast<float>(target_yaw_sign_ * yaw_);
      output.tar_pitch = static_cast<float>(target_pitch_sign_ * pitch_);
      output.fire_allowed =
          (gimbal_valid && fire_valid && fire_allowed_) ? 1U : 0U;
      output.fire =
          (output.fire_allowed != 0U && fire_trigger_latched_) ? 1U : 0U;
      fire_trigger_latched_ = false;

      if (!was_aim_valid_) {
        RCLCPP_INFO(get_logger(),
                    "Valid aim received; leaving idle command mode");
      }
      was_aim_valid_ = true;
      publisher_->publish(output);
      return;
    }

    // The serial bridge caches FireCommand values and returns that cache only
    // when the MCU requests data. Always publish a fresh command so the
    // controller receives a no-target/no-fire state at send_rate_hz_. After
    // target loss, hold the last valid yaw and pitch. Before the first valid
    // target, use the configured idle angles.
    const bool has_last_valid_aim =
        has_aim_ && std::isfinite(yaw_) && std::isfinite(pitch_);
    if (has_last_valid_aim) {
      output.tar_yaw = static_cast<float>(target_yaw_sign_ * yaw_);
      output.tar_pitch = static_cast<float>(target_pitch_sign_ * pitch_);
    } else {
      output.tar_yaw = static_cast<float>(idle_yaw_);
      output.tar_pitch = static_cast<float>(idle_pitch_);
    }
    fire_trigger_latched_ = false;
    if (was_aim_valid_) {
      RCLCPP_INFO(
          get_logger(),
          "No valid aim; publishing %s (%.3f, %.3f) rad at %.1f Hz",
          has_last_valid_aim ? "last valid aim" : "idle command",
          output.tar_yaw, output.tar_pitch, publish_rate_hz_);
    }
    was_aim_valid_ = false;
    publisher_->publish(output);
  }

  double publish_rate_hz_;
  double target_timeout_s_;
  double fire_timeout_s_;
  double target_yaw_sign_;
  double target_pitch_sign_;
  double idle_yaw_;
  double idle_pitch_;
  bool has_aim_{false};
  bool has_gimbal_{false};
  bool has_fire_{false};
  bool fire_allowed_{false};
  bool fire_trigger_latched_{false};
  bool was_aim_valid_{false};
  double yaw_{0.0};
  double pitch_{0.0};
  rclcpp::Time last_aim_update_;
  rclcpp::Time last_gimbal_update_;
  rclcpp::Time last_fire_update_;
  rclcpp::Publisher<interface::msg::FireCommand>::SharedPtr publisher_;
  rclcpp::Subscription<auto_aim_interfaces::msg::AimCommand>::SharedPtr
      aim_subscription_;
  rclcpp::Subscription<auto_aim_interfaces::msg::FireCommand>::SharedPtr
      fire_subscription_;
  rclcpp::Subscription<auto_aim_interfaces::msg::Globalangle>::SharedPtr
      gimbal_subscription_;
  rclcpp::TimerBase::SharedPtr timer_;
};

} // namespace sendmsg

int main(int argc, char **argv) {
  rclcpp::init(argc, argv);
  auto node = std::make_shared<sendmsg::SendMsg>();
  rclcpp::spin(node);
  rclcpp::shutdown();
  return 0;
}
