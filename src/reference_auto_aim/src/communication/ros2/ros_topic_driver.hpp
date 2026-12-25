#ifndef REFERENCE_AUTO_AIM_ROS_TOPIC_DRIVER_HPP
#define REFERENCE_AUTO_AIM_ROS_TOPIC_DRIVER_HPP

#include "timedserial/serial_interface.hpp"

#include <interface/msg/fire_command.hpp>
#include <interface/msg/gimbal_feedback.hpp>
#include <rclcpp/rclcpp.hpp>

#include <chrono>
#include <memory>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

/*
 * The original project's external ROS boundary is the only implementation
 * detail retained by this adapter:
 *
 *   /gimbal_feedback -> reference algorithm
 *   reference algorithm -> /fire_command
 *
 * No tracker, armor selection, ballistics, firing decision or serial cache
 * from the old project is used. A periodic invalid publication prevents the
 * serial bridge from retaining fire permission after the algorithm stops.
 */
class RosTopicDriver final : public SerialInterface
{
public:
  explicit RosTopicDriver(int argc = 0, char ** argv = nullptr);
  ~RosTopicDriver() override;

  void set_attitude_callback(AttitudeCallback callback) override
  {
    attitude_cb_ = std::move(callback);
  }

  void set_robot_status_callback(RobotStatusCallback callback) override
  {
    status_cb_ = std::move(callback);
  }

  bool provides_complete_robot_status() const override {return true;}

  bool init() override;
  void start() override;
  void close() override;

  void transmit_cmd(
    float yaw, float pitch,
    float yaw_spd, float pitch_spd,
    float yaw_acc, float pitch_acc,
    float dist, uint8_t shoot = 0, uint8_t target_id = 0) override;

private:
  static constexpr double kRadToDeg = 180.0 / M_PI;
  static constexpr double kDegToRad = M_PI / 180.0;

  void on_gimbal_feedback(
    const interface::msg::GimbalFeedback::ConstSharedPtr message);
  void publish_timer_callback();
  interface::msg::FireCommand build_latest_locked(bool command_valid) const;

  std::vector<std::string> arguments_;
  std::shared_ptr<rclcpp::Context> context_;
  rclcpp::Node::SharedPtr node_;
  std::shared_ptr<rclcpp::executors::SingleThreadedExecutor> executor_;
  rclcpp::Subscription<interface::msg::GimbalFeedback>::SharedPtr gimbal_sub_;
  rclcpp::Publisher<interface::msg::FireCommand>::SharedPtr fire_pub_;
  rclcpp::TimerBase::SharedPtr publish_timer_;
  std::thread spin_thread_;

  AttitudeCallback attitude_cb_;
  RobotStatusCallback status_cb_;
  RobotStatus robot_status_;

  std::timed_mutex mutex_;
  bool running_{false};
  bool has_feedback_{false};
  bool has_command_{false};

  // Published /fire_command convention: yaw left positive, pitch down
  // positive, radians.
  float command_yaw_rad_{0.0F};
  float command_pitch_rad_{0.0F};
  bool command_fire_{false};
  std::vector<float> last_angles_deg_;
  float feedback_yaw_rad_{0.0F};
  float feedback_pitch_rad_{0.0F};

  using Clock = std::chrono::steady_clock;
  Clock::time_point feedback_arrival_{};
  Clock::time_point command_arrival_{};

  double command_timeout_s_{0.15};
  double feedback_timeout_s_{0.15};
  double publish_rate_hz_{100.0};
  float idle_yaw_rad_{0.0F};
  float idle_pitch_rad_{0.0F};
};

#endif
