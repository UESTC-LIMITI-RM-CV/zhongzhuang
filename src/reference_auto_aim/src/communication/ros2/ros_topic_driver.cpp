#include "ros_topic_driver.hpp"

#include <cmath>
#include <cstdio>
#include <stdexcept>

namespace
{
bool finite_attitude(const interface::msg::GimbalFeedback & data)
{
  return std::isfinite(data.x) && std::isfinite(data.y) && std::isfinite(data.z);
}

EnemyColor parse_enemy_color(const std::string & value)
{
  if (value == "red" || value == "RED" || value == "0") {
    return EnemyColor::RED;
  }
  if (value == "blue" || value == "BLUE" || value == "1") {
    return EnemyColor::BLUE;
  }
  throw std::invalid_argument("enemy_color must be red or blue");
}
}  // namespace

RosTopicDriver::RosTopicDriver(int argc, char ** argv)
{
  for (int i = 0; i < argc; ++i) {
    arguments_.emplace_back(argv[i]);
  }
  if (arguments_.empty()) {
    arguments_.emplace_back("reference_aim_topic_bridge");
  }
}

RosTopicDriver::~RosTopicDriver()
{
  close();
}

bool RosTopicDriver::init()
{
  try {
    context_ = std::make_shared<rclcpp::Context>();
    std::vector<const char *> argv;
    argv.reserve(arguments_.size());
    for (const auto & argument : arguments_) {
      argv.push_back(argument.c_str());
    }
    context_->init(static_cast<int>(argv.size()), argv.data());

    node_ = std::make_shared<rclcpp::Node>(
      "reference_aim_topic_bridge", rclcpp::NodeOptions().context(context_));
    const auto feedback_topic = node_->declare_parameter<std::string>(
      "feedback_topic", "/gimbal_feedback");
    const auto fire_topic = node_->declare_parameter<std::string>(
      "fire_topic", "/fire_command");
    command_timeout_s_ = node_->declare_parameter<double>("command_timeout_s", 0.15);
    feedback_timeout_s_ = node_->declare_parameter<double>("feedback_timeout_s", 0.15);
    publish_rate_hz_ = node_->declare_parameter<double>("publish_rate_hz", 100.0);
    idle_yaw_rad_ = static_cast<float>(node_->declare_parameter<double>("idle_yaw", 0.0));
    idle_pitch_rad_ = static_cast<float>(node_->declare_parameter<double>("idle_pitch", 0.0));
    if (!std::isfinite(command_timeout_s_) || command_timeout_s_ <= 0.0 ||
      !std::isfinite(feedback_timeout_s_) || feedback_timeout_s_ <= 0.0 ||
      !std::isfinite(publish_rate_hz_) || publish_rate_hz_ <= 0.0)
    {
      throw std::invalid_argument("topic bridge timeout and rate parameters must be positive");
    }

    robot_status_.program_mode = ProgramMode::AUTO_AIM;
    robot_status_.enemy_color = parse_enemy_color(
      node_->declare_parameter<std::string>("enemy_color", "red"));
    robot_status_.robot_speed_mps = static_cast<float>(
      node_->declare_parameter<double>("bullet_speed", 12.2));

    fire_pub_ = node_->create_publisher<interface::msg::FireCommand>(
      fire_topic, rclcpp::QoS(10));
    gimbal_sub_ = node_->create_subscription<interface::msg::GimbalFeedback>(
      feedback_topic, rclcpp::QoS(10),
      [this](interface::msg::GimbalFeedback::ConstSharedPtr message) {
        on_gimbal_feedback(message);
      });
    publish_timer_ = node_->create_wall_timer(
      std::chrono::duration<double>(1.0 / publish_rate_hz_),
      [this]() {publish_timer_callback();});

    rclcpp::ExecutorOptions executor_options;
    executor_options.context = context_;
    executor_ = std::make_shared<rclcpp::executors::SingleThreadedExecutor>(
      executor_options);
    executor_->add_node(node_);
    RCLCPP_INFO(
      node_->get_logger(), "reference algorithm topics: %s -> %s",
      feedback_topic.c_str(), fire_topic.c_str());
    return true;
  } catch (const std::exception & error) {
    std::fprintf(stderr, "[RosTopicDriver] init failed: %s\n", error.what());
    close();
    return false;
  }
}

void RosTopicDriver::start()
{
  std::lock_guard<std::timed_mutex> lock(mutex_);
  if (running_) {
    return;
  }
  if (!executor_ || !context_ || !context_->is_valid()) {
    throw std::logic_error("initialize the ROS topic bridge before start");
  }
  running_ = true;
  if (status_cb_) {
    status_cb_(robot_status_);
  }
  spin_thread_ = std::thread(
    [this]() {
      try {
        executor_->spin();
      } catch (const std::exception & error) {
        if (running_) {
          std::fprintf(stderr, "[RosTopicDriver] spin stopped: %s\n", error.what());
        }
      }
    });
}

void RosTopicDriver::close()
{
  bool was_running = false;
  interface::msg::FireCommand final_output;
  {
    std::lock_guard<std::timed_mutex> lock(mutex_);
    was_running = running_;
    running_ = false;
    if (was_running) {
      final_output = build_latest_locked(false);
    }
  }
  if (executor_) {
    executor_->cancel();
  }
  if (spin_thread_.joinable()) {
    spin_thread_.join();
  }
  // Publish the invalid state while the ROS context and publisher are still
  // alive so the serial bridge cannot retain an older fire permission.
  if (was_running && fire_pub_) {
    fire_pub_->publish(final_output);
  }
  if (context_ && context_->is_valid()) {
    context_->shutdown("reference algorithm stopped");
  }
  executor_.reset();
  gimbal_sub_.reset();
  publish_timer_.reset();
  fire_pub_.reset();
  node_.reset();
  context_.reset();
}

void RosTopicDriver::on_gimbal_feedback(
  const interface::msg::GimbalFeedback::ConstSharedPtr message)
{
  if (!message || !finite_attitude(*message)) {
    return;
  }

  {
    std::lock_guard<std::timed_mutex> lock(mutex_);
    feedback_yaw_rad_ = message->z;
    feedback_pitch_rad_ = message->y;
    feedback_arrival_ = Clock::now();
    has_feedback_ = true;
  }

  // Serial protocol: yaw-left/pitch-down positive. Reference algorithm:
  // yaw-right/pitch-up positive, expressed in degrees.
  const Attitude attitude(
    static_cast<float>(-message->z * kRadToDeg),
    static_cast<float>(-message->y * kRadToDeg),
    static_cast<float>(message->x * kRadToDeg));
  if (attitude_cb_) {
    attitude_cb_(attitude);
  }
  if (status_cb_) {
    status_cb_(robot_status_);
  }
}

void RosTopicDriver::transmit_cmd(
  float yaw, float pitch,
  float yaw_spd, float pitch_spd,
  float yaw_acc, float pitch_acc,
  float dist, uint8_t shoot, uint8_t target_id)
{
  if (!std::isfinite(yaw) || !std::isfinite(pitch) ||
    !std::isfinite(yaw_spd) || !std::isfinite(pitch_spd) ||
    !std::isfinite(yaw_acc) || !std::isfinite(pitch_acc) ||
    !std::isfinite(dist) || shoot > 3 || target_id > 9)
  {
    return;
  }

  std::lock_guard<std::timed_mutex> lock(mutex_);
  if (!running_) {
    return;
  }

  // TimedSerial supplies the reference algorithm's absolute gimbal angle in
  // degrees: yaw right-positive / pitch up-positive. The final output uses
  // left-positive yaw and down-positive pitch, radians, as required by the
  // original controller convention.
  command_yaw_rad_ = static_cast<float>(-yaw * kDegToRad);
  command_pitch_rad_ = static_cast<float>(-pitch * kDegToRad);
  command_fire_ = shoot != 0 && target_id != 0;
  command_arrival_ = Clock::now();
  has_command_ = true;
  last_angles_deg_ = {yaw, pitch, yaw_spd, pitch_spd, yaw_acc, pitch_acc, dist,
    static_cast<float>(shoot), static_cast<float>(target_id)};
}

void RosTopicDriver::publish_timer_callback()
{
  interface::msg::FireCommand output;
  {
    std::lock_guard<std::timed_mutex> lock(mutex_);
    if (!running_) {
      return;
    }
    const auto now = Clock::now();
    const bool command_fresh = has_command_ &&
      std::chrono::duration<double>(now - command_arrival_).count() <= command_timeout_s_;
    const bool feedback_fresh = has_feedback_ &&
      std::chrono::duration<double>(now - feedback_arrival_).count() <= feedback_timeout_s_;
    output = build_latest_locked(command_fresh && feedback_fresh);
  }

  // DDS publication must not hold the mutex used by TimedSerial::transmit_cmd.
  // The message is a complete snapshot, so the lock ends before publish().
  if (fire_pub_) {
    fire_pub_->publish(output);
  }
}

interface::msg::FireCommand RosTopicDriver::build_latest_locked(
  bool command_valid) const
{
  interface::msg::FireCommand output{};
  if (has_command_) {
    output.tar_yaw = command_yaw_rad_;
    output.tar_pitch = command_pitch_rad_;
  } else {
    output.tar_yaw = idle_yaw_rad_;
    output.tar_pitch = idle_pitch_rad_;
  }
  const bool allow_fire = command_valid && has_command_ && command_fire_ &&
    std::isfinite(output.tar_yaw) && std::isfinite(output.tar_pitch);
  output.fire_allowed = allow_fire ? 1U : 0U;
  output.fire = allow_fire ? 1U : 0U;
  return output;
}
