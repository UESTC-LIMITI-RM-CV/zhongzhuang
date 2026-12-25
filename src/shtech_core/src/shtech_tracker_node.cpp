// 参考工程核心跟踪 + 瞄准的适配节点（单节点跑完 量测 -> 跟踪 -> 选板 -> 弹道 -> 瞄准指令）
//
// 结构（一套工程，不是两套并存）：
//   你的识别(含角点精修) -> /detector/armors
//        └─ 本节点：TF 转 odom -> 参考工程 Tracker(IESEKF + 装甲板 KF + 双模型切换)
//                  -> 参考工程 predict_closest_armor(预测命中时刻最近的那块板)
//                  -> 弹道解算 -> /aim_solver/aim_command
//   你的 fire_control 消费 AimCommand + /gimbal/global_angle -> FireCommand
//   sendmsg 将 AimCommand 适配为 ROS2 /fire_command
//
// 与旧 armor_tracker / choose_Armor / aim_command 的关系：本节点完全替代它们三个，
// 消息类型/话题/字段语义保持一致，所以 fire_control / sendmsg 保持独立。
//
// 坐标换算（参考工程内部约定 vs 本工程 odom）：
//   参考内部: X 左 / Y 前 / Z 下；内部 yaw 右转正、pitch 抬头正
//   本工程  : x 前 / y 左 / z 上；odom yaw 左转正、elevation 抬头正
//   跟踪量测映射： yaw_r = pi/2 - yaw_odom （见 toCoreMeasurement）
//   瞄准输出用 odom 弹道公式直接算（不再套参考的 atan2(-x,y)），避免符号反转。
#include <rclcpp/rclcpp.hpp>

#include <builtin_interfaces/msg/time.hpp>
#include <geometry_msgs/msg/pose_stamped.hpp>
#include <std_msgs/msg/header.hpp>
#include <std_srvs/srv/trigger.hpp>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2/LinearMath/Vector3.h>
#include <tf2/time.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <limits>
#include <memory>
#include <string>
#include <vector>

#include <Eigen/Dense>

#include "auto_aim_interfaces/msg/aim_command.hpp"
#include "auto_aim_interfaces/msg/armors.hpp"
#include "auto_aim_interfaces/msg/selected_armor.hpp"
#include "auto_aim_interfaces/msg/target.hpp"
#include "auto_aim_interfaces/msg/tracker_info.hpp"
#include "shtech_core/Tracker.hpp"

namespace shtech_core
{

struct ObservedArmor
{
  Eigen::Vector3d xyz{0.0, 0.0, 0.0};
  double yaw_odom{0.0};
  double distance_to_center{0.0};
  std::string number;
  std::string type;
};

class ShtechTrackerNode : public rclcpp::Node
{
public:
  ShtechTrackerNode() : Node("shtech_tracker")
  {
    // ---- 跟踪/输入 ----
    max_armor_distance_ = declare_parameter<double>("max_armor_distance", 10.0);
    target_frame_ = declare_parameter<std::string>("target_frame", "odom");
    armor_topic_ = declare_parameter<std::string>("armor_topic", "/detector/armors");
    target_topic_ = declare_parameter<std::string>("target_topic", "/tracker/target");
    info_topic_ = declare_parameter<std::string>("info_topic", "/tracker/info");
    selected_topic_ = declare_parameter<std::string>(
      "selected_topic", "/choose_Armor/selected_armor");
    temp_lost_time_s_ = declare_parameter<double>("temp_lost_time", 0.40);
    reset_after_gap_s_ = declare_parameter<double>("reset_after_gap", 0.30);

    // ---- 瞄准/弹道（默认值与 bringup/config/calib.yaml 的 aim_command 段一致） ----
    aim_topic_ = declare_parameter<std::string>("aim_topic", "/aim_solver/aim_command");
    gimbal_pitch_frame_ = declare_parameter<std::string>("gimbal_pitch_frame", "gimbal_pitch");
    bullet_speed_ = declare_parameter<double>("bullet_speed", 14.0);
    muzzle_x_ = declare_parameter<double>("muzzle_x", 0.191176);
    muzzle_y_ = declare_parameter<double>("muzzle_y", 0.0);
    muzzle_z_ = declare_parameter<double>("muzzle_z", 0.0);
    gravity_ = declare_parameter<double>("gravity", 9.81);
    max_iterations_ = static_cast<int>(declare_parameter<int>("max_iterations", 5));
    external_delay_ = std::max(
      0.0, declare_parameter<double>("serial_delay", 0.0) +
      declare_parameter<double>("gimbal_delay", 0.0) +
      declare_parameter<double>("fire_delay", 0.0));
    max_target_age_ = declare_parameter<double>("max_target_age", 0.12);

    if (temp_lost_time_s_ <= 0.0) temp_lost_time_s_ = 0.40;
    if (reset_after_gap_s_ <= 0.0) reset_after_gap_s_ = 0.30;
    if (bullet_speed_ <= 0.0) bullet_speed_ = 14.0;
    if (max_iterations_ <= 0) max_iterations_ = 5;

    tf_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);

    target_pub_ = create_publisher<auto_aim_interfaces::msg::Target>(
      target_topic_, rclcpp::SensorDataQoS());
    aim_pub_ = create_publisher<auto_aim_interfaces::msg::AimCommand>(aim_topic_, 10);
    info_pub_ = create_publisher<auto_aim_interfaces::msg::TrackerInfo>(info_topic_, 10);
    // 兼容旧可视化：armor_debug_view / choose_Armor_marker 订阅这个话题，
    // 原来由 choose_Armor 节点发布，这里由本节点补上（不影响控制链路）。
    selected_pub_ = create_publisher<auto_aim_interfaces::msg::SelectedArmor>(
      selected_topic_, 10);

    armors_sub_ = create_subscription<auto_aim_interfaces::msg::Armors>(
      armor_topic_, rclcpp::SensorDataQoS(),
      std::bind(&ShtechTrackerNode::armorsCallback, this, std::placeholders::_1));

    reset_srv_ = create_service<std_srvs::srv::Trigger>(
      "/tracker/reset",
      [this](const std_srvs::srv::Trigger::Request::SharedPtr,
      std_srvs::srv::Trigger::Response::SharedPtr response) {
        tracker_.force_idle();
        tracked_number_.clear();
        has_measurement_ = false;
        response->success = true;
        RCLCPP_INFO(get_logger(), "Tracker reset");
      });
    change_srv_ = create_service<std_srvs::srv::Trigger>(
      "/tracker/change",
      [this](const std_srvs::srv::Trigger::Request::SharedPtr,
      std_srvs::srv::Trigger::Response::SharedPtr response) {
        tracked_number_.clear();
        response->success = true;
      });

    RCLCPP_INFO(
      get_logger(),
      "shtech_tracker(AimCore) started: %s -> %s + %s (参考工程 Tracker + 弹道瞄准)",
      armor_topic_.c_str(), target_topic_.c_str(), aim_topic_.c_str());
    RCLCPP_INFO(
      get_logger(),
      "bullet_speed=%.2f muzzle=(%.3f, %.3f, %.3f) external_delay=%.3f",
      bullet_speed_, muzzle_x_, muzzle_y_, muzzle_z_, external_delay_);
  }

private:
  using TP = predict::Tracker::TP;

  // ---------------- 参数 ----------------
  double max_armor_distance_;
  std::string target_frame_;
  std::string armor_topic_;
  std::string target_topic_;
  std::string info_topic_;
  std::string selected_topic_;
  double temp_lost_time_s_;
  double reset_after_gap_s_;

  std::string aim_topic_;
  std::string gimbal_pitch_frame_;
  double bullet_speed_;
  double muzzle_x_;
  double muzzle_y_;
  double muzzle_z_;
  double gravity_;
  int max_iterations_;
  double external_delay_;
  double max_target_age_;

  // ---------------- 核心算法 ----------------
  predict::Tracker tracker_;
  std::string tracked_number_;
  bool has_last_time_{false};
  rclcpp::Time last_time_;
  Eigen::Matrix<double, 4, 1> last_measurement_ = Eigen::Matrix<double, 4, 1>::Zero();
  Eigen::Vector3d last_meas_xyz_{0.0, 0.0, 0.0};
  double last_meas_yaw_odom_{0.0};
  bool has_measurement_{false};
  int frame_count_{0};

  // ---------------- ROS ----------------
  std::shared_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;
  rclcpp::Subscription<auto_aim_interfaces::msg::Armors>::SharedPtr armors_sub_;
  rclcpp::Publisher<auto_aim_interfaces::msg::Target>::SharedPtr target_pub_;
  rclcpp::Publisher<auto_aim_interfaces::msg::AimCommand>::SharedPtr aim_pub_;
  rclcpp::Publisher<auto_aim_interfaces::msg::TrackerInfo>::SharedPtr info_pub_;
  rclcpp::Publisher<auto_aim_interfaces::msg::SelectedArmor>::SharedPtr selected_pub_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr reset_srv_;
  rclcpp::Service<std_srvs::srv::Trigger>::SharedPtr change_srv_;

  static double limitRad(double a)
  {
    while (a > M_PI) a -= 2.0 * M_PI;
    while (a <= -M_PI) a += 2.0 * M_PI;
    return a;
  }

  // 机器人编号 -> 参考工程 tag_id（1-7 robot, 8 outpost, 9 base）
  static int tagIdFromNumber(const std::string & number)
  {
    if (number == "outpost") return 8;
    if (number == "base" || number == "base_big") return 9;
    if (number == "sentry") return 7;
    if (!number.empty() && number[0] >= '1' && number[0] <= '9') return number[0] - '0';
    return 0;
  }

  // odom 观测 -> 参考工程内部量测 [y_r, x_r, z_r, yaw_r]
  static Eigen::Matrix<double, 4, 1> toCoreMeasurement(const ObservedArmor & a)
  {
    Eigen::Matrix<double, 4, 1> m;
    m << a.xyz.y(), a.xyz.x(), a.xyz.z(), limitRad(M_PI_2 - a.yaw_odom);
    return m;
  }

  bool transformArmorsToOdom(
    const auto_aim_interfaces::msg::Armors & armors_msg,
    std::vector<ObservedArmor> & out)
  {
    out.clear();
    out.reserve(armors_msg.armors.size());

    for (const auto & armor : armors_msg.armors) {
      geometry_msgs::msg::PoseStamped in;
      in.header = armors_msg.header;
      in.pose = armor.pose;

      geometry_msgs::msg::Pose pose_odom;
      try {
        pose_odom = tf_buffer_->transform(in, target_frame_).pose;
      } catch (const tf2::ExtrapolationException &) {
        in.header.stamp = builtin_interfaces::msg::Time();
        try {
          pose_odom = tf_buffer_->transform(in, target_frame_).pose;
          RCLCPP_WARN_THROTTLE(
            get_logger(), *get_clock(), 2000,
            "Armor TF unavailable at image time; using latest TF");
        } catch (const tf2::TransformException & ex) {
          RCLCPP_WARN_THROTTLE(
            get_logger(), *get_clock(), 2000, "Armor transform failed: %s", ex.what());
          return false;
        }
      } catch (const tf2::TransformException & ex) {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 2000, "Armor transform failed: %s", ex.what());
        return false;
      }

      if (std::abs(pose_odom.position.z) > 1.2 ||
        Eigen::Vector2d(pose_odom.position.x, pose_odom.position.y).norm() > max_armor_distance_)
      {
        continue;
      }

      ObservedArmor a;
      a.xyz = Eigen::Vector3d(
        pose_odom.position.x, pose_odom.position.y, pose_odom.position.z);
      const auto & q = pose_odom.orientation;
      a.yaw_odom = std::atan2(
        2.0 * (q.w * q.z + q.x * q.y),
        1.0 - 2.0 * (q.y * q.y + q.z * q.z));
      a.distance_to_center = armor.distance_to_image_center;
      a.number = armor.number;
      a.type = armor.type;
      out.push_back(a);
    }
    return true;
  }

  // ---------------- 瞄准：参考工程 predict_closest_armor 的 odom 版本 ----------------
  // 预测"命中时刻(t_go)最近的那块装甲板"。参考工程在内部约定里算，这里换到 odom：
  //   armor = center - r*(cos(phase), sin(phase))，i%2 决定第二圈半径/高度差
  //   phase = yaw_odom + i*pi/2
  Eigen::Vector3d predictClosestArmor(
    double delay, int armor_num, int & armor_index, double & center_yaw) const
  {
    const auto & t = tracker_.get_target();
    const auto & s = t.tracked_state;

    // 参考状态 -> odom
    const Eigen::Vector3d center(s(2, 0), s(0, 0), s(4, 0));
    const Eigen::Vector3d vel(s(3, 0), s(1, 0), s(5, 0));
    const double yaw_odom = M_PI_2 - s(6, 0);
    const double vyaw_odom = -s(7, 0);
    const double r1 = s(8, 0);
    const double r2 = s(8, 0) + s(9, 0);
    const double dz = s(10, 0);

    const Eigen::Vector3d center_pred = center + vel * delay;
    const double yaw_pred = yaw_odom + vyaw_odom * delay;
    center_yaw = limitRad(yaw_pred);

    double best_dist = std::numeric_limits<double>::max();
    Eigen::Vector3d best{0.0, 0.0, 0.0};
    int best_idx = 0;
    for (int i = 0; i < armor_num; ++i) {
      const double phase = limitRad(yaw_pred + i * 2.0 * M_PI / armor_num);
      const bool alternate = (armor_num == 4) && (i % 2 != 0);
      const double radius = alternate ? r2 : r1;
      if (!(radius > 1e-3)) {
        continue;
      }
      Eigen::Vector3d pos;
      pos.x() = center_pred.x() - radius * std::cos(phase);
      pos.y() = center_pred.y() - radius * std::sin(phase);
      pos.z() = center_pred.z() + (alternate ? dz : 0.0);

      const double dist = std::hypot(pos.x(), pos.y());
      if (dist < best_dist) {
        best_dist = dist;
        best = pos;
        best_idx = i;
      }
    }
    armor_index = best_idx;
    return best;
  }

  bool preferArmorModel() const
  {
    const auto & target = tracker_.get_target();
    // Reference Planner falls back to the armor model until the vehicle model
    // has seen enough plate transitions. This is the low-speed path and avoids
    // switching between the four predicted plates on small yaw perturbations.
    return target.updating_model_type == predict::UpdatingModelType::ARMOR_MODEL ||
           !target.vehicle_model_trust;
  }

  Eigen::Vector3d predictAimArmor(
    double delay, int armor_num, int & armor_index, double & plate_yaw,
    bool & armor_model) const
  {
    const auto & target = tracker_.get_target();
    armor_model = preferArmorModel();
    if (!armor_model) {
      return predictClosestArmor(delay, armor_num, armor_index, plate_yaw);
    }

    armor_index = 0;
    const auto & x = target.armor_x_state;
    const auto & y = target.armor_y_state;
    const auto & z = target.armor_z_state;
    const auto & yaw = target.yaw_state;
    plate_yaw = limitRad(M_PI_2 - (yaw(0, 0) + yaw(1, 0) * delay));
    return {
      x(0, 0) + x(1, 0) * delay,
      y(0, 0) + y(1, 0) * delay,
      z(0, 0) + z(1, 0) * delay,
    };
  }

  // 枪口在 odom 下的位置：TF(odom <- gimbal_pitch) 平移 + 旋转后的枪口偏移
  bool getMuzzlePosition(geometry_msgs::msg::Point & muzzle)
  {
    try {
      const auto transform = tf_buffer_->lookupTransform(
        target_frame_, gimbal_pitch_frame_, tf2::TimePointZero);

      tf2::Quaternion rotation;
      tf2::fromMsg(transform.transform.rotation, rotation);
      const tf2::Vector3 offset(muzzle_x_, muzzle_y_, muzzle_z_);
      const tf2::Vector3 rotated = tf2::quatRotate(rotation, offset);

      muzzle.x = transform.transform.translation.x + rotated.x();
      muzzle.y = transform.transform.translation.y + rotated.y();
      muzzle.z = transform.transform.translation.z + rotated.z();
      return true;
    } catch (const tf2::TransformException & ex) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000, "muzzle TF failed: %s", ex.what());
      return false;
    }
  }

  void publishInvalidAim(const std_msgs::msg::Header & header)
  {
    auto_aim_interfaces::msg::AimCommand out;
    out.header = header;
    out.header.stamp = this->now();
    out.valid = false;
    out.target_id = tracked_number_;
    out.bullet_speed = bullet_speed_;
    aim_pub_->publish(out);
  }

  void publishAim(
    const std_msgs::msg::Header & header, const rclcpp::Time & time,
    double state_age, int armor_num)
  {
    const auto & target = tracker_.get_target();
    const auto & s = target.tracked_state;
    if (!s.allFinite()) {
      publishInvalidAim(header);
      return;
    }
    if (state_age < -0.05 || state_age > max_target_age_) {
      publishInvalidAim(header);
      return;
    }

    geometry_msgs::msg::Point muzzle;
    if (!getMuzzlePosition(muzzle)) {
      publishInvalidAim(header);
      return;
    }

    double flight_time = 0.0;
    double total_delay = external_delay_;
    Eigen::Vector3d predicted{0.0, 0.0, 0.0};
    int armor_index = 0;
    double center_yaw = 0.0;
    bool armor_model = true;
    double yaw = 0.0;
    double pitch = 0.0;
    double dx = 0.0, dy = 0.0, dz = 0.0, horizontal = 0.0;

    // 先粗估一次飞行时间做初值（参考工程同样用水平距离/bullet_speed 起步）
    {
      const Eigen::Vector3d rough = predictAimArmor(
        state_age + external_delay_, armor_num, armor_index, center_yaw, armor_model);
      const double h = std::hypot(rough.x() - muzzle.x, rough.y() - muzzle.y);
      flight_time = h / bullet_speed_;
      total_delay = flight_time + external_delay_;
    }

    for (int i = 0; i < max_iterations_; ++i) {
      predicted = predictAimArmor(
        state_age + total_delay, armor_num, armor_index, center_yaw, armor_model);
      dx = predicted.x() - muzzle.x;
      dy = predicted.y() - muzzle.y;
      dz = predicted.z() - muzzle.z;
      horizontal = std::hypot(dx, dy);
      if (horizontal < 1e-4) {
        publishInvalidAim(header);
        return;
      }

      yaw = std::atan2(dy, dx);
      // 重力补偿：抬头为正
      pitch = std::atan2(dz + 0.5 * gravity_ * flight_time * flight_time, horizontal);

      const double cos_pitch = std::cos(pitch);
      if (std::abs(cos_pitch) < 1e-4) {
        publishInvalidAim(header);
        return;
      }
      const double next_flight = horizontal / (bullet_speed_ * cos_pitch);
      if (!std::isfinite(next_flight) || next_flight <= 0.0) {
        publishInvalidAim(header);
        return;
      }
      if (std::abs(next_flight - flight_time) < 1e-5) {
        flight_time = next_flight;
        total_delay = flight_time + external_delay_;
        break;
      }
      flight_time = next_flight;
      total_delay = flight_time + external_delay_;
    }

    // 用收敛后的飞行时间再算一次，保证 predicted / yaw / pitch 三者一致
    predicted = predictAimArmor(
      state_age + total_delay, armor_num, armor_index, center_yaw, armor_model);
    dx = predicted.x() - muzzle.x;
    dy = predicted.y() - muzzle.y;
    dz = predicted.z() - muzzle.z;
    horizontal = std::hypot(dx, dy);
    if (horizontal < 1e-4) {
      publishInvalidAim(header);
      return;
    }
    yaw = std::atan2(dy, dx);
    pitch = std::atan2(dz + 0.5 * gravity_ * flight_time * flight_time, horizontal);

    auto_aim_interfaces::msg::AimCommand out;
    out.header = header;
    out.header.stamp = this->now();
    out.valid = true;
    out.target_id = tracked_number_;
    out.armor_index = armor_index;
    out.predicted_position = [&]() {
        geometry_msgs::msg::Point p;
        p.x = predicted.x();
        p.y = predicted.y();
        p.z = predicted.z();
        return p;
      }();
    out.yaw = yaw;
    out.pitch = pitch;
    out.distance = std::sqrt(dx * dx + dy * dy + dz * dz);
    out.flight_time = flight_time;
    out.bullet_speed = bullet_speed_;
    aim_pub_->publish(out);

    RCLCPP_INFO_THROTTLE(
      get_logger(), *get_clock(), 1000,
      "aim: target=%s model=%s plate=%d yaw=%.4f pitch=%.4f t=%.3fs age=%.3fs",
      out.target_id.c_str(), armor_model ? "ARMOR" : "VEHICLE",
      armor_index, yaw, pitch, flight_time, state_age);
    (void)time;
  }

  void armorsCallback(const auto_aim_interfaces::msg::Armors::SharedPtr armors_msg)
  {
    const rclcpp::Time time(armors_msg->header.stamp);
    if (has_last_time_ && time <= last_time_) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "Ignoring out-of-order armor frame: %.6f <= %.6f",
        time.seconds(), last_time_.seconds());
      return;
    }

    // 断帧重建：必须把 Tracker 打回 IDLE，否则新目标会被喂进旧 EKF
    if (has_last_time_ && (time - last_time_).seconds() > reset_after_gap_s_) {
      tracker_.force_idle();
      tracked_number_.clear();
      has_measurement_ = false;
    }

    std::vector<ObservedArmor> armors;
    if (!transformArmorsToOdom(*armors_msg, armors)) {
      return;
    }

    const TP tp{std::chrono::duration_cast<TP::duration>(
      std::chrono::nanoseconds(time.nanoseconds()))};

    const bool idle =
      (tracker_.get_tracker_state() == predict::TrackingState::IDLE) ||
      tracked_number_.empty();
    if (idle) {
      if (armors.empty()) {
        auto_aim_interfaces::msg::Target msg;
        msg.header = armors_msg->header;
        msg.header.frame_id = target_frame_;
        msg.tracking = false;
        target_pub_->publish(msg);
        publishInvalidAim(armors_msg->header);
        last_time_ = time;
        has_last_time_ = true;
        return;
      }
      const ObservedArmor * best = &armors.front();
      for (const auto & a : armors) {
        if (a.distance_to_center < best->distance_to_center) {
          best = &a;
        }
      }
      tracked_number_ = best->number;
    }

    std::vector<const ObservedArmor *> same_id;
    for (const auto & a : armors) {
      if (a.number == tracked_number_) {
        same_id.push_back(&a);
        if (same_id.size() >= 2) {
          break;
        }
      }
    }
    const int same_id_count = static_cast<int>(same_id.size());

    Eigen::Matrix<double, 4, 1> measurement = last_measurement_;
    bool have_new_measurement = false;
    if (same_id_count > 0) {
      const ObservedArmor * main_armor = same_id.front();
      if (has_measurement_) {
        double best_d = std::numeric_limits<double>::max();
        for (const auto * a : same_id) {
          const double d = (a->xyz - last_meas_xyz_).squaredNorm();
          if (d < best_d) {
            best_d = d;
            main_armor = a;
          }
        }
      }
      measurement = toCoreMeasurement(*main_armor);
      last_meas_xyz_ = main_armor->xyz;
      last_meas_yaw_odom_ = main_armor->yaw_odom;
      have_new_measurement = true;
    }

    if (tracker_.get_tracker_state() == predict::TrackingState::IDLE) {
      if (!have_new_measurement) {
        last_time_ = time;
        has_last_time_ = true;
        return;
      }
      TP tp_copy = tp;
      tracker_.reset_target(measurement, tp_copy);
    } else {
      frame_count_++;
      if (frame_count_ % 32 == 0) {
        const double dt_now = tracker_.get_dt();
        if (dt_now > 1e-4) {
          tracker_.set_temp_lost_threshold(
            std::max(1, static_cast<int>(std::lround(temp_lost_time_s_ / dt_now))));
        }
      }
      TP tp_copy = tp;
      tracker_.track(
        measurement, measurement, same_id_count, tagIdFromNumber(tracked_number_),
        tp_copy, 0.0);
    }

    if (have_new_measurement) {
      last_measurement_ = measurement;
      has_measurement_ = true;
    }

    publishTarget(*armors_msg, time);
    publishInfo(*armors_msg);

    // 瞄准指令：只在稳定跟踪时有效
    const auto state = tracker_.get_tracker_state();
    const double state_age = std::max(0.0, (this->now() - time).seconds());
    if (state == predict::TrackingState::TRACKING ||
      state == predict::TrackingState::TEMP_LOST)
    {
      publishAim(armors_msg->header, time, state_age, 4);
    } else {
      publishInvalidAim(armors_msg->header);
    }
    publishSelected(armors_msg->header, time, state_age);

    last_time_ = time;
    has_last_time_ = true;
  }

  // 兼容旧可视化：把"当前瞄准的那块板"按旧 choose_Armor 的语义发布出去，
  // 这样 armor_debug_view / choose_Armor_marker 不用改就能继续显示。
  void publishSelected(
    const std_msgs::msg::Header & header, const rclcpp::Time & time, double state_age)
  {
    auto_aim_interfaces::msg::SelectedArmor out;
    out.header = header;
    out.header.stamp = time;
    out.header.frame_id = target_frame_;
    out.target_id = tracked_number_;

    const auto & s = tracker_.get_target().tracked_state;
    const auto state = tracker_.get_tracker_state();
    const bool tracking =
      (state == predict::TrackingState::TRACKING) ||
      (state == predict::TrackingState::TEMP_LOST);

    if (!tracking || !s.allFinite()) {
      out.valid = false;
      selected_pub_->publish(out);
      return;
    }

    int armor_index = 0;
    double center_yaw = 0.0;
    bool armor_model = true;
    const Eigen::Vector3d pos = predictAimArmor(
      std::max(0.0, state_age), 4, armor_index, center_yaw, armor_model);
    const int armors_num = armor_model ? 1 : 4;
    const double plate_yaw = armor_model ?
      center_yaw : limitRad(center_yaw + armor_index * (2.0 * M_PI / armors_num));

    out.valid = true;
    out.armor_index = armor_index;
    out.armors_num = armors_num;
    out.pose.position.x = pos.x();
    out.pose.position.y = pos.y();
    out.pose.position.z = pos.z();
    tf2::Quaternion q;
    q.setRPY(0.0, 0.0, plate_yaw);
    out.pose.orientation = tf2::toMsg(q);
    out.predicted_yaw = plate_yaw;
    out.priority = 0.0;
    selected_pub_->publish(out);
  }

  void publishTarget(
    const auto_aim_interfaces::msg::Armors & armors_msg, const rclcpp::Time & time)
  {
    const auto & target = tracker_.get_target();
    auto_aim_interfaces::msg::Target msg;
    msg.header.stamp = time;
    msg.header.frame_id = target_frame_;
    msg.id = tracked_number_;

    const bool tracking =
      (target.predictor_state == predict::TrackingState::TRACKING) ||
      (target.predictor_state == predict::TrackingState::TEMP_LOST);
    msg.tracking = tracking;
    if (!tracking) {
      target_pub_->publish(msg);
      return;
    }

    const auto & s = target.tracked_state;
    if (preferArmorModel()) {
      const auto & x = target.armor_x_state;
      const auto & y = target.armor_y_state;
      const auto & z = target.armor_z_state;
      const auto & yaw = target.yaw_state;
      if (!x.allFinite() || !y.allFinite() || !z.allFinite() || !yaw.allFinite()) {
        msg.tracking = false;
        target_pub_->publish(msg);
        return;
      }

      msg.armors_num = 1;
      msg.position.x = x(0, 0);
      msg.position.y = y(0, 0);
      msg.position.z = z(0, 0);
      msg.velocity.x = x(1, 0);
      msg.velocity.y = y(1, 0);
      msg.velocity.z = z(1, 0);
      msg.yaw = limitRad(M_PI_2 - yaw(0, 0));
      msg.v_yaw = -yaw(1, 0);
      target_pub_->publish(msg);
      return;
    }

    if (!s.allFinite()) {
      msg.tracking = false;
      target_pub_->publish(msg);
      return;
    }

    // 参考工程整车模型对所有目标都是 4 板 90° 相位
    msg.armors_num = 4;
    msg.position.x = s(2, 0);
    msg.position.y = s(0, 0);
    msg.position.z = s(4, 0);
    msg.velocity.x = s(3, 0);
    msg.velocity.y = s(1, 0);
    msg.velocity.z = s(5, 0);
    msg.yaw = limitRad(M_PI_2 - s(6, 0));
    msg.v_yaw = -s(7, 0);
    msg.radius_1 = s(8, 0);
    msg.radius_2 = s(8, 0) + s(9, 0);
    msg.dz = s(10, 0);
    target_pub_->publish(msg);
    (void)armors_msg;
  }

  void publishInfo(const auto_aim_interfaces::msg::Armors & armors_msg)
  {
    auto_aim_interfaces::msg::TrackerInfo info;
    const auto & s = tracker_.get_target().tracked_state;
    info.position_diff = has_measurement_ ?
      (last_meas_xyz_ - Eigen::Vector3d(s(2, 0), s(0, 0), s(4, 0))).norm() :
      std::numeric_limits<double>::quiet_NaN();
    info.yaw_diff = has_measurement_ ?
      std::abs(limitRad(last_meas_yaw_odom_ - limitRad(M_PI_2 - s(6, 0)))) :
      std::numeric_limits<double>::quiet_NaN();
    info.position.x = last_meas_xyz_.x();
    info.position.y = last_meas_xyz_.y();
    info.position.z = last_meas_xyz_.z();
    info.yaw = last_meas_yaw_odom_;
    (void)armors_msg;
    info_pub_->publish(info);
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
