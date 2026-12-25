// Copyright (C) 2022 ChenJun
// Copyright (C) 2024 Zheng Yu
// Licensed under the MIT License.

#include "armor_tracker/tracker_node.hpp"

// STD
#include <cmath>
#include <functional>
#include <memory>
#include <vector>

#include <Eigen/Dense>

#include "armor_tracker/tracker_types.hpp"

namespace rm_auto_aim
{
ArmorTrackerNode::ArmorTrackerNode(const rclcpp::NodeOptions & options)
: Node("armor_tracker", options)
{
  RCLCPP_INFO(this->get_logger(), "Starting TrackerNode!");

  // Maximum allowable armor distance in the XOY plane
  max_armor_distance_ = this->declare_parameter("max_armor_distance", 10.0);

  // ---- 跟踪器参数：全部通过 TrackerConfig 传给算法层 ----
  TrackerConfig config;
  config.max_match_distance = this->declare_parameter("tracker.max_match_distance", 0.25);
  config.max_match_yaw_diff = this->declare_parameter("tracker.max_match_yaw_diff", 1.2);
  config.max_linear_speed = this->declare_parameter("tracker.max_linear_speed", 8.0);
  config.max_yaw_speed = this->declare_parameter("tracker.max_yaw_speed", 12.0 * M_PI);
  config.min_radius = this->declare_parameter("tracker.min_radius", 0.12);
  config.max_radius = this->declare_parameter("tracker.max_radius", 0.40);
  config.fixed_armors_num = static_cast<int>(
    this->declare_parameter("tracker.fixed_armors_num", 0));
  config.tracking_thres = static_cast<int>(
    this->declare_parameter("tracker.tracking_thres", 5));

  // 双模型
  config.enable_dual_model =
    this->declare_parameter("tracker.enable_dual_model", true);
  config.armor_model_threshold =
    this->declare_parameter("tracker.armor_model_threshold", 0.7);
  config.vehicle_model_threshold =
    this->declare_parameter("tracker.vehicle_model_threshold", 2.7);
  config.armor_jump_threshold =
    this->declare_parameter("tracker.armor_jump_threshold", 0.25);
  config.armor_jump_yaw_threshold =
    this->declare_parameter("tracker.armor_jump_yaw_threshold", 0.6);
  config.armor_model_match_distance =
    this->declare_parameter("tracker.armor_model_match_distance", 2.0);
  config.armor_model_q_position =
    this->declare_parameter("tracker.armor_model_q_position", 5.0);
  config.armor_model_q_yaw =
    this->declare_parameter("tracker.armor_model_q_yaw", 1.5);
  config.armor_model_r_position =
    this->declare_parameter("tracker.armor_model_r_position", 3e-4);
  config.armor_model_r_yaw =
    this->declare_parameter("tracker.armor_model_r_yaw", 3e-3);

  // 整车 EKF 的物理量测噪声
  config.use_physical_measurement_noise =
    this->declare_parameter("tracker.use_physical_measurement_noise", true);
  config.azimuth_std_deg =
    this->declare_parameter("tracker.azimuth_std_deg", 3.6);
  config.elevation_std_deg =
    this->declare_parameter("tracker.elevation_std_deg", 3.6);
  config.distance_std_ratio =
    this->declare_parameter("tracker.distance_std_ratio", 0.20);
  config.target_yaw_std_deg =
    this->declare_parameter("tracker.target_yaw_std_deg", 20.0);

  // 迭代 EKF
  config.iekf_iterations = static_cast<int>(
    this->declare_parameter("tracker.iekf_iterations", 1));
  config.iekf_stop_threshold =
    this->declare_parameter("tracker.iekf_stop_threshold", 1e-4);

  // 初始化
  config.init_radius = this->declare_parameter("tracker.init_radius", 0.20);

  // 参数合法性兜底，避免 0/负数把滤波器搞崩
  config.max_match_distance = std::max(0.05, config.max_match_distance);
  config.max_match_yaw_diff = std::max(0.2, config.max_match_yaw_diff);
  config.max_linear_speed = std::max(1.0, config.max_linear_speed);
  config.max_yaw_speed = std::max(1.0, config.max_yaw_speed);
  config.min_radius = std::max(0.05, config.min_radius);
  config.max_radius = std::max(config.min_radius, config.max_radius);
  config.init_radius = std::max(config.min_radius, std::min(config.max_radius, config.init_radius));
  if (config.iekf_iterations < 1) {
    config.iekf_iterations = 1;
  }
  if ((config.fixed_armors_num < 0) || (config.fixed_armors_num > 4)) {
    RCLCPP_WARN(
      this->get_logger(),
      "Invalid tracker.fixed_armors_num=%d, fallback to auto prior",
      config.fixed_armors_num);
    config.fixed_armors_num = 0;
  }

  tracker_ = std::make_unique<Tracker>(config);
  last_model_type_ = tracker_->modelType();

  RCLCPP_INFO(
    this->get_logger(),
    "Armors model: %s (%d)",
    config.fixed_armors_num == 0 ? "auto prior" : "fixed",
    config.fixed_armors_num);
  RCLCPP_INFO(
    this->get_logger(),
    "Dual model: %s (armor_thres=%.2f rad/s, vehicle_thres=%.2f rad/s, jump_thres=%.2f m)",
    config.enable_dual_model ? "enabled" : "disabled",
    config.armor_model_threshold, config.vehicle_model_threshold,
    config.armor_jump_threshold);
  RCLCPP_INFO(
    this->get_logger(),
    "Measurement noise: %s (azi=%.1f deg, ele=%.1f deg, dist=%.0f%%, yaw=%.1f deg), IEKF iters=%d",
    config.use_physical_measurement_noise ? "physical" : "legacy",
    config.azimuth_std_deg, config.elevation_std_deg,
    config.distance_std_ratio * 100.0, config.target_yaw_std_deg,
    config.iekf_iterations);

  lost_time_thres_ = this->declare_parameter("tracker.lost_time_thres", 0.3);
  max_prediction_dt_ = this->declare_parameter("tracker.max_prediction_dt", 0.10);
  reset_after_gap_ = this->declare_parameter("tracker.reset_after_gap", 0.30);
  max_prediction_dt_ = std::max(0.01, max_prediction_dt_);
  reset_after_gap_ = std::max(max_prediction_dt_, reset_after_gap_);


  // Reset tracker service
  using std::placeholders::_1;
  using std::placeholders::_2;
  using std::placeholders::_3;
  reset_tracker_srv_ = this->create_service<std_srvs::srv::Trigger>(
    "/tracker/reset", [this](
                        const std_srvs::srv::Trigger::Request::SharedPtr,
                        std_srvs::srv::Trigger::Response::SharedPtr response) {
      tracker_->tracker_state = Tracker::LOST;
      tracker_->tracked_id.clear();
      tracker_->target_state.setZero();
      response->success = true;
      RCLCPP_INFO(this->get_logger(), "Tracker reset!");
      return;
    });

  // Change target service
  change_target_srv_ = this->create_service<std_srvs::srv::Trigger>(
    "/tracker/change", [this](
                         const std_srvs::srv::Trigger::Request::SharedPtr,
                         std_srvs::srv::Trigger::Response::SharedPtr response) {
      tracker_->tracker_state = Tracker::CHANGE_TARGET;
      response->success = true;
      RCLCPP_INFO(this->get_logger(), "Target change!");
      return;
    });

  // TF listener. The armor callback evaluates TF directly instead of using
  // MessageFilter, whose exact-time buffering can drop newer camera frames
  // when the gimbal TF stream is momentarily behind.
  tf2_buffer_ = std::make_shared<tf2_ros::Buffer>(this->get_clock());
  tf2_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf2_buffer_);
  target_frame_ = this->declare_parameter("target_frame", "odom");
  armors_sub_ = this->create_subscription<auto_aim_interfaces::msg::Armors>(
    "/detector/armors", rclcpp::SensorDataQoS(),
    std::bind(&ArmorTrackerNode::armorsCallback, this, std::placeholders::_1));

  // Measurement publisher (for debug usage)
  info_pub_ = this->create_publisher<auto_aim_interfaces::msg::TrackerInfo>("/tracker/info", 10);

  // Publisher
  target_pub_ = this->create_publisher<auto_aim_interfaces::msg::Target>(
    "/tracker/target", rclcpp::SensorDataQoS());

  // Visualization Marker Publisher
  // See http://wiki.ros.org/rviz/DisplayTypes/Marker
  position_marker_.ns = "position";
  position_marker_.type = visualization_msgs::msg::Marker::SPHERE;
  position_marker_.scale.x = position_marker_.scale.y = position_marker_.scale.z = 0.1;
  position_marker_.color.a = 1.0;
  position_marker_.color.g = 1.0;
  linear_v_marker_.type = visualization_msgs::msg::Marker::ARROW;
  linear_v_marker_.ns = "linear_v";
  linear_v_marker_.scale.x = 0.03;
  linear_v_marker_.scale.y = 0.05;
  linear_v_marker_.color.a = 1.0;
  linear_v_marker_.color.r = 1.0;
  linear_v_marker_.color.g = 1.0;
  angular_v_marker_.type = visualization_msgs::msg::Marker::ARROW;
  angular_v_marker_.ns = "angular_v";
  angular_v_marker_.scale.x = 0.03;
  angular_v_marker_.scale.y = 0.05;
  angular_v_marker_.color.a = 1.0;
  angular_v_marker_.color.b = 1.0;
  angular_v_marker_.color.g = 1.0;
  armor_marker_.ns = "armors";
  armor_marker_.type = visualization_msgs::msg::Marker::CUBE;
  armor_marker_.scale.x = 0.03;
  armor_marker_.scale.z = 0.125;
  armor_marker_.color.a = 1.0;
  armor_marker_.color.r = 1.0;
  marker_pub_ = this->create_publisher<visualization_msgs::msg::MarkerArray>("/tracker/marker", 10);
}

void ArmorTrackerNode::armorsCallback(const auto_aim_interfaces::msg::Armors::SharedPtr armors_msg)
{
  const rclcpp::Time time = armors_msg->header.stamp;
  if (has_last_time_ && time <= last_time_) {
    RCLCPP_WARN_THROTTLE(
      get_logger(), *get_clock(), 2000,
      "Ignoring out-of-order armor frame: %.6f <= %.6f",
      time.seconds(), last_time_.seconds());
    return;
  }

  // Tranform armor position from image frame to world coordinate
  for (auto & armor : armors_msg->armors) {
    geometry_msgs::msg::PoseStamped ps;
    ps.header = armors_msg->header;
    ps.pose = armor.pose;
    try {
      armor.pose = tf2_buffer_->transform(ps, target_frame_).pose;
    } catch (const tf2::ExtrapolationException &) {
      ps.header.stamp = builtin_interfaces::msg::Time();
      try {
        armor.pose = tf2_buffer_->transform(ps, target_frame_).pose;
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 2000,
          "Armor TF unavailable at image time; using latest TF");
      } catch (const tf2::TransformException & latest_ex) {
        RCLCPP_WARN_THROTTLE(
          get_logger(), *get_clock(), 2000,
          "Error while transforming: %s", latest_ex.what());
        return;
      }
    } catch (const tf2::TransformException & ex) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000,
        "Error while transforming: %s", ex.what());
      return;
    }
  }

  // Filter abnormal armors
  armors_msg->armors.erase(
    std::remove_if(
      armors_msg->armors.begin(), armors_msg->armors.end(),
      [this](const auto_aim_interfaces::msg::Armor & armor) {
        // 必须是 std::abs：裸 abs(double) 会走 <cstdlib> 的 int 版本，
        // |z|∈(1.2,2.0) 的板不会被过滤掉。
        return std::abs(armor.pose.position.z) > 1.2 ||
               Eigen::Vector2d(armor.pose.position.x, armor.pose.position.y).norm() >
                 max_armor_distance_;
      }),
    armors_msg->armors.end());
  // ---- 消息 -> 算法层结构体（节点负责转换，算法不碰 ROS 类型）----
  std::vector<ArmorData> armors_data;
  armors_data.reserve(armors_msg->armors.size());
  for (const auto & a : armors_msg->armors) {
    const auto & q = a.pose.orientation;
    ArmorData d;
    d.xyz = Eigen::Vector3d(a.pose.position.x, a.pose.position.y, a.pose.position.z);
    d.yaw = std::atan2(2.0 * (q.w * q.z + q.x * q.y), 1.0 - 2.0 * (q.y * q.y + q.z * q.z));
    d.distance_to_center = a.distance_to_image_center;
    d.number = a.number;
    d.type = a.type;
    armors_data.push_back(d);
  }

  // Init message
  auto_aim_interfaces::msg::TrackerInfo info_msg;
  auto_aim_interfaces::msg::Target target_msg;
  target_msg.header.stamp = time;
  target_msg.header.frame_id = target_frame_;

  if (has_last_time_) {
    const double frame_dt = (time - last_time_).seconds();
    if (frame_dt > reset_after_gap_) {
      tracker_->tracker_state = Tracker::LOST;
      tracker_->tracked_id.clear();
    }
  }

  // Update tracker
  if (tracker_->tracker_state == Tracker::LOST) {
    tracker_->init(armors_data);
    target_msg.tracking = false;
  } else {
    const double frame_dt = (time - last_time_).seconds();
    dt_ = std::max(0.001, std::min(max_prediction_dt_, frame_dt));
    tracker_->lost_thres = std::max(
      1, static_cast<int>(std::ceil(std::max(0.0, lost_time_thres_) / dt_)));

    tracker_->update(armors_data, dt_);

    // Publish Info
    info_msg.position_diff = tracker_->info_position_diff;
    info_msg.yaw_diff = tracker_->info_yaw_diff;
    info_msg.position.x = tracker_->measurement(0);
    info_msg.position.y = tracker_->measurement(1);
    info_msg.position.z = tracker_->measurement(2);
    info_msg.yaw = tracker_->measurement(3);
    info_pub_->publish(info_msg);

    if (tracker_->tracker_state == Tracker::DETECTING) {
      target_msg.tracking = false;
    } else if (
      tracker_->tracker_state == Tracker::TRACKING ||
      tracker_->tracker_state == Tracker::TEMP_LOST)
    {
      target_msg.tracking = true;
      // Fill target message
      target_msg.id = tracker_->tracked_id;
      if (tracker_->armorModelOutput()) {
        // 装甲板模型：只输出当前这一块板，下游按 armors_num = 1 处理
        const Eigen::Vector3d position = tracker_->armorModelPosition();
        const Eigen::Vector3d velocity = tracker_->armorModelVelocity();
        target_msg.armors_num = 1;
        target_msg.position.x = position.x();
        target_msg.position.y = position.y();
        target_msg.position.z = position.z();
        target_msg.velocity.x = velocity.x();
        target_msg.velocity.y = velocity.y();
        target_msg.velocity.z = velocity.z();
        target_msg.yaw = tracker_->armorModelYaw();
        target_msg.v_yaw = tracker_->armorModelYawRate();
        target_msg.radius_1 = 0.0;
        target_msg.radius_2 = 0.0;
        target_msg.dz = 0.0;
      } else {
        const auto & state = tracker_->target_state;
        target_msg.armors_num = static_cast<int>(tracker_->tracked_armors_num);
        target_msg.position.x = state(0);
        target_msg.velocity.x = state(1);
        target_msg.position.y = state(2);
        target_msg.velocity.y = state(3);
        target_msg.position.z = state(4);
        target_msg.velocity.z = state(5);
        target_msg.yaw = state(6);
        target_msg.v_yaw = state(7);
        target_msg.radius_1 = state(8);
        target_msg.radius_2 = tracker_->another_r;
        target_msg.dz = tracker_->dz;
      }
    } else if (tracker_->tracker_state == Tracker::CHANGE_TARGET) {
      target_msg.tracking = false;
    }
  }

  // 模型切换日志：现场调试时能直接看到为什么换了模型
  const ModelType model_type = tracker_->modelType();
  if (model_type != last_model_type_) {
    RCLCPP_INFO(
      get_logger(), "Model switched: %s -> %s",
      modelName(last_model_type_), modelName(model_type));
    last_model_type_ = model_type;
  }

  last_time_ = time;
  has_last_time_ = true;

  target_pub_->publish(target_msg);

  publishMarkers(target_msg);
}

const char * ArmorTrackerNode::modelName(ModelType type)
{
  switch (type) {
    case ModelType::ARMOR:
      return "ARMOR";
    case ModelType::BOTH:
      return "BOTH";
    case ModelType::VEHICLE:
      return "VEHICLE";
    default:
      return "UNKNOWN";
  }
}

void ArmorTrackerNode::publishMarkers(const auto_aim_interfaces::msg::Target & target_msg)
{
  position_marker_.header = target_msg.header;
  linear_v_marker_.header = target_msg.header;
  angular_v_marker_.header = target_msg.header;
  armor_marker_.header = target_msg.header;

  visualization_msgs::msg::MarkerArray marker_array;
  if (target_msg.tracking) {
    double yaw = target_msg.yaw, r1 = target_msg.radius_1, r2 = target_msg.radius_2;
    double xc = target_msg.position.x, yc = target_msg.position.y, za = target_msg.position.z;
    double vx = target_msg.velocity.x, vy = target_msg.velocity.y, vz = target_msg.velocity.z;
    double dz = target_msg.dz;

    position_marker_.action = visualization_msgs::msg::Marker::ADD;
    position_marker_.pose.position.x = xc;
    position_marker_.pose.position.y = yc;
    position_marker_.pose.position.z = za + dz / 2;

    linear_v_marker_.action = visualization_msgs::msg::Marker::ADD;
    linear_v_marker_.points.clear();
    linear_v_marker_.points.emplace_back(position_marker_.pose.position);
    geometry_msgs::msg::Point arrow_end = position_marker_.pose.position;
    arrow_end.x += vx;
    arrow_end.y += vy;
    arrow_end.z += vz;
    linear_v_marker_.points.emplace_back(arrow_end);

    angular_v_marker_.action = visualization_msgs::msg::Marker::ADD;
    angular_v_marker_.points.clear();
    angular_v_marker_.points.emplace_back(position_marker_.pose.position);
    arrow_end = position_marker_.pose.position;
    arrow_end.z += target_msg.v_yaw / M_PI;
    angular_v_marker_.points.emplace_back(arrow_end);

    armor_marker_.action = visualization_msgs::msg::Marker::ADD;
    armor_marker_.scale.y = tracker_->tracked_armor.type == "small" ? 0.135 : 0.23;
    bool is_current_pair = true;
    size_t a_n = static_cast<size_t>(std::max(1, target_msg.armors_num));
    geometry_msgs::msg::Point p_a;
    double r = 0;
    for (size_t i = 0; i < a_n; i++) {
      double tmp_yaw = yaw + static_cast<double>(i) * (2 * M_PI / static_cast<double>(a_n));
      // Only 4 armors has 2 radius and height
      if (a_n == 4) {
        r = is_current_pair ? r1 : r2;
        p_a.z = za + (is_current_pair ? 0 : dz);
        is_current_pair = !is_current_pair;
      } else {
        r = r1;
        p_a.z = za;
      }
      p_a.x = xc - r * cos(tmp_yaw);
      p_a.y = yc - r * sin(tmp_yaw);

      armor_marker_.id = static_cast<int>(i);
      armor_marker_.pose.position = p_a;
      tf2::Quaternion q;
      q.setRPY(0, target_msg.id == "outpost" ? -0.26 : 0.26, tmp_yaw);
      armor_marker_.pose.orientation = tf2::toMsg(q);
      marker_array.markers.emplace_back(armor_marker_);
    }
  } else {
    position_marker_.action = visualization_msgs::msg::Marker::DELETEALL;
    linear_v_marker_.action = visualization_msgs::msg::Marker::DELETEALL;
    angular_v_marker_.action = visualization_msgs::msg::Marker::DELETEALL;

    armor_marker_.action = visualization_msgs::msg::Marker::DELETEALL;
    marker_array.markers.emplace_back(armor_marker_);
  }

  marker_array.markers.emplace_back(position_marker_);
  marker_array.markers.emplace_back(linear_v_marker_);
  marker_array.markers.emplace_back(angular_v_marker_);
  marker_pub_->publish(marker_array);
}

}  // namespace rm_auto_aim

#include "rclcpp_components/register_node_macro.hpp"

// Register the component with class_loader.
// This acts as a sort of entry point, allowing the component to be discoverable by the framework
// when it is loaded from the command line or from a launch file.
RCLCPP_COMPONENTS_REGISTER_NODE(rm_auto_aim::ArmorTrackerNode)
