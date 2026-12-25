// PnP 解算节点实现
//   Step 1  solvePnP：2D 角点 -> 相机光学系下的 rvec/tvec
//   Step 2/3 TF：相机系 -> gimbal_pitch -> odom（标准轴系 x前 y左 z上）

#include "armor_detector/pnp_solver_node.hpp"

#include <tf2/LinearMath/Matrix3x3.h>
#include <tf2/LinearMath/Quaternion.h>
#include <tf2_geometry_msgs/tf2_geometry_msgs.hpp>
#include <tf2/time.h>

#include <geometry_msgs/msg/pose.hpp>
#include <opencv2/calib3d.hpp>
#include <rclcpp/qos.hpp>

#include <cmath>
#include <string>
#include <vector>

namespace rm_auto_aim
{

PnpSolverNode::PnpSolverNode(const rclcpp::NodeOptions & options)
: Node("pnp_solver", options)
{
  RCLCPP_INFO(this->get_logger(), "Starting PnpSolverNode (2D -> pose)");

  // Reference CoordTransformer dimensions: 135 mm / 228 mm / 56 mm.
  small_armor_width_ = this->declare_parameter<double>("armor.small_width", 0.135);
  large_armor_width_ = this->declare_parameter<double>("armor.large_width", 0.228);
  armor_height_ = this->declare_parameter<double>("armor.height", 0.056);

  output_frame_ = this->declare_parameter<std::string>("output_frame", "camera");

  loadCameraInfoFromParams();

  if (!has_camera_info_) {
    const auto camera_info_topic =
      this->declare_parameter<std::string>("camera_info_topic", "/camera_info");
    cam_info_sub_ = this->create_subscription<sensor_msgs::msg::CameraInfo>(
      camera_info_topic, rclcpp::SensorDataQoS(),
      std::bind(&PnpSolverNode::cameraInfoCallback, this, std::placeholders::_1));
    RCLCPP_WARN(
      this->get_logger(), "camera_info params not set, waiting for topic %s",
      camera_info_topic.c_str());
  }

  // Step 2/3 需要 TF：camera_optical_frame -> gimbal_pitch -> odom
  if (output_frame_ != "camera" && !output_frame_.empty()) {
    tf_buffer_ = std::make_unique<tf2_ros::Buffer>(this->get_clock());
    tf_listener_ = std::make_shared<tf2_ros::TransformListener>(*tf_buffer_);
    RCLCPP_INFO(
      this->get_logger(), "Output frame: %s (standard axes x-forward, y-left, z-up)",
      output_frame_.c_str());
  } else {
    output_frame_ = "camera";
    RCLCPP_INFO(
      this->get_logger(),
      "Output frame: camera optical frame (x-right, y-down, z-forward) — 兼容 armor_tracker");
  }

  armors_pub_ = this->create_publisher<auto_aim_interfaces::msg::Armors>(
    "/detector/armors", rclcpp::SensorDataQoS());

  armors_sub_ = this->create_subscription<auto_aim_interfaces::msg::Armors>(
    "/detector/armors_raw", rclcpp::SensorDataQoS(),
    std::bind(&PnpSolverNode::armorsCallback, this, std::placeholders::_1));

  armor_marker_.ns = "armors";
  armor_marker_.action = visualization_msgs::msg::Marker::ADD;
  armor_marker_.type = visualization_msgs::msg::Marker::CUBE;
  armor_marker_.scale.x = 0.05;
  armor_marker_.scale.z = 0.125;
  armor_marker_.color.a = 1.0;
  armor_marker_.color.g = 0.5;
  armor_marker_.color.b = 1.0;
  armor_marker_.lifetime = rclcpp::Duration::from_seconds(0.1);

  text_marker_.ns = "classification";
  text_marker_.action = visualization_msgs::msg::Marker::ADD;
  text_marker_.type = visualization_msgs::msg::Marker::TEXT_VIEW_FACING;
  text_marker_.scale.z = 0.1;
  text_marker_.color.a = 1.0;
  text_marker_.color.r = 1.0;
  text_marker_.color.g = 1.0;
  text_marker_.color.b = 1.0;
  text_marker_.lifetime = rclcpp::Duration::from_seconds(0.1);

  marker_pub_ =
    this->create_publisher<visualization_msgs::msg::MarkerArray>("/detector/marker", 10);

  is_aim_task_ = true;
  task_sub_ = this->create_subscription<std_msgs::msg::String>(
    "/task_mode", 10, std::bind(&PnpSolverNode::taskCallback, this, std::placeholders::_1));
}

void PnpSolverNode::loadCameraInfoFromParams()
{
  const auto k = this->declare_parameter<std::vector<double>>(
    "camera_info.k", std::vector<double>{0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0, 0.0});
  const auto d = this->declare_parameter<std::vector<double>>(
    "camera_info.d", std::vector<double>{0.0, 0.0, 0.0, 0.0, 0.0});

  if (k.size() != 9 || k[0] <= 0.0 || k[4] <= 0.0) return;

  camera_matrix_ = (cv::Mat_<double>(3, 3) << k[0], k[1], k[2], k[3], k[4], k[5], k[6], k[7], k[8]);
  dist_coeffs_ = cv::Mat(1, static_cast<int>(d.size()), CV_64F);
  for (size_t i = 0; i < d.size(); ++i) {
    dist_coeffs_.at<double>(0, static_cast<int>(i)) = d[i];
  }
  cam_center_ = cv::Point2f(static_cast<float>(k[2]), static_cast<float>(k[5]));
  has_camera_info_ = true;
  RCLCPP_INFO(
    this->get_logger(), "Camera info loaded from params (fx=%.2f, fy=%.2f, cx=%.2f, cy=%.2f)", k[0],
    k[4], k[2], k[5]);
}

void PnpSolverNode::cameraInfoCallback(sensor_msgs::msg::CameraInfo::ConstSharedPtr info)
{
  camera_matrix_ = (cv::Mat_<double>(3, 3) << info->k[0], info->k[1], info->k[2], info->k[3],
                    info->k[4], info->k[5], info->k[6], info->k[7], info->k[8]);
  dist_coeffs_ = cv::Mat(1, static_cast<int>(info->d.size()), CV_64F);
  for (size_t i = 0; i < info->d.size(); ++i) {
    dist_coeffs_.at<double>(0, static_cast<int>(i)) = info->d[i];
  }
  cam_center_ = cv::Point2f(static_cast<float>(info->k[2]), static_cast<float>(info->k[5]));
  has_camera_info_ = true;
  RCLCPP_INFO(this->get_logger(), "Camera info loaded from topic");
  cam_info_sub_.reset();
}

void PnpSolverNode::taskCallback(const std_msgs::msg::String::SharedPtr task_msg)
{
  is_aim_task_ = (task_msg->data == "aim");
}

bool PnpSolverNode::solve(
  const std::vector<cv::Point2f> & pts, bool is_large, cv::Mat & rvec, cv::Mat & tvec)
{
  if (pts.size() != 4 || !has_camera_info_) return false;

  const double w = is_large ? large_armor_width_ : small_armor_width_;
  const double hy = w * 0.5;
  const double hz = armor_height_ * 0.5;

  // Step 1 的物体点：装甲板自身坐标系 —— x 朝前（法向）、y 朝左、z 朝上
  // 顺序：左下 -> 左上 -> 右上 -> 右下
  const std::vector<cv::Point3f> object_points = {
    {0.0F, static_cast<float>(hy), static_cast<float>(-hz)},   // 左下
    {0.0F, static_cast<float>(hy), static_cast<float>(hz)},    // 左上
    {0.0F, static_cast<float>(-hy), static_cast<float>(hz)},   // 右上
    {0.0F, static_cast<float>(-hy), static_cast<float>(-hz)},  // 右下
  };

  // 输入 kpts 顺序：0 左上、1 左下、2 右下、3 右上
  const std::vector<cv::Point2f> image_points = {pts[1], pts[0], pts[3], pts[2]};

  return cv::solvePnP(
    object_points, image_points, camera_matrix_, dist_coeffs_, rvec, tvec, false,
    cv::SOLVEPNP_IPPE);
}

bool PnpSolverNode::transformPose(
  geometry_msgs::msg::Pose & pose, const std_msgs::msg::Header & header)
{
  if (output_frame_ == "camera") return true;
  if (header.frame_id.empty()) return false;

  const auto apply_tf = [this, &pose, &header](const rclcpp::Time & stamp) {
    const auto tf = tf_buffer_->lookupTransform(
      output_frame_, header.frame_id, stamp, rclcpp::Duration::from_seconds(0.05));
    geometry_msgs::msg::Pose out;
    tf2::doTransform(pose, out, tf);
    pose = out;
  };

  try {
    apply_tf(rclcpp::Time(header.stamp));
    return true;
  } catch (const tf2::ExtrapolationException &) {
    // Reference behavior: pair the image with the latest available attitude
    // rather than dropping a frame before the image-time TF is ready.
    try {
      apply_tf(rclcpp::Time(0, 0, this->get_clock()->get_clock_type()));
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 2000,
        "TF %s -> %s unavailable at image time; using latest TF",
        header.frame_id.c_str(), output_frame_.c_str());
      return true;
    } catch (const tf2::TransformException & e) {
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 2000, "TF %s -> %s failed: %s",
        header.frame_id.c_str(), output_frame_.c_str(), e.what());
      return false;
    }
  } catch (const tf2::TransformException & e) {
    RCLCPP_WARN_THROTTLE(
      this->get_logger(), *this->get_clock(), 2000, "TF %s -> %s failed: %s",
      header.frame_id.c_str(), output_frame_.c_str(), e.what());
    return false;
  }
}

void PnpSolverNode::armorsCallback(const auto_aim_interfaces::msg::Armors::ConstSharedPtr msg)
{
  if (!has_camera_info_) {
    RCLCPP_WARN_THROTTLE(
      this->get_logger(), *this->get_clock(), 2000, "No camera info, skip PnP");
    return;
  }
  if (!is_aim_task_) return;

  auto_aim_interfaces::msg::Armors out;
  out.header = msg->header;
  if (output_frame_ != "camera") out.header.frame_id = output_frame_;

  armor_marker_.header = text_marker_.header = out.header;
  armor_marker_.id = 0;
  text_marker_.id = 0;

  visualization_msgs::msg::MarkerArray markers;

  for (const auto & armor : msg->armors) {
    std::vector<cv::Point2f> pts;
    pts.reserve(armor.kpts.size());
    for (const auto & p : armor.kpts) {
      pts.emplace_back(static_cast<float>(p.x), static_cast<float>(p.y));
    }

    const bool is_large = (armor.type == "large");

    // ---- Step 1：2D -> 3D（相机光学系）----
    cv::Mat rvec, tvec;
    if (!solve(pts, is_large, rvec, tvec)) {
      RCLCPP_WARN_THROTTLE(this->get_logger(), *this->get_clock(), 1000, "solvePnP failed");
      continue;
    }

    const double dist = cv::norm(tvec);
    if (!std::isfinite(dist) || dist < 0.2 || dist > 25.0) {
      RCLCPP_DEBUG(this->get_logger(), "Reject PnP result, distance=%.3f", dist);
      continue;
    }

    auto out_armor = armor;
    out_armor.pose.position.x = tvec.at<double>(0);
    out_armor.pose.position.y = tvec.at<double>(1);
    out_armor.pose.position.z = tvec.at<double>(2);

    cv::Mat rotation_matrix;
    cv::Rodrigues(rvec, rotation_matrix);
    tf2::Matrix3x3 m(
      rotation_matrix.at<double>(0, 0), rotation_matrix.at<double>(0, 1),
      rotation_matrix.at<double>(0, 2), rotation_matrix.at<double>(1, 0),
      rotation_matrix.at<double>(1, 1), rotation_matrix.at<double>(1, 2),
      rotation_matrix.at<double>(2, 0), rotation_matrix.at<double>(2, 1),
      rotation_matrix.at<double>(2, 2));
    tf2::Quaternion q;
    m.getRotation(q);
    out_armor.pose.orientation = tf2::toMsg(q);

    // ---- Step 2/3：相机系 -> gimbal_pitch -> odom（TF 已含外参和平移）----
    if (!transformPose(out_armor.pose, msg->header)) continue;

    if (pts.size() == 4) {
      const cv::Point2f c = (pts[0] + pts[1] + pts[2] + pts[3]) * 0.25F;
      out_armor.distance_to_image_center = cv::norm(c - cam_center_);
    }

    armor_marker_.id++;
    armor_marker_.scale.y = is_large ? large_armor_width_ : small_armor_width_;
    armor_marker_.pose = out_armor.pose;

    text_marker_.id++;
    text_marker_.pose.position = out_armor.pose.position;
    text_marker_.pose.position.y -= 0.1;
    text_marker_.text = out_armor.number;

    out.armors.emplace_back(out_armor);
    markers.markers.emplace_back(armor_marker_);
    markers.markers.emplace_back(text_marker_);
  }

  armors_pub_->publish(out);

  armor_marker_.action = out.armors.empty() ? visualization_msgs::msg::Marker::DELETE
                                            : visualization_msgs::msg::Marker::ADD;
  markers.markers.emplace_back(armor_marker_);
  marker_pub_->publish(markers);
}

}  // namespace rm_auto_aim

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(rm_auto_aim::PnpSolverNode)
