// PnP 解算节点（独立 ROS 工具）
//
// 三步链路（全部在这个节点内完成，输出坐标系可配）：
//   Step 1  2D -> 3D（相机光学系）
//           solvePnP(object_points, kpts, K, D) -> rvec / tvec
//           tvec 是"相机 x右 y下 z前"下的位置
//   Step 2  相机系 -> 云台系
//           P_gimbal = R_c2g * P_camera + T_c2g      （TF: camera -> gimbal_pitch）
//   Step 3  云台系 -> 世界系
//           P_world  = R_g2w * P_gimbal + T_g2w      （TF: gimbal_pitch -> odom）
//
// TF 由 transform 包的 publish_tf 节点提供，里面已经包含：
//   - 相机安装位置 camera_x/y/z（外参平移）
//   - 云台 yaw/pitch（实时）
//   - 轴系映射（相机 x右y下z前  <->  云台/世界 x前y左z上）
//
// 所以 Step 2/3 实际就是一次 tf2 lookupTransform，输出天然是标准轴系。
//
// 重要：armor_tracker 期望 pose 在"相机系"（它自己会做 TF 变换到 odom）。
//       output_frame 默认 camera 就是为兼容它；改成 gimbal_pitch / odom 只用于
//       调试、rviz 或你自己的工具，别同时喂给 tracker，否则会双重变换。

#ifndef ARMOR_DETECTOR__PNP_SOLVER_NODE_HPP_
#define ARMOR_DETECTOR__PNP_SOLVER_NODE_HPP_

#include <memory>
#include <string>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <std_msgs/msg/string.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include <tf2_ros/buffer.h>
#include <tf2_ros/transform_listener.h>

#include <opencv2/core.hpp>

#include "auto_aim_interfaces/msg/armors.hpp"

namespace rm_auto_aim
{

class PnpSolverNode : public rclcpp::Node
{
public:
  explicit PnpSolverNode(const rclcpp::NodeOptions & options);

private:
  void armorsCallback(const auto_aim_interfaces::msg::Armors::ConstSharedPtr msg);
  void taskCallback(const std_msgs::msg::String::SharedPtr task_msg);
  void loadCameraInfoFromParams();
  void cameraInfoCallback(sensor_msgs::msg::CameraInfo::ConstSharedPtr info);

  // Step 1：2D -> 3D（相机光学系）
  // 输入 kpts 顺序：0 左上、1 左下、2 右下、3 右上
  bool solve(const std::vector<cv::Point2f> & pts, bool is_large, cv::Mat & rvec, cv::Mat & tvec);

  // Step 2/3：相机系 -> 目标坐标系（gimbal_pitch / odom），顺便把轴系变成 x前 y左 z上
  bool transformPose(geometry_msgs::msg::Pose & pose, const std_msgs::msg::Header & header);

  bool has_camera_info_ = false;
  cv::Mat camera_matrix_;
  cv::Mat dist_coeffs_;
  cv::Point2f cam_center_{0.0F, 0.0F};

  // 物理尺寸（米）
  double small_armor_width_ = 0.135;
  double large_armor_width_ = 0.228;
  double armor_height_ = 0.056;

  // 输出坐标系：camera（默认，兼容 tracker） / gimbal_pitch / odom
  std::string output_frame_ = "camera";

  bool is_aim_task_ = true;
  bool debug_ = false;

  std::unique_ptr<tf2_ros::Buffer> tf_buffer_;
  std::shared_ptr<tf2_ros::TransformListener> tf_listener_;

  rclcpp::Subscription<auto_aim_interfaces::msg::Armors>::SharedPtr armors_sub_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr cam_info_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr task_sub_;

  rclcpp::Publisher<auto_aim_interfaces::msg::Armors>::SharedPtr armors_pub_;
  rclcpp::Publisher<visualization_msgs::msg::MarkerArray>::SharedPtr marker_pub_;

  visualization_msgs::msg::Marker armor_marker_;
  visualization_msgs::msg::Marker text_marker_;
};

}  // namespace rm_auto_aim

#endif  // ARMOR_DETECTOR__PNP_SOLVER_NODE_HPP_
