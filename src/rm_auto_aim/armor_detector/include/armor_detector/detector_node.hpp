// 检测节点（只管 2D）
//   - 取图（相机 SDK 直取 或 订阅话题）
//   - 调 armor_detector::ArmorCore：出 4 角点 + 颜色 + 编号
//   - 发布 /detector/armors_raw（pose 留空，由 pnp_solver_node 补）
//
// 这个节点不碰相机内参、不碰 PnP、不发 marker。

#ifndef ARMOR_DETECTOR__DETECTOR_NODE_HPP_
#define ARMOR_DETECTOR__DETECTOR_NODE_HPP_

#include <atomic>
#include <chrono>
#include <condition_variable>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include <opencv2/core.hpp>

#include "armor_detector/armor_core.hpp"
#include "armor_detector/hik_grabber.hpp"
#include "auto_aim_interfaces/msg/armors.hpp"

namespace rm_auto_aim
{

class ArmorDetectorNode : public rclcpp::Node
{
public:
  explicit ArmorDetectorNode(const rclcpp::NodeOptions & options);
  ~ArmorDetectorNode() override;

private:
  struct FrameItem
  {
    cv::Mat image;
    std_msgs::msg::Header header;
  };

  struct DebugFrame
  {
    cv::Mat image;
    std_msgs::msg::Header header;
    std::vector<armor_detector::Detection> detections;
  };

  void imageCallback(const sensor_msgs::msg::Image::ConstSharedPtr img_msg);
  void submitFrame(cv::Mat image, const std_msgs::msg::Header & header);
  void inferenceLoop();
  void processFrame(
    cv::Mat bgr, const std_msgs::msg::Header & header, bool owns_image);
  void captureLoop();
  void queueDebugFrame(
    cv::Mat bgr, const std_msgs::msg::Header & header,
    const std::vector<armor_detector::Detection> & detections);
  void debugLoop();

  // 把相机时间戳转成 ROS 时间；时钟域不一致时退回 now()
  rclcpp::Time stampFromCameraTime(int64_t camera_ns);
  void createDebugPublishers();

  std::unique_ptr<armor_detector::ArmorCore> core_;

  // 相机直取
  std::unique_ptr<armor_detector::HikGrabber> grabber_;
  std::thread capture_thread_;
  std::thread inference_thread_;
  std::atomic<bool> running_{false};
  std::mutex frame_mutex_;
  std::condition_variable frame_cv_;
  std::optional<FrameItem> pending_frame_;
  std::string frame_id_ = "camera_optical_frame";
  double camera_nominal_frame_rate_ = 0.0;

  std::vector<std::string> number_map_;

  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr img_sub_;
  rclcpp::Publisher<auto_aim_interfaces::msg::Armors>::SharedPtr armors_raw_pub_;
  rclcpp::Publisher<sensor_msgs::msg::Image>::SharedPtr result_img_pub_;
  rclcpp::Publisher<sensor_msgs::msg::CompressedImage>::SharedPtr result_img_compressed_pub_;

  bool debug_ = false;
  double debug_fps_ = 25.0;
  double debug_scale_ = 0.5;
  int debug_jpeg_quality_ = 80;
  std::chrono::steady_clock::time_point last_debug_capture_{};
  std::thread debug_thread_;
  std::mutex debug_mutex_;
  std::condition_variable debug_cv_;
  std::optional<DebugFrame> pending_debug_frame_;
  bool debug_running_ = false;
};

}  // namespace rm_auto_aim

#endif  // ARMOR_DETECTOR__DETECTOR_NODE_HPP_
