// 检测节点实现：只负责"图 -> 2D 角点"，不做 PnP。
// 输出话题 /detector/armors_raw，由 pnp_solver_node 补位姿后转发到 /detector/armors。

#include "armor_detector/detector_node.hpp"

#include <cv_bridge/cv_bridge.hpp>

#include <ament_index_cpp/get_package_share_directory.hpp>
#include <geometry_msgs/msg/point.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#include <rclcpp/qos.hpp>

#include <algorithm>
#include <cmath>
#include <iomanip>
#include <sstream>
#include <stdexcept>
#include <string>
#include <vector>

namespace rm_auto_aim
{
namespace
{
// 仅用于填 msg 的 type 字段（纯 2D 几何判断，不涉及 PnP）
constexpr double kLargeArmorRatio = 3.2;

bool isLargeArmor(const std::vector<cv::Point2f> & pts)
{
  const float left_len = cv::norm(pts[1] - pts[0]);
  const float right_len = cv::norm(pts[2] - pts[3]);
  const float avg_len = 0.5F * (left_len + right_len);
  if (avg_len < 1e-3F) return false;

  const cv::Point2f left_center = (pts[0] + pts[1]) * 0.5F;
  const cv::Point2f right_center = (pts[3] + pts[2]) * 0.5F;
  return (cv::norm(right_center - left_center) / avg_len) > kLargeArmorRatio;
}

}  // namespace

ArmorDetectorNode::ArmorDetectorNode(const rclcpp::NodeOptions & options)
: Node("armor_detector", options)
{
  RCLCPP_INFO(this->get_logger(), "Starting ArmorDetectorNode (2D only, no PnP)");

  std::string default_model_path = "model/0526.onnx";
  std::string default_fast_model_path = "model/0526_640x480.onnx";
  std::string default_engine_path = "model/0526_fp16.engine";
  try {
    const auto package_dir = ament_index_cpp::get_package_share_directory("armor_detector");
    default_model_path = package_dir + "/model/0526.onnx";
    default_fast_model_path = package_dir + "/model/0526_640x480.onnx";
    default_engine_path = package_dir + "/model/0526_fp16.engine";
  } catch (const std::exception &) {
  }

  const auto model_path = this->declare_parameter<std::string>("model_path", default_model_path);
  const auto fast_model_path =
    this->declare_parameter<std::string>("fast_model_path", default_fast_model_path);
  auto engine_path =
    this->declare_parameter<std::string>("engine_path", default_engine_path);
  if (engine_path.empty()) engine_path = default_engine_path;
  const auto inference_backend =
    this->declare_parameter<std::string>("inference_backend", "openvino_gpu");

  armor_detector::ArmorCore::Params core_params;
  core_params.model_path = model_path;
  core_params.fast_model_path = fast_model_path;
  core_params.tensorrt_engine_path = engine_path;
  core_params.prefer_tensorrt = inference_backend == "tensorrt";
  core_params.prefer_openvino_gpu = inference_backend == "openvino_gpu";
  core_params.input_size = this->declare_parameter<int>("input_size", 640);
  core_params.score_threshold =
    static_cast<float>(this->declare_parameter<double>("score_threshold", 0.5));
  core_params.nms_threshold =
    static_cast<float>(this->declare_parameter<double>("nms_threshold", 0.3));
  core_params.enable_refine = this->declare_parameter<bool>("enable_refine", true);
  core_params.refine_max_shift =
    static_cast<float>(this->declare_parameter<double>("refine_max_shift", 12.0));
  core_params.source_width = this->declare_parameter<int>("source_width", 1440);
  core_params.source_height = this->declare_parameter<int>("source_height", 1080);

  core_ = std::make_unique<armor_detector::ArmorCore>(core_params);
  RCLCPP_INFO(
    this->get_logger(), "Model: %s  input=%d  score=%.2f  nms=%.2f  refine=%d", model_path.c_str(),
    core_params.input_size, core_params.score_threshold, core_params.nms_threshold,
    static_cast<int>(core_params.enable_refine));
  RCLCPP_INFO(this->get_logger(), "Inference backend: %s", core_->backendName().c_str());
  if (!core_->backendFallbackReason().empty()) {
    RCLCPP_WARN(
      this->get_logger(), "Inference backend fallback: %s",
      core_->backendFallbackReason().c_str());
  }

  number_map_ = this->declare_parameter<std::vector<std::string>>(
    "number_map",
    std::vector<std::string>{"sentry", "1", "2", "3", "4", "5", "outpost", "base", "base_big"});

  armors_raw_pub_ = this->create_publisher<auto_aim_interfaces::msg::Armors>(
    "/detector/armors_raw", rclcpp::SensorDataQoS());

  debug_ = this->declare_parameter<bool>("debug", false);
  debug_fps_ = this->declare_parameter<double>("debug_fps", 25.0);
  debug_scale_ = std::clamp(
    this->declare_parameter<double>("debug_scale", 0.5), 0.125, 1.0);
  debug_jpeg_quality_ = std::clamp<int>(
    this->declare_parameter<int>("debug_jpeg_quality", 80), 1, 100);
  if (debug_) createDebugPublishers();

  const auto image_source = this->declare_parameter<std::string>("image_source", "camera");

  if (image_source == "camera") {
    frame_id_ = this->declare_parameter<std::string>("frame_id", "camera_optical_frame");

    armor_detector::HikGrabber::Config cfg;
    cfg.serial_number = this->declare_parameter<std::string>("camera.serial_number", "");
    cfg.device_index = this->declare_parameter<int>("camera.device_index", 0);
    cfg.width = this->declare_parameter<int>("camera.width", 1440);
    cfg.height = this->declare_parameter<int>("camera.height", 1080);
    cfg.exposure_time = this->declare_parameter<double>("camera.exposure_time", 2000.0);
    cfg.gain = this->declare_parameter<double>("camera.gain", 8.0);
    cfg.frame_rate = this->declare_parameter<double>("camera.frame_rate", 80.0);
    cfg.buffer_count = this->declare_parameter<int>("camera.buffer_count", 2);
    cfg.bayer_quality = this->declare_parameter<int>("camera.bayer_quality", 0);
    cfg.grab_timeout_ms = this->declare_parameter<int>("camera.grab_timeout_ms", 100);
    camera_nominal_frame_rate_ = cfg.frame_rate;

    grabber_ = std::make_unique<armor_detector::HikGrabber>();

    std::string err;
    if (!grabber_->open(cfg, err)) {
      RCLCPP_FATAL(this->get_logger(), "Camera open failed: %s", err.c_str());
      throw std::runtime_error("camera open failed: " + err);
    }

    RCLCPP_INFO(
      this->get_logger(), "Camera opened %dx%d, exposure=%.0fus gain=%.1fdB (no ROS image topic)",
      cfg.width, cfg.height, cfg.exposure_time, cfg.gain);
    RCLCPP_INFO(
      this->get_logger(), "Camera SDK values: exposure=%.0fus frame_rate=%.1ffps",
      grabber_->actualExposureUs(), grabber_->actualFrameRate());
  } else {
    const auto image_topic = this->declare_parameter<std::string>("image_topic", "/image_raw");
    img_sub_ = this->create_subscription<sensor_msgs::msg::Image>(
      image_topic, rclcpp::SensorDataQoS(),
      std::bind(&ArmorDetectorNode::imageCallback, this, std::placeholders::_1));
    RCLCPP_INFO(this->get_logger(), "Image source: topic %s", image_topic.c_str());
  }

  running_ = true;
  inference_thread_ = std::thread(&ArmorDetectorNode::inferenceLoop, this);
  if (grabber_) {
    capture_thread_ = std::thread(&ArmorDetectorNode::captureLoop, this);
  }

  if (debug_) {
    debug_running_ = true;
    debug_thread_ = std::thread(&ArmorDetectorNode::debugLoop, this);
  }

  RCLCPP_INFO(this->get_logger(), "Publishing 2D armors on /detector/armors_raw");
}

ArmorDetectorNode::~ArmorDetectorNode()
{
  running_ = false;
  frame_cv_.notify_all();
  if (capture_thread_.joinable()) capture_thread_.join();
  if (inference_thread_.joinable()) inference_thread_.join();
  {
    std::lock_guard<std::mutex> lock(debug_mutex_);
    debug_running_ = false;
  }
  debug_cv_.notify_all();
  if (debug_thread_.joinable()) debug_thread_.join();
  if (grabber_) grabber_->close();
}

void ArmorDetectorNode::captureLoop()
{
  auto stats_start = std::chrono::steady_clock::now();
  std::size_t stats_frames = 0;
  double grab_wait_ms = 0.0;
  double convert_ms = 0.0;

  while (running_ && rclcpp::ok()) {
    if (!grabber_) break;

    cv::Mat bgr;
    std::string err;
    if (!grabber_->grab(bgr, err)) {
      RCLCPP_WARN_THROTTLE(
        this->get_logger(), *this->get_clock(), 1000, "Grab failed: %s", err.c_str());
      continue;
    }

    ++stats_frames;
    grab_wait_ms += grabber_->lastGrabWaitNs() / 1.0e6;
    convert_ms += grabber_->lastConvertNs() / 1.0e6;

    std_msgs::msg::Header header;
    // 优先使用相机 SDK 的采集时间；缺失时 captureNs() 会自动退回图像到达时间。
    header.stamp = stampFromCameraTime(grabber_->captureNs());
    header.frame_id = frame_id_;
    // 推理可能慢于采集，必须拥有这一帧；旧缓存帧会在 submitFrame 中被覆盖。
    submitFrame(bgr.clone(), header);

    const auto now = std::chrono::steady_clock::now();
    const double elapsed =
      std::chrono::duration<double>(now - stats_start).count();
    if (elapsed >= 5.0) {
      const double fps = stats_frames / elapsed;
      if (camera_nominal_frame_rate_ > 0.0 &&
        fps < 0.75 * camera_nominal_frame_rate_)
      {
        RCLCPP_WARN(
          this->get_logger(),
          "Camera capture is bandwidth-limited: actual %.1f fps, requested %.1f fps "
          "(grab_wait %.2f ms/frame, Bayer convert %.2f ms/frame)",
          fps, camera_nominal_frame_rate_, grab_wait_ms / stats_frames,
          convert_ms / stats_frames);
      }
      stats_start = now;
      stats_frames = 0;
      grab_wait_ms = 0.0;
      convert_ms = 0.0;
    }
  }
}

rclcpp::Time ArmorDetectorNode::stampFromCameraTime(int64_t camera_ns)
{
  const rclcpp::Time now = this->now();
  if (camera_ns <= 0) return now;

  const rclcpp::Time captured(camera_ns, RCL_ROS_TIME);
  const double diff = (now - captured).seconds();

  // 时钟域不一致（比如 use_sim_time）或时间戳异常时，退回 now()
  if (!std::isfinite(diff) || std::abs(diff) > 1.0) {
    RCLCPP_WARN_THROTTLE(
      this->get_logger(), *this->get_clock(), 5000,
      "Camera stamp differs from ROS clock by %.3fs, fallback to now()", diff);
    return now;
  }
  return captured;
}

void ArmorDetectorNode::imageCallback(const sensor_msgs::msg::Image::ConstSharedPtr img_msg)
{
  cv::Mat bgr;
  try {
    bgr = cv_bridge::toCvShare(img_msg, "bgr8")->image;
  } catch (const std::exception & e) {
    RCLCPP_ERROR_THROTTLE(this->get_logger(), *this->get_clock(), 2000, "cv_bridge: %s", e.what());
    return;
  }
  submitFrame(bgr.clone(), img_msg->header);
}

void ArmorDetectorNode::submitFrame(
  cv::Mat image, const std_msgs::msg::Header & header)
{
  if (image.empty() || !running_) return;

  {
    std::lock_guard<std::mutex> lock(frame_mutex_);
    pending_frame_ = FrameItem{std::move(image), header};
  }
  frame_cv_.notify_one();
}

void ArmorDetectorNode::inferenceLoop()
{
  while (rclcpp::ok()) {
    FrameItem frame;
    {
      std::unique_lock<std::mutex> lock(frame_mutex_);
      frame_cv_.wait(lock, [this] {
        return !running_ || pending_frame_.has_value();
      });
      if (!running_) break;
      frame = std::move(*pending_frame_);
      pending_frame_.reset();
    }

    processFrame(std::move(frame.image), frame.header, true);
  }
}

void ArmorDetectorNode::processFrame(
  cv::Mat bgr, const std_msgs::msg::Header & header, bool owns_image)
{
  if (!core_ || bgr.empty()) return;

  const auto dets = core_->detect(bgr);
  const auto timing = core_->lastTiming();
  static auto timing_start = std::chrono::steady_clock::now();
  static std::size_t timing_frames = 0;
  static double timing_preprocess_ms = 0.0;
  static double timing_inference_ms = 0.0;
  static double timing_postprocess_ms = 0.0;
  ++timing_frames;
  timing_preprocess_ms += timing.preprocess_ms;
  timing_inference_ms += timing.inference_ms;
  timing_postprocess_ms += timing.postprocess_ms;
  const auto timing_now = std::chrono::steady_clock::now();
  const double timing_elapsed =
    std::chrono::duration<double>(timing_now - timing_start).count();
  if (timing_elapsed >= 2.0) {
    RCLCPP_INFO(
      this->get_logger(),
      "Detector timing: pre %.2f ms, infer %.2f ms, post %.2f ms, total %.2f ms",
      timing_preprocess_ms / timing_frames,
      timing_inference_ms / timing_frames,
      timing_postprocess_ms / timing_frames,
      (timing_preprocess_ms + timing_inference_ms + timing_postprocess_ms) / timing_frames);
    timing_start = timing_now;
    timing_frames = 0;
    timing_preprocess_ms = 0.0;
    timing_inference_ms = 0.0;
    timing_postprocess_ms = 0.0;
  }

  auto_aim_interfaces::msg::Armors msg;
  msg.header = header;

  for (const auto & det : dets) {
    auto_aim_interfaces::msg::Armor armor;
    armor.number = (det.number >= 0 && det.number < static_cast<int>(number_map_.size()))
                     ? number_map_[det.number]
                     : "unknown";
    armor.type = isLargeArmor(det.pts) ? "large" : "small";
    armor.color = static_cast<uint8_t>(std::clamp(det.color, 0, 2));
    const cv::Point2f center = (det.pts[0] + det.pts[1] + det.pts[2] + det.pts[3]) * 0.25F;
    armor.distance_to_image_center = static_cast<float>(cv::norm(
        center - cv::Point2f(
          static_cast<float>(bgr.cols - 1) * 0.5F,
          static_cast<float>(bgr.rows - 1) * 0.5F)));

    for (const auto & pt : det.pts) {
      geometry_msgs::msg::Point point;
      point.x = pt.x;
      point.y = pt.y;
      point.z = 0.0;
      armor.kpts.emplace_back(point);
    }

    msg.armors.emplace_back(armor);
  }

  armors_raw_pub_->publish(msg);
  queueDebugFrame(owns_image ? std::move(bgr) : bgr.clone(), header, dets);
}

void ArmorDetectorNode::createDebugPublishers()
{
  result_img_pub_ = this->create_publisher<sensor_msgs::msg::Image>(
    "/detector/result_img", rclcpp::SensorDataQoS());
  result_img_compressed_pub_ =
    this->create_publisher<sensor_msgs::msg::CompressedImage>(
      "/detector/result_img/compressed", rclcpp::SensorDataQoS());
}

void ArmorDetectorNode::queueDebugFrame(
  cv::Mat bgr, const std_msgs::msg::Header & header,
  const std::vector<armor_detector::Detection> & detections)
{
  if (!debug_running_) return;

  const auto now = std::chrono::steady_clock::now();
  const double debug_interval = debug_fps_ > 0.0 ? 1.0 / debug_fps_ : 0.0;
  if (
    debug_interval > 0.0 && last_debug_capture_.time_since_epoch().count() != 0 &&
    std::chrono::duration<double>(now - last_debug_capture_).count() < debug_interval)
  {
    return;
  }
  last_debug_capture_ = now;

  DebugFrame frame{std::move(bgr), header, detections};
  {
    std::lock_guard<std::mutex> lock(debug_mutex_);
    pending_debug_frame_ = std::move(frame);
  }
  debug_cv_.notify_one();
}

void ArmorDetectorNode::debugLoop()
{
  while (rclcpp::ok()) {
    DebugFrame frame;
    {
      std::unique_lock<std::mutex> lock(debug_mutex_);
      debug_cv_.wait(lock, [this] { return !debug_running_ || pending_debug_frame_.has_value(); });
      if (!debug_running_) break;
      frame = std::move(*pending_debug_frame_);
      pending_debug_frame_.reset();
    }

    try {
      cv::Mat vis;
      cv::resize(frame.image, vis, cv::Size(), debug_scale_, debug_scale_, cv::INTER_AREA);

      auto scaled_dets = frame.detections;
      for (auto & det : scaled_dets) {
        for (auto & point : det.pts) {
          point *= static_cast<float>(debug_scale_);
        }
      }
      armor_detector::ArmorCore::draw(vis, scaled_dets);

      const double latency_ms = (this->now() - frame.header.stamp).seconds() * 1000.0;
      std::ostringstream ss;
      ss << "Latency: " << std::fixed << std::setprecision(2) << latency_ms << "ms  Armors: "
         << frame.detections.size();
      cv::putText(
        vis, ss.str(), cv::Point(10, 30), cv::FONT_HERSHEY_SIMPLEX, 0.9, cv::Scalar(0, 255, 0), 2);

      if (result_img_pub_->get_subscription_count() > 0) {
        result_img_pub_->publish(
          *cv_bridge::CvImage(frame.header, "bgr8", vis).toImageMsg());
      }
      if (result_img_compressed_pub_->get_subscription_count() > 0) {
        std::vector<uchar> encoded;
        cv::imencode(
          ".jpg", vis, encoded,
          {cv::IMWRITE_JPEG_QUALITY, debug_jpeg_quality_});

        sensor_msgs::msg::CompressedImage compressed;
        compressed.header = frame.header;
        compressed.format = "jpeg";
        compressed.data = std::move(encoded);
        result_img_compressed_pub_->publish(compressed);
      }
    } catch (const cv::Exception & exception) {
      RCLCPP_ERROR_THROTTLE(
        this->get_logger(), *this->get_clock(), 2000,
        "debug image generation failed: %s", exception.what());
    }
  }
}

}  // namespace rm_auto_aim

#include "rclcpp_components/register_node_macro.hpp"
RCLCPP_COMPONENTS_REGISTER_NODE(rm_auto_aim::ArmorDetectorNode)
