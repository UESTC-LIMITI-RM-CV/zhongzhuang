#include <cv_bridge/cv_bridge.hpp>
#include <opencv2/highgui.hpp>
#include <opencv2/imgproc.hpp>
#include <rclcpp/rclcpp.hpp>
#include <sensor_msgs/msg/camera_info.hpp>
#include <sensor_msgs/msg/compressed_image.hpp>
#include <sensor_msgs/msg/image.hpp>
#include <std_msgs/msg/string.hpp>
#include <visualization_msgs/msg/marker_array.hpp>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <iomanip>
#include <memory>
#include <optional>
#include <sstream>
#include <string>
#include <utility>
#include <vector>

#include "auto_aim_interfaces/msg/aim_command.hpp"
#include "auto_aim_interfaces/msg/armors.hpp"
#include "auto_aim_interfaces/msg/fire_command.hpp"
#include "auto_aim_interfaces/msg/globalangle.hpp"
#include "auto_aim_interfaces/msg/selected_armor.hpp"
#include "auto_aim_interfaces/msg/target.hpp"
#include "auto_aim_interfaces/msg/tracker_info.hpp"

namespace armor_debug_view
{

class ArmorDebugView : public rclcpp::Node
{
public:
  ArmorDebugView()
  : Node("armor_debug_view")
  {
    image_topic_ = declare_parameter<std::string>("image_topic", "/detector/result_img");
    compressed_image_topic_ =
      declare_parameter<std::string>("compressed_image_topic", "/detector/result_img/compressed");
    use_compressed_image_ = declare_parameter<bool>("use_compressed_image", true);
    camera_info_topic_ = declare_parameter<std::string>("camera_info_topic", "/camera_info");
    task_mode_topic_ = declare_parameter<std::string>("task_mode_topic", "/task_mode");
    armors_topic_ = declare_parameter<std::string>("armors_topic", "/detector/armors");
    raw_armors_topic_ =
      declare_parameter<std::string>("raw_armors_topic", "/detector/armors_raw");
    marker_topic_ = declare_parameter<std::string>("marker_topic", "/detector/marker");
    target_topic_ = declare_parameter<std::string>("target_topic", "/tracker/target");
    tracker_info_topic_ = declare_parameter<std::string>("tracker_info_topic", "/tracker/info");
    selected_topic_ =
      declare_parameter<std::string>("selected_topic", "/choose_Armor/selected_armor");
    aim_topic_ = declare_parameter<std::string>("aim_topic", "/aim_solver/aim_command");
    fire_topic_ = declare_parameter<std::string>("fire_topic", "/fire_control/fire_command");
    global_angle_topic_ =
      declare_parameter<std::string>("global_angle_topic", "/gimbal/global_angle");
    draw_armors_ = declare_parameter<bool>("draw_armors", true);
    window_width_ = declare_parameter<int>("window_width", 1440);
    window_height_ = declare_parameter<int>("window_height", 900);

    if (use_compressed_image_) {
      image_compressed_sub_ = create_subscription<sensor_msgs::msg::CompressedImage>(
        compressed_image_topic_, rclcpp::SensorDataQoS(),
        std::bind(&ArmorDebugView::compressedImageCallback, this, std::placeholders::_1));
    } else {
      image_sub_ = create_subscription<sensor_msgs::msg::Image>(
        image_topic_, rclcpp::SensorDataQoS(),
        std::bind(&ArmorDebugView::imageCallback, this, std::placeholders::_1));
    }
    camera_info_sub_ = create_subscription<sensor_msgs::msg::CameraInfo>(
      camera_info_topic_, rclcpp::SensorDataQoS(),
      std::bind(&ArmorDebugView::cameraInfoCallback, this, std::placeholders::_1));
    task_mode_sub_ = create_subscription<std_msgs::msg::String>(
      task_mode_topic_, 10, std::bind(&ArmorDebugView::taskModeCallback, this, std::placeholders::_1));
    armors_sub_ = create_subscription<auto_aim_interfaces::msg::Armors>(
      armors_topic_, rclcpp::SensorDataQoS(),
      std::bind(&ArmorDebugView::armorsCallback, this, std::placeholders::_1));
    raw_armors_sub_ = create_subscription<auto_aim_interfaces::msg::Armors>(
      raw_armors_topic_, rclcpp::SensorDataQoS(),
      std::bind(&ArmorDebugView::rawArmorsCallback, this, std::placeholders::_1));
    marker_sub_ = create_subscription<visualization_msgs::msg::MarkerArray>(
      marker_topic_, 10, std::bind(&ArmorDebugView::markerCallback, this, std::placeholders::_1));
    target_sub_ = create_subscription<auto_aim_interfaces::msg::Target>(
      target_topic_, rclcpp::SensorDataQoS(),
      std::bind(&ArmorDebugView::targetCallback, this, std::placeholders::_1));
    tracker_info_sub_ = create_subscription<auto_aim_interfaces::msg::TrackerInfo>(
      tracker_info_topic_, 10,
      std::bind(&ArmorDebugView::trackerInfoCallback, this, std::placeholders::_1));
    selected_sub_ = create_subscription<auto_aim_interfaces::msg::SelectedArmor>(
      selected_topic_, 10,
      std::bind(&ArmorDebugView::selectedCallback, this, std::placeholders::_1));
    aim_sub_ = create_subscription<auto_aim_interfaces::msg::AimCommand>(
      aim_topic_, 10, std::bind(&ArmorDebugView::aimCallback, this, std::placeholders::_1));
    fire_sub_ = create_subscription<auto_aim_interfaces::msg::FireCommand>(
      fire_topic_, 10, std::bind(&ArmorDebugView::fireCallback, this, std::placeholders::_1));
    global_angle_sub_ = create_subscription<auto_aim_interfaces::msg::Globalangle>(
      global_angle_topic_, 10,
      std::bind(&ArmorDebugView::globalAngleCallback, this, std::placeholders::_1));

    cv::namedWindow(window_name_, cv::WINDOW_NORMAL);
    cv::resizeWindow(window_name_, std::max(640, window_width_), std::max(480, window_height_));
    timer_ = create_wall_timer(std::chrono::milliseconds(33), std::bind(&ArmorDebugView::render, this));

    RCLCPP_INFO(
      get_logger(),
      "armor_debug_view: image=%s, pnp=%s, raw=%s, target=%s, aim=%s, fire=%s",
      (use_compressed_image_ ? compressed_image_topic_ : image_topic_).c_str(),
      armors_topic_.c_str(), raw_armors_topic_.c_str(),
      target_topic_.c_str(), aim_topic_.c_str(), fire_topic_.c_str());
    RCLCPP_INFO(
      get_logger(),
      "debug data: tracker_info=%s, selected=%s, gimbal=%s, markers=%s, task=%s",
      tracker_info_topic_.c_str(), selected_topic_.c_str(), global_angle_topic_.c_str(),
      marker_topic_.c_str(), task_mode_topic_.c_str());
  }

  ~ArmorDebugView() override
  {
    cv::destroyWindow(window_name_);
  }

private:
  using SteadyClock = std::chrono::steady_clock;
  using ReceiveTime = std::optional<SteadyClock::time_point>;

  void storeImage(
    const cv::Mat & image, const std_msgs::msg::Header & header, const std::string & encoding)
  {
    if (image.empty()) {
      return;
    }

    const auto now = SteadyClock::now();
    if (last_image_callback_) {
      const double dt = std::chrono::duration<double>(now - *last_image_callback_).count();
      if (dt > 1e-6) {
        const double instant_hz = 1.0 / dt;
        image_rate_hz_ =
          image_rate_hz_ <= 0.0 ? instant_hz : 0.9 * image_rate_hz_ + 0.1 * instant_hz;
      }
    }
    last_image_callback_ = now;
    image_rx_ = now;

    image_ = image.clone();
    image_header_ = header;
    image_encoding_ = encoding;
    has_image_ = true;
  }

  void imageCallback(const sensor_msgs::msg::Image::ConstSharedPtr message)
  {
    try {
      const auto cv_image = cv_bridge::toCvShare(message, "bgr8");
      if (!cv_image || cv_image->image.empty()) {
        return;
      }
      storeImage(cv_image->image, message->header, message->encoding);
    } catch (const cv_bridge::Exception & exception) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000, "image conversion failed: %s", exception.what());
    }
  }

  void compressedImageCallback(const sensor_msgs::msg::CompressedImage::ConstSharedPtr message)
  {
    try {
      cv::Mat encoded(
        1, static_cast<int>(message->data.size()), CV_8UC1,
        const_cast<unsigned char *>(message->data.data()));
      const cv::Mat decoded = cv::imdecode(encoded, cv::IMREAD_COLOR);
      if (decoded.empty()) {
        return;
      }
      storeImage(decoded, message->header, "bgr8");
    } catch (const cv::Exception & exception) {
      RCLCPP_WARN_THROTTLE(
        get_logger(), *get_clock(), 2000, "compressed image decode failed: %s", exception.what());
    }
  }

  void cameraInfoCallback(const sensor_msgs::msg::CameraInfo::ConstSharedPtr message)
  {
    camera_info_ = message;
    camera_info_rx_ = SteadyClock::now();
  }

  void taskModeCallback(const std_msgs::msg::String::ConstSharedPtr message)
  {
    task_mode_ = message->data;
    task_mode_rx_ = SteadyClock::now();
  }

  void armorsCallback(const auto_aim_interfaces::msg::Armors::ConstSharedPtr message)
  {
    armors_ = message;
    armors_rx_ = SteadyClock::now();
  }

  void rawArmorsCallback(const auto_aim_interfaces::msg::Armors::ConstSharedPtr message)
  {
    raw_armors_ = message;
    raw_armors_rx_ = SteadyClock::now();
  }

  void markerCallback(const visualization_msgs::msg::MarkerArray::ConstSharedPtr message)
  {
    markers_ = message;
    marker_rx_ = SteadyClock::now();
  }

  void targetCallback(const auto_aim_interfaces::msg::Target::ConstSharedPtr message)
  {
    target_ = message;
    target_rx_ = SteadyClock::now();
  }

  void trackerInfoCallback(const auto_aim_interfaces::msg::TrackerInfo::ConstSharedPtr message)
  {
    tracker_info_ = message;
    tracker_info_rx_ = SteadyClock::now();
  }

  void selectedCallback(const auto_aim_interfaces::msg::SelectedArmor::ConstSharedPtr message)
  {
    selected_ = message;
    selected_rx_ = SteadyClock::now();
  }

  void aimCallback(const auto_aim_interfaces::msg::AimCommand::ConstSharedPtr message)
  {
    aim_ = message;
    aim_rx_ = SteadyClock::now();
  }

  void fireCallback(const auto_aim_interfaces::msg::FireCommand::ConstSharedPtr message)
  {
    fire_ = message;
    fire_rx_ = SteadyClock::now();
  }

  void globalAngleCallback(const auto_aim_interfaces::msg::Globalangle::ConstSharedPtr message)
  {
    global_angle_ = message;
    global_angle_rx_ = SteadyClock::now();
  }

  static std::string stampText(const builtin_interfaces::msg::Time & stamp)
  {
    std::ostringstream stream;
    stream << stamp.sec << "." << std::setw(9) << std::setfill('0') << stamp.nanosec;
    return stream.str();
  }

  static std::string fixed(double value, int precision = 3)
  {
    std::ostringstream stream;
    stream << std::fixed << std::setprecision(precision) << value;
    return stream.str();
  }

  static std::string ageText(const ReceiveTime & received, SteadyClock::time_point now)
  {
    if (!received) {
      return "waiting";
    }
    const double age = std::chrono::duration<double>(now - *received).count();
    std::ostringstream stream;
    if (age < 1.0) {
      stream << std::fixed << std::setprecision(3) << age << "s";
    } else {
      stream << std::fixed << std::setprecision(1) << age << "s";
    }
    return stream.str();
  }

  static cv::Point toPoint(const geometry_msgs::msg::Point & point)
  {
    return {static_cast<int>(std::lround(point.x)), static_cast<int>(std::lround(point.y))};
  }

  static double yawFromQuaternion(const geometry_msgs::msg::Quaternion & q)
  {
    return std::atan2(
      2.0 * (q.w * q.z + q.x * q.y),
      1.0 - 2.0 * (q.y * q.y + q.z * q.z));
  }

  void drawArmors(cv::Mat & canvas) const
  {
    const auto & armors = armors_ ? armors_ : raw_armors_;
    if (!armors) {
      return;
    }

    const cv::Scalar colors[] = {
      cv::Scalar(0, 255, 255),
      cv::Scalar(255, 180, 0),
      cv::Scalar(0, 200, 255),
      cv::Scalar(180, 255, 0),
      cv::Scalar(255, 0, 255),
    };

    int armor_index = 0;
    for (const auto & armor : armors->armors) {
      const cv::Scalar color = colors[armor_index % (sizeof(colors) / sizeof(colors[0]))];
      if (armor.kpts.size() >= 4) {
        std::vector<cv::Point> polygon;
        polygon.reserve(4);
        for (std::size_t i = 0; i < 4; ++i) {
          polygon.emplace_back(toPoint(armor.kpts[i]));
        }
        std::vector<std::vector<cv::Point>> polygons{polygon};
        cv::polylines(canvas, polygons, true, color, 2, cv::LINE_AA);
        const std::string label = armor.number + " / " + armor.type;
        cv::putText(
          canvas, label, polygon[0] + cv::Point(8, 22), cv::FONT_HERSHEY_SIMPLEX, 0.7,
          cv::Scalar(0, 0, 0), 4, cv::LINE_AA);
        cv::putText(
          canvas, label, polygon[0] + cv::Point(8, 22), cv::FONT_HERSHEY_SIMPLEX, 0.7, color,
          2, cv::LINE_AA);
      }
      ++armor_index;
    }
  }

  void addTopicLine(
    std::vector<std::pair<std::string, cv::Scalar>> & lines, const std::string & label,
    const std::string & topic, const ReceiveTime & received, SteadyClock::time_point now) const
  {
    const cv::Scalar green(0, 255, 0);
    const cv::Scalar yellow(0, 255, 255);
    std::ostringstream stream;
    stream << label << " " << topic << " | age=" << ageText(received, now);
    lines.emplace_back(stream.str(), received ? green : yellow);
  }

  void drawInfoPanel(cv::Mat & canvas) const
  {
    using Line = std::pair<std::string, cv::Scalar>;
    std::vector<Line> lines;
    const cv::Scalar white(255, 255, 255);
    const cv::Scalar green(0, 255, 0);
    const cv::Scalar yellow(0, 255, 255);
    const cv::Scalar cyan(255, 255, 0);
    const cv::Scalar red(0, 0, 255);
    const auto now = SteadyClock::now();

    lines.emplace_back("ARMOR DEBUG VIEW", cyan);

    if (has_image_) {
      std::ostringstream image_line;
      image_line << "IMAGE " << image_topic_ << " | " << image_.cols << "x" << image_.rows
                 << " | " << image_encoding_ << " | " << fixed(image_rate_hz_, 1) << " Hz"
                 << " | age=" << ageText(image_rx_, now);
      lines.emplace_back(image_line.str(), green);
      std::ostringstream frame_line;
      frame_line << "FRAME " << image_header_.frame_id << " | stamp="
                 << stampText(image_header_.stamp);
      lines.emplace_back(frame_line.str(), white);
    } else {
      lines.emplace_back("IMAGE " + image_topic_ + " | waiting for image", yellow);
      if (image_topic_ == "/detector/result_img") {
        lines.emplace_back("HINT start detector with debug:=true", yellow);
      }
    }

    addTopicLine(lines, "CAMERA_INFO", camera_info_topic_, camera_info_rx_, now);
    if (camera_info_) {
      std::ostringstream camera_line;
      camera_line << "  fx=" << fixed(camera_info_->k[0], 2)
                  << " fy=" << fixed(camera_info_->k[4], 2)
                  << " cx=" << fixed(camera_info_->k[2], 2)
                  << " cy=" << fixed(camera_info_->k[5], 2);
      lines.emplace_back(camera_line.str(), white);
    }

    const std::size_t raw_count = raw_armors_ ? raw_armors_->armors.size() : 0;
    const std::size_t pnp_count = armors_ ? armors_->armors.size() : 0;
    std::ostringstream detector_line;
    detector_line << "DETECTOR 2D=" << raw_count << " | PNP=" << pnp_count;
    lines.emplace_back(detector_line.str(), pnp_count > 0 ? green : yellow);
    addTopicLine(lines, "  RAW", raw_armors_topic_, raw_armors_rx_, now);
    addTopicLine(lines, "  PNP", armors_topic_, armors_rx_, now);

    if (target_) {
      std::ostringstream target_line;
      target_line << "TRACK " << (target_->tracking ? "YES" : "NO") << " | id=" << target_->id
                  << " | n=" << target_->armors_num << " | yaw=" << fixed(target_->yaw)
                  << " | v_yaw=" << fixed(target_->v_yaw);
      lines.emplace_back(target_line.str(), target_->tracking ? green : yellow);
      std::ostringstream target_state;
      target_state << "  pos=(" << fixed(target_->position.x) << ", "
                   << fixed(target_->position.y) << ", " << fixed(target_->position.z)
                   << ") | vel=(" << fixed(target_->velocity.x) << ", "
                   << fixed(target_->velocity.y) << ", " << fixed(target_->velocity.z) << ")";
      lines.emplace_back(target_state.str(), white);
    } else {
      addTopicLine(lines, "TRACK", target_topic_, target_rx_, now);
    if (target_) {
      const std::string model =
        target_->armors_num <= 1 ? "ARMOR" : "VEHICLE";
      std::ostringstream target_line;
      target_line << "TARGET " << (target_->tracking ? "TRACKING" : "INVALID")
                  << " | id=" << target_->id
                  << " | model=" << model
                  << " | armors=" << target_->armors_num
                  << " | pos=(" << fixed(target_->position.x, 2)
                  << ", " << fixed(target_->position.y, 2)
                  << ", " << fixed(target_->position.z, 2) << ")";
      lines.emplace_back(target_line.str(), target_->tracking ? green : yellow);
    }
    }

    if (tracker_info_) {
      std::ostringstream info_line;
      info_line << "TRACK_INFO pos_diff=" << fixed(tracker_info_->position_diff)
                << " | yaw_diff=" << fixed(tracker_info_->yaw_diff);
      lines.emplace_back(info_line.str(), cyan);
    }

    if (selected_) {
      std::ostringstream selected_line;
      selected_line << "SELECTED " << (selected_->valid ? "VALID" : "INVALID")
                    << " | id=" << selected_->target_id
                    << " | armor=" << selected_->armor_index << "/" << selected_->armors_num
                    << " | pred_yaw=" << fixed(selected_->predicted_yaw)
                    << " | priority=" << fixed(selected_->priority, 2);
      lines.emplace_back(selected_line.str(), selected_->valid ? green : yellow);
    }

    if (aim_) {
      std::ostringstream aim_line;
      aim_line << "AIM " << (aim_->valid ? "VALID" : "INVALID")
               << " | target=" << aim_->target_id << " | armor=" << aim_->armor_index
               << " | yaw=" << fixed(aim_->yaw) << " | pitch=" << fixed(aim_->pitch);
      lines.emplace_back(aim_line.str(), aim_->valid ? green : yellow);
      std::ostringstream aim_state;
      aim_state << "  dist=" << fixed(aim_->distance, 2) << "m | t="
                << fixed(aim_->flight_time, 3) << "s | v="
                << fixed(aim_->bullet_speed, 1) << "m/s | pred=("
                << fixed(aim_->predicted_position.x, 2) << ", "
                << fixed(aim_->predicted_position.y, 2) << ", "
                << fixed(aim_->predicted_position.z, 2) << ")";
      lines.emplace_back(aim_state.str(), white);
    }

    if (fire_) {
      std::ostringstream fire_line;
      fire_line << "FIRE " << (fire_->valid ? "VALID" : "INVALID")
                << " | allowed=" << (fire_->fire_allowed ? "YES" : "NO")
                << " | trigger=" << (fire_->fire_trigger ? "YES" : "NO")
                << " | yerr=" << fixed(fire_->yaw_error) << " | perr=" << fixed(fire_->pitch_error);
      lines.emplace_back(fire_line.str(), fire_->fire_allowed ? green : red);
      std::ostringstream fire_state;
      fire_state << "  stable=" << fixed(fire_->stable_time, 3) << "s | aim_age="
                 << fixed(fire_->aim_command_age, 3) << "s | target=" << fire_->target_id;
      lines.emplace_back(fire_state.str(), white);
    }

    if (global_angle_) {
      std::ostringstream gimbal_line;
      gimbal_line << "GIMBAL " << (global_angle_->valid ? "VALID" : "INVALID")
                  << " | yaw=" << fixed(global_angle_->yaw)
                  << " | pitch=" << fixed(global_angle_->pitch);
      lines.emplace_back(gimbal_line.str(), global_angle_->valid ? green : yellow);
    }

    std::ostringstream marker_line;
    marker_line << "MARKERS " << (markers_ ? markers_->markers.size() : 0)
                << " | age=" << ageText(marker_rx_, now) << " | task=\"" << task_mode_ << "\"";
    lines.emplace_back(marker_line.str(), markers_ ? white : yellow);

    const auto & armors = armors_ ? armors_ : raw_armors_;
    if (armors) {
      int index = 0;
      for (const auto & armor : armors->armors) {
        if (index >= 5) {
          lines.emplace_back("  ... additional armors omitted", yellow);
          break;
        }
        std::ostringstream armor_line;
        armor_line << "A" << index << " " << armor.number << "/" << armor.type << " | pose=("
                   << fixed(armor.pose.position.x, 2) << ", "
                   << fixed(armor.pose.position.y, 2) << ", "
                   << fixed(armor.pose.position.z, 2) << ") | yaw="
                   << fixed(yawFromQuaternion(armor.pose.orientation), 2);
        if (armor.kpts.size() >= 4) {
          armor_line << " | kpts=";
          for (std::size_t i = 0; i < 4; ++i) {
            if (i != 0) {
              armor_line << " ";
            }
            armor_line << "P" << i << "(" << std::lround(armor.kpts[i].x) << ","
                       << std::lround(armor.kpts[i].y) << ")";
          }
        }
        lines.emplace_back(armor_line.str(), white);
        ++index;
      }
    }

    const int line_height = 20;
    const int margin = 10;
    const int max_width = std::max(100, canvas.cols - margin * 2);
    const int max_lines = std::max(1, (canvas.rows - margin * 2 - 16) / line_height);
    if (static_cast<int>(lines.size()) > max_lines) {
      lines.resize(static_cast<std::size_t>(max_lines));
    }

    int panel_width = 0;
    for (const auto & line : lines) {
      int baseline = 0;
      const auto size = cv::getTextSize(line.first, cv::FONT_HERSHEY_SIMPLEX, 0.48, 1, &baseline);
      panel_width = std::max(panel_width, size.width);
    }
    panel_width = std::min(max_width, panel_width + 18);
    const int panel_height = std::min(
      canvas.rows - margin * 2, static_cast<int>(lines.size()) * line_height + 10);

    const cv::Rect panel_rect(margin, margin, panel_width, panel_height);
    cv::Mat roi = canvas(panel_rect);
    cv::Mat shade(roi.size(), roi.type(), cv::Scalar(0, 0, 0));
    cv::addWeighted(shade, 0.72, roi, 0.28, 0.0, roi);

    int y = margin + 18;
    for (const auto & line : lines) {
      cv::putText(
        canvas, line.first, cv::Point(margin + 8, y), cv::FONT_HERSHEY_SIMPLEX, 0.48, line.second,
        1, cv::LINE_AA);
      y += line_height;
    }
  }

  void render()
  {
    cv::Mat canvas;
    if (has_image_) {
      canvas = image_.clone();
      if (draw_armors_) {
        drawArmors(canvas);
      }
      const cv::Point center(canvas.cols / 2, canvas.rows / 2);
      cv::drawMarker(canvas, center, cv::Scalar(255, 255, 255), cv::MARKER_CROSS, 18, 1);
    } else {
      canvas = cv::Mat(720, 1280, CV_8UC3, cv::Scalar(18, 18, 18));
      const auto & active_image_topic =
        use_compressed_image_ ? compressed_image_topic_ : image_topic_;
      cv::putText(
        canvas, "Waiting for camera image: " + active_image_topic, cv::Point(30, 55),
        cv::FONT_HERSHEY_SIMPLEX, 0.9, cv::Scalar(0, 255, 255), 2, cv::LINE_AA);
      cv::putText(
        canvas, "Start armor_detector with debug:=true", cv::Point(30, 100),
        cv::FONT_HERSHEY_SIMPLEX, 0.7, cv::Scalar(0, 255, 255), 2, cv::LINE_AA);
    }

    drawInfoPanel(canvas);
    cv::imshow(window_name_, canvas);
    const int key = cv::waitKey(1) & 0xFF;
    if (key == 'q' || key == 27) {
      rclcpp::shutdown();
    }
  }

  std::string image_topic_;
  std::string compressed_image_topic_;
  std::string camera_info_topic_;
  std::string task_mode_topic_;
  std::string armors_topic_;
  std::string raw_armors_topic_;
  std::string marker_topic_;
  std::string target_topic_;
  std::string tracker_info_topic_;
  std::string selected_topic_;
  std::string aim_topic_;
  std::string fire_topic_;
  std::string global_angle_topic_;
  bool draw_armors_{true};
  bool use_compressed_image_{true};
  int window_width_{1440};
  int window_height_{900};
  const std::string window_name_{"Armor Debug View"};

  rclcpp::Subscription<sensor_msgs::msg::Image>::SharedPtr image_sub_;
  rclcpp::Subscription<sensor_msgs::msg::CompressedImage>::SharedPtr image_compressed_sub_;
  rclcpp::Subscription<sensor_msgs::msg::CameraInfo>::SharedPtr camera_info_sub_;
  rclcpp::Subscription<std_msgs::msg::String>::SharedPtr task_mode_sub_;
  rclcpp::Subscription<auto_aim_interfaces::msg::Armors>::SharedPtr armors_sub_;
  rclcpp::Subscription<auto_aim_interfaces::msg::Armors>::SharedPtr raw_armors_sub_;
  rclcpp::Subscription<visualization_msgs::msg::MarkerArray>::SharedPtr marker_sub_;
  rclcpp::Subscription<auto_aim_interfaces::msg::Target>::SharedPtr target_sub_;
  rclcpp::Subscription<auto_aim_interfaces::msg::TrackerInfo>::SharedPtr tracker_info_sub_;
  rclcpp::Subscription<auto_aim_interfaces::msg::SelectedArmor>::SharedPtr selected_sub_;
  rclcpp::Subscription<auto_aim_interfaces::msg::AimCommand>::SharedPtr aim_sub_;
  rclcpp::Subscription<auto_aim_interfaces::msg::FireCommand>::SharedPtr fire_sub_;
  rclcpp::Subscription<auto_aim_interfaces::msg::Globalangle>::SharedPtr global_angle_sub_;
  rclcpp::TimerBase::SharedPtr timer_;

  cv::Mat image_;
  std_msgs::msg::Header image_header_;
  std::string image_encoding_;
  bool has_image_{false};
  double image_rate_hz_{0.0};
  ReceiveTime last_image_callback_;
  ReceiveTime image_rx_;
  ReceiveTime camera_info_rx_;
  ReceiveTime task_mode_rx_;
  ReceiveTime armors_rx_;
  ReceiveTime raw_armors_rx_;
  ReceiveTime marker_rx_;
  ReceiveTime target_rx_;
  ReceiveTime tracker_info_rx_;
  ReceiveTime selected_rx_;
  ReceiveTime aim_rx_;
  ReceiveTime fire_rx_;
  ReceiveTime global_angle_rx_;

  sensor_msgs::msg::CameraInfo::ConstSharedPtr camera_info_;
  std::string task_mode_{"<not received>"};
  auto_aim_interfaces::msg::Armors::ConstSharedPtr armors_;
  auto_aim_interfaces::msg::Armors::ConstSharedPtr raw_armors_;
  visualization_msgs::msg::MarkerArray::ConstSharedPtr markers_;
  auto_aim_interfaces::msg::Target::ConstSharedPtr target_;
  auto_aim_interfaces::msg::TrackerInfo::ConstSharedPtr tracker_info_;
  auto_aim_interfaces::msg::SelectedArmor::ConstSharedPtr selected_;
  auto_aim_interfaces::msg::AimCommand::ConstSharedPtr aim_;
  auto_aim_interfaces::msg::FireCommand::ConstSharedPtr fire_;
  auto_aim_interfaces::msg::Globalangle::ConstSharedPtr global_angle_;
};

}  // namespace armor_debug_view

int main(int argc, char ** argv)
{
  rclcpp::init(argc, argv);
  rclcpp::spin(std::make_shared<armor_debug_view::ArmorDebugView>());
  rclcpp::shutdown();
  return 0;
}
