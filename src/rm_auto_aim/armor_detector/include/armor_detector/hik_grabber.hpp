// 海康 MVS SDK 取图封装（不经过 ROS，图不进 DDS）
//
// 用法：
//   HikGrabber cam;
//   std::string err;
//   if (!cam.open(cfg, err)) { ... }
//   cv::Mat bgr;
//   while (cam.grab(bgr, err)) { core->detect(bgr); }
//   cam.close();
//
// 头文件里不暴露 MvCameraControl.h，避免所有依赖方都要配 SDK 头文件路径。

#ifndef ARMOR_DETECTOR__HIK_GRABBER_HPP_
#define ARMOR_DETECTOR__HIK_GRABBER_HPP_

#include <opencv2/core.hpp>

#include <cstdint>
#include <string>

namespace armor_detector
{

class HikGrabber
{
public:
  struct Config
  {
    std::string serial_number;      // 非空则按序列号选相机，否则按 device_index
    int device_index = 0;
    int width = 1440;
    int height = 1080;
    int offset_x = 0;
    int offset_y = 0;
    std::string pixel_format = "BayerRG8";
    double exposure_time = 2000.0;  // 微秒
    double gain = 8.0;              // dB
    double frame_rate = 80.0;       // <=0 表示不限速
    int buffer_count = 2;
    int bayer_quality = 0;
    int grab_timeout_ms = 100;
  };

  HikGrabber();
  ~HikGrabber();

  HikGrabber(const HikGrabber &) = delete;
  HikGrabber & operator=(const HikGrabber &) = delete;

  bool open(const Config & config, std::string & error);
  bool grab(cv::Mat & bgr, std::string & error);
  void close();
  bool isOpen() const { return handle_ != nullptr; }

  // 取图分辨率（open 成功后有效）
  int width() const { return width_; }
  int height() const { return height_; }

  // 图像到达上位机那一刻的本机时间（纳秒，system_clock），在色彩转换之前取
  int64_t arrivalNs() const { return last_arrival_ns_; }

  // SDK 自带的主机时间戳，原始值（当前相机为 Unix epoch 毫秒）
  int64_t sdkHostNs() const { return last_sdk_host_ns_; }

  // 统一成 Unix epoch 纳秒。优先使用相机 SDK 时间，缺失时退回到达时间。
  int64_t captureNs() const;

  // Diagnostics for separating frame wait from Bayer conversion.
  int64_t lastGrabWaitNs() const { return last_grab_wait_ns_; }
  int64_t lastConvertNs() const { return last_convert_ns_; }
  double actualExposureUs() const { return actual_exposure_us_; }
  double actualFrameRate() const { return actual_frame_rate_; }

private:
  void * handle_ = nullptr;  // MV_CC_HANDLE，用 void* 隔离 SDK
  bool sdk_initialized_ = false;
  bool grabbing_ = false;
  Config config_;
  int width_ = 0;
  int height_ = 0;
  cv::Mat bgr_;              // 复用缓冲，避免每帧分配
  int64_t last_arrival_ns_ = 0;
  int64_t last_sdk_host_ns_ = 0;
  int64_t last_grab_wait_ns_ = 0;
  int64_t last_convert_ns_ = 0;
  double actual_exposure_us_ = 0.0;
  double actual_frame_rate_ = 0.0;
};

}  // namespace armor_detector

#endif  // ARMOR_DETECTOR__HIK_GRABBER_HPP_
