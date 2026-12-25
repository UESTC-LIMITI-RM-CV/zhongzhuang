// 海康 MVS SDK 取图实现
// 只保留"打开 -> 取一帧 -> 关闭"三件事，不涉及任何 ROS 类型。

#include "armor_detector/hik_grabber.hpp"

#include <MvCameraControl.h>

#include <chrono>
#include <cstring>
#include <sstream>

namespace armor_detector
{
namespace
{

std::string errorCode(const int code)
{
  std::ostringstream stream;
  stream << "0x" << std::hex << std::uppercase << static_cast<unsigned int>(code);
  return stream.str();
}

template<typename T, std::size_t N>
std::string fixedString(const T (& value)[N])
{
  const auto * text = reinterpret_cast<const char *>(value);
  return std::string(text, strnlen(text, N));
}

std::string serialNumberOf(const MV_CC_DEVICE_INFO & info)
{
  if (info.nTLayerType == MV_USB_DEVICE) {
    return fixedString(info.SpecialInfo.stUsb3VInfo.chSerialNumber);
  }
  if (info.nTLayerType == MV_GIGE_DEVICE) {
    return fixedString(info.SpecialInfo.stGigEInfo.chSerialNumber);
  }
  return {};
}

}  // namespace

HikGrabber::HikGrabber() = default;

HikGrabber::~HikGrabber()
{
  close();
  if (sdk_initialized_) {
    MV_CC_Finalize();
    sdk_initialized_ = false;
  }
}

bool HikGrabber::open(const Config & config, std::string & error)
{
  config_ = config;
  error.clear();

  if (handle_ != nullptr) {
    error = "camera already opened";
    return false;
  }

  if (!sdk_initialized_) {
    const int init_result = MV_CC_Initialize();
    if (init_result != MV_OK) {
      error = "MV_CC_Initialize failed: " + errorCode(init_result);
      return false;
    }
    sdk_initialized_ = true;
  }

  // ---- 枚举设备 ----
  MV_CC_DEVICE_INFO_LIST devices{};
  const int enum_result = MV_CC_EnumDevices(MV_GIGE_DEVICE | MV_USB_DEVICE, &devices);
  if (enum_result != MV_OK) {
    error = "MV_CC_EnumDevices failed: " + errorCode(enum_result);
    return false;
  }
  if (devices.nDeviceNum == 0) {
    error = "no HIKROBOT camera found";
    return false;
  }

  // ---- 选相机：优先序列号 ----
  MV_CC_DEVICE_INFO * selected = nullptr;
  if (!config_.serial_number.empty()) {
    for (unsigned int i = 0; i < devices.nDeviceNum; ++i) {
      if (serialNumberOf(*devices.pDeviceInfo[i]) == config_.serial_number) {
        selected = devices.pDeviceInfo[i];
        break;
      }
    }
    if (selected == nullptr) {
      error = "serial number not found: " + config_.serial_number;
      return false;
    }
  } else {
    if (config_.device_index < 0 || static_cast<unsigned int>(config_.device_index) >= devices.nDeviceNum) {
      error = "device_index out of range (found " + std::to_string(devices.nDeviceNum) + ")";
      return false;
    }
    selected = devices.pDeviceInfo[config_.device_index];
  }

  // ---- 建句柄 / 打开 ----
  int result = MV_CC_CreateHandle(&handle_, selected);
  if (result != MV_OK) {
    handle_ = nullptr;
    error = "MV_CC_CreateHandle failed: " + errorCode(result);
    return false;
  }

  result = MV_CC_OpenDevice(handle_);
  if (result != MV_OK) {
    MV_CC_DestroyHandle(handle_);
    handle_ = nullptr;
    error = "MV_CC_OpenDevice failed: " + errorCode(result);
    return false;
  }

  // GigE 相机设最优包长，降低丢包
  if (selected->nTLayerType == MV_GIGE_DEVICE) {
    const int packet_size = MV_CC_GetOptimalPacketSize(handle_);
    if (packet_size > 0) {
      MV_CC_SetIntValueEx(handle_, "GevSCPSPacketSize", packet_size);
    }
  }

  // ---- 采集模式 ----
  MV_CC_SetEnumValueByString(handle_, "AcquisitionMode", "Continuous");
  MV_CC_SetEnumValueByString(handle_, "TriggerMode", "Off");

  MV_CC_SetIntValueEx(handle_, "OffsetX", config_.offset_x);
  MV_CC_SetIntValueEx(handle_, "OffsetY", config_.offset_y);
  MV_CC_SetIntValueEx(handle_, "Width", config_.width);
  MV_CC_SetIntValueEx(handle_, "Height", config_.height);
  MV_CC_SetEnumValueByString(handle_, "PixelFormat", config_.pixel_format.c_str());
  MV_CC_SetImageNodeNum(handle_, static_cast<unsigned int>(config_.buffer_count));
  MV_CC_SetBayerCvtQuality(handle_, static_cast<unsigned int>(config_.bayer_quality));

  // ---- 曝光 / 增益：必须关自动，否则亮度每帧都变 ----
  MV_CC_SetEnumValueByString(handle_, "ExposureAuto", "Off");
  MV_CC_SetEnumValueByString(handle_, "GainAuto", "Off");
  MV_CC_SetFloatValue(handle_, "ExposureTime", static_cast<float>(config_.exposure_time));
  MV_CC_SetFloatValue(handle_, "Gain", static_cast<float>(config_.gain));

  if (config_.frame_rate > 0.0) {
    MV_CC_SetBoolValue(handle_, "AcquisitionFrameRateEnable", true);
    MV_CC_SetFloatValue(
      handle_, "AcquisitionFrameRate", static_cast<float>(config_.frame_rate));
  } else {
    MV_CC_SetBoolValue(handle_, "AcquisitionFrameRateEnable", false);
  }

  MVCC_FLOATVALUE exposure_value{};
  if (MV_CC_GetFloatValue(handle_, "ExposureTime", &exposure_value) == MV_OK) {
    actual_exposure_us_ = exposure_value.fCurValue;
  }
  MVCC_FLOATVALUE frame_rate_value{};
  if (
    MV_CC_GetFloatValue(handle_, "AcquisitionFrameRate", &frame_rate_value) == MV_OK)
  {
    actual_frame_rate_ = frame_rate_value.fCurValue;
  }

  // 实际生效的分辨率
  width_ = config_.width;
  height_ = config_.height;

  result = MV_CC_StartGrabbing(handle_);
  if (result != MV_OK) {
    MV_CC_CloseDevice(handle_);
    MV_CC_DestroyHandle(handle_);
    handle_ = nullptr;
    error = "MV_CC_StartGrabbing failed: " + errorCode(result);
    return false;
  }
  grabbing_ = true;
  return true;
}

bool HikGrabber::grab(cv::Mat & bgr, std::string & error)
{
  error.clear();
  if (handle_ == nullptr || !grabbing_) {
    error = "camera not opened";
    return false;
  }

  MV_FRAME_OUT frame{};
  const auto get_begin = std::chrono::steady_clock::now();
  const int get_result = MV_CC_GetImageBuffer(handle_, &frame, config_.grab_timeout_ms);
  const auto get_end = std::chrono::steady_clock::now();
  if (get_result != MV_OK) {
    error = "MV_CC_GetImageBuffer failed: " + errorCode(get_result);
    return false;
  }
  last_grab_wait_ns_ = std::chrono::duration_cast<std::chrono::nanoseconds>(
    get_end - get_begin).count();

  // 图像刚到达上位机内存 —— 在这里打时间戳，早于后面的色彩转换
  last_arrival_ns_ = std::chrono::duration_cast<std::chrono::nanoseconds>(
                       std::chrono::system_clock::now().time_since_epoch())
                       .count();
  last_sdk_host_ns_ = frame.stFrameInfo.nHostTimeStamp;

  const int w = static_cast<int>(frame.stFrameInfo.nWidth);
  const int h = static_cast<int>(frame.stFrameInfo.nHeight);
  const std::size_t need = static_cast<std::size_t>(w) * h * 3U;

  if (bgr_.rows != h || bgr_.cols != w || bgr_.type() != CV_8UC3) {
    bgr_.create(h, w, CV_8UC3);
  }

  // 直接转 BGR：检测核心要求 BGR 输入
  MV_CC_PIXEL_CONVERT_PARAM_EX conversion{};
  conversion.nWidth = static_cast<unsigned int>(w);
  conversion.nHeight = static_cast<unsigned int>(h);
  conversion.enSrcPixelType = frame.stFrameInfo.enPixelType;
  conversion.pSrcData = frame.pBufAddr;
  conversion.nSrcDataLen = frame.stFrameInfo.nFrameLen;
  conversion.enDstPixelType = PixelType_Gvsp_BGR8_Packed;
  conversion.pDstBuffer = bgr_.data;
  conversion.nDstBufferSize = static_cast<unsigned int>(need);

  const int convert_result = MV_CC_ConvertPixelTypeEx(handle_, &conversion);
  last_convert_ns_ = std::chrono::duration_cast<std::chrono::nanoseconds>(
    std::chrono::steady_clock::now() - get_end).count();
  MV_CC_FreeImageBuffer(handle_, &frame);

  if (convert_result != MV_OK) {
    error = "MV_CC_ConvertPixelTypeEx failed: " + errorCode(convert_result);
    return false;
  }

  bgr = bgr_;  // 浅拷贝，下一帧会覆盖；调用方要么同步用完，要么 clone
  return true;
}

int64_t HikGrabber::captureNs() const
{
  if (last_sdk_host_ns_ <= 0) return last_arrival_ns_;

  // This MVS runtime reports nHostTimeStamp as Unix epoch milliseconds.
  // Accept nanosecond values too, in case another SDK version changes units.
  constexpr int64_t kMillisecondEpochLimit = 10'000'000'000'000LL;
  if (last_sdk_host_ns_ < kMillisecondEpochLimit) {
    return last_sdk_host_ns_ * 1'000'000LL;
  }
  return last_sdk_host_ns_;
}

void HikGrabber::close()
{
  if (handle_ == nullptr) return;
  if (grabbing_) {
    MV_CC_StopGrabbing(handle_);
    grabbing_ = false;
  }
  MV_CC_CloseDevice(handle_);
  MV_CC_DestroyHandle(handle_);
  handle_ = nullptr;
}

}  // namespace armor_detector
