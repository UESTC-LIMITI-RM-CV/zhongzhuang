// 没有 MVS SDK 时的桩实现：保证相机模式下节点仍能编译，只在运行时报错。
// 编译时由 CMake 二选一（hik_grabber.cpp / hik_grabber_stub.cpp）。

#include "armor_detector/hik_grabber.hpp"

namespace armor_detector
{

HikGrabber::HikGrabber() = default;
HikGrabber::~HikGrabber() = default;

bool HikGrabber::open(const Config & config, std::string & error)
{
  (void)config;
  error = "built without HIKROBOT MVS SDK (pass -DMVS_ROOT=<path> and rebuild)";
  return false;
}

bool HikGrabber::grab(cv::Mat & bgr, std::string & error)
{
  (void)bgr;
  error = "camera support not compiled in";
  return false;
}

void HikGrabber::close() {}

}  // namespace armor_detector
