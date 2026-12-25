//OpenCV
#include <opencv2/opencv.hpp>
#include <opencv2/imgproc.hpp>                        // 画图、显示调试图
#include <opencv2/highgui.hpp>
#include <opencv2/dnn.hpp>
#include <opencv2/calib3d/calib3d.hpp>                // 装着 cv::solvePnP
//Std
#include <vector>
#include <cstdio>
#include <string>
#include <cstring>
#include <unistd.h>
#include <cstdlib>
#include <csignal>
#include <thread>
#include "pthread.h"
#include <mutex>
#include <atomic>
#include <execinfo.h>                                  // 捕获崩溃信号，打印崩溃堆栈（segv_handler），保证程序挂了也能留下遗言，方便排查。
#include <future>

//Submodules，流水线
#include "entrystage/entryStage_submodule.hpp"
#include "sensor/sensor_submodule.hpp"
#include "detect/preprocess_submodule.hpp"
#include "detect/corner_refine_submodule.hpp"
#include "detect/detect_submodule.hpp"
#include "predict/MultiPolicyPredictor_submodule.hpp"
#include "planner/planner_submodule.hpp"
//定时串口与驱动
#include "timedserial/timed_serial.hpp"
#include "timedserial/serial_interface.hpp"
#if USE_RMCVSERIAL
#include "timedserial/UartIMU/uart_driver.hpp"
#endif
#include "timedserial/UartIMU/mock_driver.hpp"
#if USE_ROS2
#include "communication/ros2/ros_topic_driver.hpp"
#endif

//Math Utils
#include "mathutils/CoordTransformer.hpp"              // 坐标转换器

//Common
#include "common.hpp"
