//
// Inherit from auto-aim/others/hikcam_warpper/warpper_head.hpp commit 58e05e7e Guanqi He on 21-05-24.
// Modified by Haoran Jiang on 21-10-02: Updated the framework.
// Capture image from input sources
//

#ifndef CAM_CAM_WRAPPER_H
#define CAM_CAM_WRAPPER_H

//packages
#include <opencv2/core/core.hpp>

/**
 * @brief [本车相机适配-新增] 本车唯一一台相机的运行参数。
 *
 * 放在通用相机接口旁，保证主程序、视频模式和海康子模块看到完全相同的配置定义。
 */
struct CameraRuntimeConfig
{
    int width = 1440;
    int height = 1080;
    int offset_x = 0;
    int offset_y = 0;
    double exposure_time_us = 2000.0;
    double gain_db = 8.0;
    double frame_rate = 0.0; // <= 0 表示不限制帧率，使用相机最高帧率。
    unsigned int buffer_count = 2;
    unsigned int bayer_quality = 0;
    unsigned int grab_timeout_ms = 100;
};

/**
 * @brief A virtual class for wrapper of camera and video files
 * 一个用于封装相机和视频文件的虚拟类
 */
class WrapperHead
{
public:
    virtual ~WrapperHead() = default;
    ;
    virtual bool init(bool debug = false) = 0;
    virtual bool read(cv::Mat &src, bool debug = false) = 0;
    virtual bool setBrightness(int brightness) = 0;
    virtual int getFps() = 0;
    virtual cv::Size getSize() = 0;
    virtual bool close(bool debug = false) = 0;
};

#endif //CAM_CAM_WRAPPER_H
