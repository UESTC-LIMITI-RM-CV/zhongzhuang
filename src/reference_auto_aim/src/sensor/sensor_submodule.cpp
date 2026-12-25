//
// SensorSubModule
// Reads camera or video input. Hardware communication is handled by TimedSerial.
//

#include "sensor_submodule.hpp"

// submodules
#include <chrono>
#include <stdexcept>
#include <thread>
#include <video/video_wrapper.hpp>
#ifdef ENABLE_HIKCAM
#include <hikcam/hikcam_wrapper.hpp>
#endif

namespace sensor
{
    // SensorSubModule 实现
    SensorSubModule::SensorSubModule(const SensorConfig& config, 
                                    const std::string &VideoSource, 
                                    const std::string &flip_image, 
                                    pipeline::bridge::SensorFromSerialAttitudeBridge& attitude_bridge, 
                                    pipeline::bridge::SensorFromSerialRobotStatusBridge& status_bridge) 
        : SubModule(SubModuleName::SENSOR), config_(config), attitude_bridge(attitude_bridge), status_bridge(status_bridge)
    {
        LOGM_S("[sensor_submodule] constructing with video: %s", VideoSource.c_str());
        const bool is_camera_source = (VideoSource == "0");

        // 初始化视频源
        if (is_camera_source)
        {
#ifdef ENABLE_HIKCAM
            video = new HikCamWrapper(config_.camera);
#else
            throw std::runtime_error("camera source requested but ENABLE_HIKCAM is disabled");
#endif
        }
        else
        {
            video = new VideoWrapper(VideoSource);
        }

        if (!video)
        {
            throw std::runtime_error("failed to create video source wrapper");
        }

        // 初始化视频设备
        if (is_camera_source)
        {
            int retry_count = 0;
            while (!video->init())
            {
                ++retry_count;
                if (retry_count == 1 || retry_count % 10 == 0)
                {
                    LOGE_S("[sensor_submodule]Error: Initialize camera stream failed, retrying at 10Hz... (%d)", retry_count);
                }
                std::this_thread::sleep_for(std::chrono::milliseconds(100));
            }

            if (retry_count > 0)
            {
                LOGM_S("[sensor_submodule] camera stream initialized after %d retries", retry_count);
            }
        }
        else if (!video->init())
        {
            throw std::runtime_error("failed to initialize video stream: " + VideoSource);
        }
        LOGM_S("[sensor_submodule] video initialized");

        // 设置图像翻转标志
        if (flip_image == "1")
        {
            is_image_input_flipped = true;
            LOGM_S("[sensor_submodule] Input image will be flipped");
        }
        else
        {
            is_image_input_flipped = false;
        }

        LOGM_S("[sensor_submodule] construction completed");
    }

    SensorSubModule::~SensorSubModule()
    {
        if (video)
        {
            video->close();
            delete video;
        }
    }

    SubModuleResult SensorSubModule::process(std::shared_ptr<ThreadDataPack> data,
                                             const pipeline::BasicTask *parent)
    {
        // 读取图像
        bool state = video->read(data->frame, config_.debug.log_text);
        data->time = std::chrono::high_resolution_clock::now();

        // 读取imu
        data->attitude = attitude_bridge.get().attitude;
        data->robotstatus = status_bridge.get().robotstatus;

        if (!state)
        {
            ++consecutive_read_failures;
            if (consecutive_read_failures == 1 ||
                consecutive_read_failures % 40 == 0)
            {
                LOGE_S("[sensor_submodule]Error: input read failed (%d)",
                       consecutive_read_failures);
            }
            video->close(config_.debug.log_text);
            if (!video->init(config_.debug.log_text))
            {
                LOGE_S("[sensor_submodule]Error: input reopen failed");
            }
            // Prevent a camera fault or an unavailable video file from
            // consuming a complete CPU core in a no-wait retry loop.
            std::this_thread::sleep_for(std::chrono::milliseconds(50));
            return SubModuleResult::FAILURE;
        }
        consecutive_read_failures = 0;

        if (data->frame.empty())
        {
            LOGE_S("[sensor_submodule] empty image");
            return SubModuleResult::FAILURE;
        }

        if (is_image_input_flipped)
        {
            cv::flip(data->frame, data->frame, -1);
        }

        // 显示图像（如果需要）
        if (config_.debug.show_image)
        {
            cv::Mat im2show = data->frame.clone();
            debug_gui::publish("sensor_submodule", std::move(im2show));
        }

        // 调试信息
        if (config_.debug.log_text)
        {
            CNT_FPS(total_fps, {});
        }

        // 成功处理，返回 SUCCESS 表示数据可以传递到下游
        return SubModuleResult::SUCCESS;
    }
}
