#include "cam_wrapper.hpp"
#include "hikcam_wrapper.hpp"
#include <iostream>

namespace
{
const char *BayerPatternToString(HikCamWrapper::BayerPattern pattern)
{
    switch (pattern)
    {
    case HikCamWrapper::BayerPattern::RG:
        return "BayerRG";
    case HikCamWrapper::BayerPattern::GB:
        return "BayerGB";
    case HikCamWrapper::BayerPattern::AUTO:
    default:
        return "AUTO";
    }
}

int PixelTypeToCvType(unsigned int pixel_type)
{
    switch (pixel_type)
    {
    case PixelType_Gvsp_BayerRG8:
    case PixelType_Gvsp_BayerGB8:
        return CV_8UC1;
    case PixelType_Gvsp_BayerRG10:
    case PixelType_Gvsp_BayerRG12:
    case PixelType_Gvsp_BayerRG16:
    case PixelType_Gvsp_BayerGB10:
    case PixelType_Gvsp_BayerGB12:
    case PixelType_Gvsp_BayerGB16:
        return CV_16UC1;
    default:
        return -1;
    }
}
}

HikCamWrapper::HikCamWrapper(const CameraRuntimeConfig &config, int dev_num,
                             BayerPattern bayer_pattern)
    : exposure(0.0),
      gain(0.0),
      cam_handle(nullptr),
      dev_num(dev_num),
      fail_cnt(0),
      config_(config),
      pData(nullptr),
      pDataForBGR(nullptr),
      nDataSize(0),
      configured_bayer_pattern_(bayer_pattern),
      bayer_pattern_(bayer_pattern)
{
    memset(&stParam, 0, sizeof(MVCC_INTVALUE));
    memset(&stOutFrame, 0, sizeof(MV_FRAME_OUT));
}

bool HikCamWrapper::init(bool debug)
{
    int nRet = MV_OK;
    do
    {
        MV_CC_DEVICE_INFO_LIST stDeviceList;
        memset(&stDeviceList, 0, sizeof(MV_CC_DEVICE_INFO_LIST));

        //枚举设备
        nRet = MV_CC_EnumDevices(MV_USB_DEVICE, &stDeviceList);
        if (MV_OK != nRet)
        {
            if (debug)
                std::cout << "Enum Devices Fail!" << std::endl;
            break;
        }
        for (unsigned int i = 0; i < stDeviceList.nDeviceNum; i++)
        {
            MV_CC_DEVICE_INFO *pDeviceInfo = stDeviceList.pDeviceInfo[i];
            if (NULL == pDeviceInfo)
            {
                continue;
            }
            if (debug)
            {
                std::cout << "[device " << i << "]:\n"
                          << std::endl;
                PrintDeviceInfo(pDeviceInfo);
            }
        }
        if (stDeviceList.nDeviceNum == 0)
        {
            if (debug)
                std::cout << "Find No Devices!" << std::endl;
            // [相机初始化修复] 原代码在无设备时仍保留 MV_OK，导致上层误判初始化成功。
            nRet = MV_E_NODATA;
            break;
        }
        if (dev_num >= stDeviceList.nDeviceNum)
        {
            if (debug)
                std::cout << "Out Of Device Index" << std::endl;
            nRet = MV_E_PARAMETER;
            break;
        }
        
        if (debug)
            std::cout << "Camera index: " << dev_num << std::endl;

        // 选择设备并创建句柄
        nRet = MV_CC_CreateHandle(&cam_handle, stDeviceList.pDeviceInfo[dev_num]);

        if (MV_OK != nRet)
        {
            if (debug)
                std::cout << "MV_CC_CreateHandle Fail! nRet " << std::hex << nRet << std::endl;
            break;
        }

        // 打开设备
        nRet = MV_CC_OpenDevice(cam_handle);
        if (MV_OK != nRet)
        {
            if (debug)
                std::cout << "MV_CC_OpenDevice Fail! nRet " << std::hex << nRet << std::endl;
            break;
        }

        // [本车相机适配-替换] 原实现只关闭 TriggerMode；现在一次应用完整运行参数。
        // 本车只有一台相机，固定使用 device 0；运行参数由 launch.cfg 传入。
        // 这里与队友 ROS 2 相机驱动保持相同的连续采集、分辨率、曝光和增益配置。
        if (!configureCamera(debug))
        {
            nRet = MV_E_PARAMETER;
            break;
        }

        // 根据相机最终采用的像素格式确定 Bayer 排列。
        if (configured_bayer_pattern_ == BayerPattern::AUTO)
        {
            MVCC_ENUMVALUE stPixelFormat;
            memset(&stPixelFormat, 0, sizeof(MVCC_ENUMVALUE));
            nRet = MV_CC_GetPixelFormat(cam_handle, &stPixelFormat);
            if (MV_OK != nRet)
            {
                if (debug)
                    std::cout << "MV_CC_GetPixelFormat Fail! nRet " << std::hex << nRet << std::endl;
                break;
            }

            if (!updateBayerPatternFromPixelType(stPixelFormat.nCurValue))
            {
                if (debug)
                    std::cout << "Unsupported pixel format for HikCamWrapper: 0x"
                              << std::hex << stPixelFormat.nCurValue << std::dec << std::endl;
                break;
            }

            if (debug)
                std::cout << "Detected Bayer pattern: " << BayerPatternToString(bayer_pattern_) << std::endl;
        }
        else
        {
            bayer_pattern_ = configured_bayer_pattern_;
        }

        // ch:获取数据包大小 | en:Get payload size
        nRet = MV_CC_GetIntValue(cam_handle, "PayloadSize", &stParam);
        if (MV_OK != nRet)
        {
            if (debug)
                std::cout << "Get PayloadSize fail! nRet " << std::hex << nRet << std::endl;
            break;
        }

        // 开始取流
        nRet = MV_CC_StartGrabbing(cam_handle);
        if (MV_OK != nRet)
        {
            if (debug)
                std::cout << "MV_CC_StartGarbbing Fail! nRet" << std::hex << nRet << std::endl;
            break;
        }

        pData = (unsigned char *)malloc(sizeof(unsigned char) * stParam.nCurValue);

        nDataSize = stParam.nCurValue;

        for (int i = 0; i < 10; i++)
        {
            nRet = MV_CC_GetImageBuffer(cam_handle, &stOutFrame, 1000);
            if (MV_OK != nRet)
            {
                if (debug)
                    std::cout << "Fail To Read First 10 Frames" << std::endl;
            }
            if (NULL != stOutFrame.pBufAddr)
            {
                nRet = MV_CC_FreeImageBuffer(cam_handle, &stOutFrame);
                if (nRet != MV_OK)
                {
                    if (debug)
                        std::cout << "Free Image Buffer fail! nRet " << std::hex << nRet << std::endl;
                    break;
                }
            }
        }
    } while (0);

    if (nRet != MV_OK)
    {
        close(debug);
        return false;
    }
    fail_cnt = 0;
    return true;
}

bool HikCamWrapper::close(bool debug)
{
    if (debug)
        std::cout << "closing camera...\n";
    int nRet = MV_OK;

    if (cam_handle == nullptr)
    {
        if (pData)
        {
            free(pData);
            pData = nullptr;
        }
        if (debug)
            std::cout << "HikCam handle is null, skip SDK close calls" << std::endl;
        return true;
    }

    if (NULL != stOutFrame.pBufAddr)
    {
        int freeRet = MV_CC_FreeImageBuffer(cam_handle, &stOutFrame);
        if (freeRet != MV_OK && debug)
        {
            std::cout << "Free Image Buffer before close fail! nRet " << std::hex << freeRet << std::endl;
        }
        memset(&stOutFrame, 0, sizeof(MV_FRAME_OUT));
    }

    // 停止取流
    // end grab image
    nRet = MV_CC_StopGrabbing(cam_handle);
    if (MV_OK != nRet)
    {
        if (debug)
            std::cout << "MV_CC_StopGrabbing fail! nRet " << nRet << std::endl;
    }

    // 关闭设备
    // close device
    nRet = MV_CC_CloseDevice(cam_handle);
    if (MV_OK != nRet)
    {
        if (debug)
            std::cout << "MV_CC_CloseDevice fail! nRet " << nRet << std::endl;
    }

    // 销毁句柄
    // destroy handle
    nRet = MV_CC_DestroyHandle(cam_handle);
    if (MV_OK != nRet)
    {
        if (debug)
            std::cout << "MV_CC_DestroyHandle fail! nRet " << nRet << std::endl;
    }
    cam_handle = nullptr;
    if (pData)
    {
        free(pData);
        pData = nullptr;
    }
    if (debug)
        std::cout << "HikCam Close Success" << std::endl;
    return nRet == MV_OK;
}

HikCamWrapper::~HikCamWrapper()
{
    close();
}

bool HikCamWrapper::read(cv::Mat &src, bool debug)
{
    if (fail_cnt > 10)
    {
        close(debug);
        if (!init(debug))
        {
            return false;
        }
    }

    int nRet = MV_CC_GetImageBuffer(cam_handle, &stOutFrame, config_.grab_timeout_ms);
    //int nRet = MV_CC_GetOneFrameTimeout(cam_handle, pData, nDataSize, &stImageInfo, 20);

    if (MV_OK != nRet)
    {
        if (debug)
            std::cout << "MV_CC_GetImageBuffer fail! nRet" << nRet << std::endl;
        fail_cnt++;
        return false;
    }

    //nRet = MV_CC_ConvertPixelType(cam_handle, &stConvertParam);
    //src = cv::Mat(stImageInfo.nHeight, stImageInfo.nWidth, CV_8UC3, pDataForBGR);
    cv::Mat _src;
    const unsigned int pixel_type = stOutFrame.stFrameInfo.enPixelType;
    const int cv_type = PixelTypeToCvType(pixel_type);

    if (cv_type < 0)
    {
        static bool unexpected_pixel_type_logged = false;
        if (!unexpected_pixel_type_logged)
        {
            std::cerr << "[HikCamWrapper] Reject unsupported pixel type: 0x"
                      << std::hex << pixel_type << std::dec << std::endl;
            unexpected_pixel_type_logged = true;
        }

        if (NULL != stOutFrame.pBufAddr)
        {
            int freeRet = MV_CC_FreeImageBuffer(cam_handle, &stOutFrame);
            if (freeRet != MV_OK)
            {
                if (debug)
                    std::cout << "Free Image Buffer fail! nRet " << std::hex << freeRet << std::endl;
                fail_cnt++;
                return false;
            }
            memset(&stOutFrame, 0, sizeof(MV_FRAME_OUT));
        }

        fail_cnt++;
        return false;
    }

    _src = cv::Mat(stOutFrame.stFrameInfo.nHeight, stOutFrame.stFrameInfo.nWidth, cv_type, stOutFrame.pBufAddr);

    cv::cvtColor(_src, src, getCvBayerConversionCode());
    
    if (NULL != stOutFrame.pBufAddr)
    {
        nRet = MV_CC_FreeImageBuffer(cam_handle, &stOutFrame);
        if (nRet != MV_OK)
        {
            if (debug)
                std::cout << "Free Image Buffer fail! nRet " << std::hex << nRet << std::endl;
            fail_cnt++;
            return false;
        }
        memset(&stOutFrame, 0, sizeof(MV_FRAME_OUT));
    }
    fail_cnt = 0;
    return true;
}

bool HikCamWrapper::PrintDeviceInfo(MV_CC_DEVICE_INFO *pstMVDevInfo)
{
    if (NULL == pstMVDevInfo)
    {
        printf("The Pointer of pstMVDevInfo is NULL!\n");
        return false;
    }
    if (pstMVDevInfo->nTLayerType == MV_GIGE_DEVICE)
    {
        int nIp1 = ((pstMVDevInfo->SpecialInfo.stGigEInfo.nCurrentIp & 0xff000000) >> 24);
        int nIp2 = ((pstMVDevInfo->SpecialInfo.stGigEInfo.nCurrentIp & 0x00ff0000) >> 16);
        int nIp3 = ((pstMVDevInfo->SpecialInfo.stGigEInfo.nCurrentIp & 0x0000ff00) >> 8);
        int nIp4 = (pstMVDevInfo->SpecialInfo.stGigEInfo.nCurrentIp & 0x000000ff);

        // ch:打印当前相机ip和用户自定义名字 | en:print current ip and user defined name
        printf("Device Model Name: %s\n", pstMVDevInfo->SpecialInfo.stGigEInfo.chModelName);
        printf("CurrentIp: %d.%d.%d.%d\n", nIp1, nIp2, nIp3, nIp4);
        printf("UserDefinedName: %s\n\n", pstMVDevInfo->SpecialInfo.stGigEInfo.chUserDefinedName);
    }
    else if (pstMVDevInfo->nTLayerType == MV_USB_DEVICE)
    {
        printf("Device Model Name: %s\n", pstMVDevInfo->SpecialInfo.stUsb3VInfo.chModelName);
        printf("UserDefinedName: %s\n\n", pstMVDevInfo->SpecialInfo.stUsb3VInfo.chUserDefinedName);
    }
    else
    {
        printf("Not support.\n");
    }

    return true;
}

int HikCamWrapper::getFps()
{
    if (cam_handle == nullptr)
    {
        std::cerr << "[HikCamWrapper] getFps called with null camera handle" << std::endl;
        return 0;
    }

    MV_CC_GetImageInfo(cam_handle, &stCamInfo);
    return stCamInfo.fFrameRateValue;
}

cv::Size HikCamWrapper::getSize()
{
    if (cam_handle == nullptr)
    {
        std::cerr << "[HikCamWrapper] getSize called with null camera handle" << std::endl;
        return cv::Size(0, 0);
    }

    MV_CC_GetImageInfo(cam_handle, &stCamInfo);
    return cv::Size(stOutFrame.stFrameInfo.nWidth, stOutFrame.stFrameInfo.nHeight);
}

bool HikCamWrapper::setBrightness(int brightness)
{
    if (cam_handle == nullptr)
    {
        std::cerr << "[HikCamWrapper] setBrightness called with null camera handle" << std::endl;
        return false;
    }

    return MV_CC_SetBrightness(cam_handle, brightness) == MV_OK;
}

void HikCamWrapper::setBayerPattern(BayerPattern bayer_pattern)
{
    configured_bayer_pattern_ = bayer_pattern;
    bayer_pattern_ = bayer_pattern;
}

bool HikCamWrapper::updateBayerPatternFromPixelType(unsigned int pixel_type)
{
    switch (pixel_type)
    {
    case PixelType_Gvsp_BayerRG8:
    case PixelType_Gvsp_BayerRG10:
    case PixelType_Gvsp_BayerRG12:
    case PixelType_Gvsp_BayerRG16:
        bayer_pattern_ = BayerPattern::RG;
        return true;
    case PixelType_Gvsp_BayerGB8:
    case PixelType_Gvsp_BayerGB10:
    case PixelType_Gvsp_BayerGB12:
    case PixelType_Gvsp_BayerGB16:
        bayer_pattern_ = BayerPattern::GB;
        return true;
    default:
        return false;
    }
}

int HikCamWrapper::getCvBayerConversionCode() const
{
    switch (bayer_pattern_)
    {
    case BayerPattern::RG:
        // [本车相机适配-修正] MVS BayerRG 是 RGGB；使用完整排列名避免 OpenCV
        // 短名 BayerRG2BGR（实际为 BGGR）造成红蓝互换。此处输出 BGR。
        return cv::COLOR_BayerRGGB2BGR;
    case BayerPattern::GB:
        return cv::COLOR_BayerGBRG2BGR;
    case BayerPattern::AUTO:
    default:
        return cv::COLOR_BayerRGGB2BGR;
    }
}

bool HikCamWrapper::configureCamera(bool debug)
{
    // [本车相机适配-新增] 参数值与队友 camera.yaml 对齐，不改变后续流水线。
    auto require = [debug](int result, const char *operation) {
        if (result != MV_OK && debug)
            std::cerr << "[HikCamWrapper] " << operation << " failed: 0x"
                      << std::hex << result << std::dec << std::endl;
        return result == MV_OK;
    };

    if (!require(MV_CC_SetEnumValueByString(cam_handle, "AcquisitionMode", "Continuous"),
                 "set AcquisitionMode=Continuous") ||
        !require(MV_CC_SetEnumValueByString(cam_handle, "TriggerMode", "Off"),
                 "set TriggerMode=Off"))
        return false;

    // 设置 ROI 前先归零偏移，避免相机中保存的旧配置使 Width/Height 设置失败。
    if (!require(MV_CC_SetIntValueEx(cam_handle, "OffsetX", 0), "reset OffsetX") ||
        !require(MV_CC_SetIntValueEx(cam_handle, "OffsetY", 0), "reset OffsetY") ||
        !require(MV_CC_SetIntValueEx(cam_handle, "Width", config_.width), "set Width") ||
        !require(MV_CC_SetIntValueEx(cam_handle, "Height", config_.height), "set Height") ||
        !require(MV_CC_SetIntValueEx(cam_handle, "OffsetX", config_.offset_x), "set OffsetX") ||
        !require(MV_CC_SetIntValueEx(cam_handle, "OffsetY", config_.offset_y), "set OffsetY"))
        return false;

    if (!require(MV_CC_SetEnumValueByString(cam_handle, "PixelFormat", "BayerRG8"),
                 "set PixelFormat=BayerRG8"))
        return false;

    // 固定曝光和增益，避免自动参数变化造成检测阈值和颜色漂移。
    if (!require(MV_CC_SetEnumValueByString(cam_handle, "ExposureAuto", "Off"),
                 "set ExposureAuto=Off") ||
        !require(MV_CC_SetEnumValueByString(cam_handle, "GainAuto", "Off"),
                 "set GainAuto=Off") ||
        !require(MV_CC_SetFloatValue(cam_handle, "ExposureTime", config_.exposure_time_us),
                 "set ExposureTime") ||
        !require(MV_CC_SetFloatValue(cam_handle, "Gain", config_.gain_db), "set Gain"))
        return false;

    // frame_rate <= 0 与队友配置一致：关闭限帧，使用相机最高帧率。
    const bool limit_fps = config_.frame_rate > 0.0;
    if (!require(MV_CC_SetBoolValue(cam_handle, "AcquisitionFrameRateEnable", limit_fps),
                 "set AcquisitionFrameRateEnable"))
        return false;
    if (limit_fps &&
        !require(MV_CC_SetFloatValue(cam_handle, "AcquisitionFrameRate", config_.frame_rate),
                 "set AcquisitionFrameRate"))
        return false;

    if (!require(MV_CC_SetImageNodeNum(cam_handle, config_.buffer_count), "set buffer_count"))
        return false;
    // 部分 MVS/相机版本不支持此选项；失败不影响取流。
    const int quality_ret = MV_CC_SetBayerCvtQuality(cam_handle, config_.bayer_quality);
    if (quality_ret != MV_OK && debug)
        std::cerr << "[HikCamWrapper] Bayer conversion quality is unsupported: 0x"
                  << std::hex << quality_ret << std::dec << std::endl;

    return true;
}
