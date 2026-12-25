#ifndef _ONNXMODULE_HPP_
#define _ONNXMODULE_HPP_

#include <opencv2/core.hpp>
#include <opencv2/imgproc.hpp>
#include <onnxruntime_cxx_api.h>
#include "common.hpp"
#include "../backend.hpp"
#include <memory>
#include <string>
#include <vector>

class ONNX : public BackEnd
{
public:
    static constexpr int INPUT_W = 640;
    static constexpr int INPUT_H = 512;
    static constexpr int TOPK_NUM = 128;
    static constexpr float CONF_THRESH = 0.65f; 
    static constexpr float LOGIT_THRESH = 0.619f; 
    static constexpr float NMS_THRESH = 0.45f;

    explicit ONNX(const std::string &onnx_file);

    ~ONNX() override = default;

    ONNX(const ONNX &) = delete;
    ONNX operator=(const ONNX &) = delete;

    void operator()(const cv::Mat &src, std::vector<bbox_t> &det) override;

private:
    // [本地化-ONNX Runtime] 只替换推理执行器，输入图像和 bbox_t 输出接口保持不变。
    Ort::Env env_;
    Ort::SessionOptions session_options_;
    std::unique_ptr<Ort::Session> session_;
    std::string input_name_;
    std::string output_name_;
    std::vector<int64_t> input_shape_;
};

#endif /* _ONNXMODULE_HPP_ */
