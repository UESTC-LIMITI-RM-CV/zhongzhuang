#include "ONNX.hpp"
#include <opencv2/dnn/dnn.hpp>
#include <algorithm>
#include <cmath>
#include <numeric>
#include <stdexcept>

// sigmoid 激活函数，把网络的原始输出映射到 0~1 的置信度
static inline float sigmoid(float x) {
    return 1.0f / (1.0f + std::exp(-x));
}

ONNX::ONNX(const std::string &onnx_file)
    : BackEnd(),
      env_(ORT_LOGGING_LEVEL_WARNING, "auto-aim"),
      session_options_()
{
    // [本地化-ONNX Runtime] 第一阶段使用 CPU Provider 验证模型契约和完整数据流。
    // ORT 1.24 on aarch64 selects an unsupported com.ms NHWC MaxPool kernel
    // with ENABLE_ALL. Keep the model and algorithm unchanged and use the
    // highest optimization level supported by this runtime.
    session_options_.SetGraphOptimizationLevel(GraphOptimizationLevel::ORT_ENABLE_EXTENDED);
    session_options_.SetExecutionMode(ExecutionMode::ORT_SEQUENTIAL);
    session_options_.SetIntraOpNumThreads(8);
    session_options_.SetInterOpNumThreads(1);
    session_options_.AddConfigEntry("session.intra_op.allow_spinning", "0");
    session_options_.AddConfigEntry("session.inter_op.allow_spinning", "0");
    session_ = std::make_unique<Ort::Session>(env_, onnx_file.c_str(), session_options_);

    if (session_->GetInputCount() != 1 || session_->GetOutputCount() < 1) {
        throw std::runtime_error("[ONNX Runtime] expected one input and at least one output");
    }

    // 5. 获取模型的输入名、输出名，以及输入张量的形状
    Ort::AllocatorWithDefaultOptions allocator;
    input_name_ = session_->GetInputNameAllocated(0, allocator).get();
    output_name_ = session_->GetOutputNameAllocated(0, allocator).get();
    input_shape_ = session_->GetInputTypeInfo(0).GetTensorTypeAndShapeInfo().GetShape();

    // 本项目预处理固定输出 RGB 1x3x512x640；动态维度也按此固定下来。
    const std::vector<int64_t> expected_shape{1, 3, INPUT_H, INPUT_W};
    if (input_shape_.size() != expected_shape.size()) {
        throw std::runtime_error("[ONNX Runtime] model input rank is not NCHW");
    }
    for (std::size_t i = 0; i < input_shape_.size(); ++i) {
        if (input_shape_[i] <= 0) {
            input_shape_[i] = expected_shape[i];
        } else if (input_shape_[i] != expected_shape[i]) {
            throw std::runtime_error("[ONNX Runtime] model input shape is not 1x3x512x640");
        }
    }

    LOGM_S("[ONNX Runtime] model loaded on CPU: input=%s output=%s",
           input_name_.c_str(), output_name_.c_str());
}

void ONNX::operator()(const cv::Mat &src, std::vector<bbox_t> &det)
{
    det.clear();

    if (src.cols != INPUT_W || src.rows != INPUT_H) {
        LOGW_S("[ONNX_ROCM]Warning: preprocess output size mismatch, expected %d %d but got %d %d",
               INPUT_W, INPUT_H, src.cols, src.rows);
    }
    // 8. 把 OpenCV 的 BGR 图像转成神经网络需要的 NCHW float 张量（归一化到 0~1）
    cv::Mat blob;
    // 参数：输入图，输出，缩放因子(1/255归一化)，输出尺寸(空，保持原尺寸)，均值(0)，是否交换RB(false)，是否裁剪(false)
    cv::dnn::blobFromImage(src, blob, 1.0 / 255.0, cv::Size(), cv::Scalar(0, 0, 0), false, false);

    if (!blob.isContinuous()) {
        blob = blob.clone();
    }

    const std::size_t input_element_count = blob.total();
    auto memory_info = Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault);
    auto input_tensor = Ort::Value::CreateTensor<float>(
        memory_info,
        reinterpret_cast<float *>(blob.data),
        input_element_count,
        input_shape_.data(),
        input_shape_.size());
    // 10. 执行推理（核心）
    const char *input_names[] = {input_name_.c_str()};
    const char *output_names[] = {output_name_.c_str()};
    auto outputs = session_->Run(
        Ort::RunOptions{nullptr}, input_names, &input_tensor, 1, output_names, 1);

    if (outputs.empty() || !outputs[0].IsTensor()) {
        throw std::runtime_error("[ONNX Runtime] model returned no tensor output");
    }

    auto output_info = outputs[0].GetTensorTypeAndShapeInfo();
    if (output_info.GetElementType() != ONNX_TENSOR_ELEMENT_DATA_TYPE_FLOAT) {
        throw std::runtime_error("[ONNX Runtime] model output is not float32");
    }

    float *output_data = outputs[0].GetTensorMutableData<float>();
    const std::size_t output_element_count = output_info.GetElementCount();
    // 12. 核心数学：22 代表每个预测框有 22 个数据
    // [4个点*2坐标=8, 置信度=1, 颜色4种, 类别9种] = 22
    const int stride = 22;
    if (output_element_count % stride != 0) {
        throw std::runtime_error("[ONNX Runtime] output does not match the 22-value detector format");
    }
    
    const int num_anchors = static_cast<int>(output_element_count / stride);
    // [本地化-ONNX Runtime] 首帧打印真实输出契约，避免只凭模型文件名推测。
    static bool output_contract_logged = false;
    if (!output_contract_logged) {
        LOGM_S("[ONNX Runtime] verified output: %d x %d (%zu float32 values)",
               num_anchors, stride, output_element_count);
        output_contract_logged = true;
    }

    std::vector<cv::Rect> boxes_nms;
    std::vector<float> scores_nms;
    std::vector<bbox_t> temp_bboxes;
    // 预分配内存，避免频繁扩容
    boxes_nms.reserve(128);
    scores_nms.reserve(128);
    temp_bboxes.reserve(128);
    // 13. 遍历 20160 个预测框
    for (int i = 0; i < num_anchors; i++) {
        float* ptr = output_data + i * stride;
        // 第一步过滤：先看置信度（第 9 个数据，索引为 8）
        if (ptr[8] < LOGIT_THRESH) {
            continue;
        }

        float conf = sigmoid(ptr[8]);
        
        // 第二步解析颜色（第 10~13 个数据，索引为 9~12）
        // 0: 红, 1: 蓝, 2: 灰, 3: 别的
        int color_id = 0;
        float max_color_val = ptr[9];
        for (int c = 1; c < 4; c++) {
            if (ptr[9 + c] > max_color_val) {
                max_color_val = ptr[9 + c];
                color_id = c;
            }
        }
        if (color_id == 2 || color_id == 3) {
            continue;
        }// 不处理灰色和未知
        // 第三步解析装甲板编号（第 14~22 个数据，索引为 13~21）
        int class_id = 0;
        float max_class_val = ptr[13];
        for (int c = 1; c < 9; c++) {
            if (ptr[13 + c] > max_class_val) {
                max_class_val = ptr[13 + c];
                class_id = c;
            }
        }
        // 映射编号逻辑（根据训练时的类名）
        if (class_id == 7 || class_id == 8) {
            class_id = 9;// 基地/前哨站
        } else if (class_id == 0) {
            class_id = 7;// 机器人
        } else if (class_id == 6) {
            class_id = 8;
        }
        // 颜色交换（因为模型输出的红蓝可能和代码定义相反）
        if (color_id == 0) {
            color_id = 1;
        } else if (color_id == 1) {
            color_id = 0;
        }
        // 创建最终的 bbox
        bbox_t box;
        box.confidence = conf;
        box.color_id = color_id;
        box.tag_id = class_id;
        box.source = DetectionSource::NEURAL_NETWORK;

        float x_min = 1e5f;
        float y_min = 1e5f;
        float x_max = -1e5f;
        float y_max = -1e5f;
        // 第四步：提取 4 个角点（前 8 个数据，索引 0~7）
        for (int k = 0; k < 4; k++) {
            float x = ptr[2 * k];
            float y = ptr[2 * k + 1];
            // 顺便算出外包矩形，给 NMS 用
            box.pts[k].x = x;
            box.pts[k].y = y;

            x_min = std::min(x_min, x);
            x_max = std::max(x_max, x);
            y_min = std::min(y_min, y);
            y_max = std::max(y_max, y);
        }

        temp_bboxes.push_back(box);
        // 第五步：准备 NMS 的输入，稍微扩大一点框，防止相互抑制
        float w = x_max - x_min;
        float h = y_max - y_min;
        boxes_nms.push_back(cv::Rect(x_min - 0.1f * w, y_min - 0.1f * h, w * 1.2f, h * 1.2f));
        scores_nms.push_back(conf);
    }
    // 14. 非极大值抑制（NMS），干掉重叠的假框
    std::vector<int> indices;
    cv::dnn::NMSBoxes(boxes_nms, scores_nms, CONF_THRESH, NMS_THRESH, indices);
    // 15. 提取存活下来的框，并按照置信度降序排序
    det.reserve(indices.size());
    for (int idx : indices) {
        det.push_back(temp_bboxes[idx]);
    }

    std::sort(det.begin(), det.end(), std::greater<bbox_t>());
}
