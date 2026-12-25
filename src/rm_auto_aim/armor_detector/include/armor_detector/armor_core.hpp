// 装甲板检测核心算法（纯 OpenCV + ONNX，不依赖 ROS）
//
// 设计原则：算法与 ROS 完全解耦。
//   - 本文件只做：letterbox -> 推理 -> 解码 -> NMS -> 角点精修
//   - 不订阅话题、不发布消息、不开窗口
//   - 输入 BGR 图，输出结构体列表
//
// 四角点顺序固定：0 左上、1 左下、2 右下、3 右上（与 0526.onnx 训练时一致）

#ifndef ARMOR_DETECTOR__ARMOR_CORE_HPP_
#define ARMOR_DETECTOR__ARMOR_CORE_HPP_

#include <opencv2/core.hpp>

#include <memory>
#include <string>
#include <vector>

namespace armor_detector
{

struct Detection
{
  std::vector<cv::Point2f> pts;  // 4 个角点，原图坐标
  cv::Rect box;                  // 外接框（NMS 用）
  float conf = 0.0F;             // 置信度
  int color = 3;                 // 0 蓝 1 红 2 紫 3 无
  int number = 0;                // 0 哨兵 1~5 6 前哨站 7 基地 8 基地大
};

class ArmorCore
{
public:
  struct Params
  {
    std::string model_path;
    // 可选的低延迟模型。当前为 640x480 输入，供 OpenVINO GPU 路径使用。
    std::string fast_model_path;
    // 与当前设备匹配的 TensorRT engine，建议使用 FP16。
    std::string tensorrt_engine_path;
    int input_size = 640;
    float score_threshold = 0.5F;
    float nms_threshold = 0.3F;
    float refine_max_shift = 12.0F;  // 精修位移超过该值则退回原始角点
    bool enable_refine = true;
    bool prefer_tensorrt = false;
    bool prefer_openvino_gpu = true;
    int source_width = 1440;
    int source_height = 1080;
  };

  struct Timing
  {
    double preprocess_ms{0.0};
    double inference_ms{0.0};
    double postprocess_ms{0.0};
  };

  explicit ArmorCore(const Params & params);
  ~ArmorCore();

  // 输入 BGR 图，返回去重后的检测结果（不做任何绘制）
  std::vector<Detection> detect(const cv::Mat & bgr);

  // 绘制结果，供节点把画面发到调试话题
  static void draw(cv::Mat & img, const std::vector<Detection> & dets);

  int inputSize() const { return params_.input_size; }
  bool refineEnabled() const { return params_.enable_refine; }
  bool openvinoActive() const;
  bool tensorrtActive() const;
  Timing lastTiming() const { return last_timing_; }
  std::string backendName() const;
  std::string backendFallbackReason() const;

private:
  struct OrtState;
  struct OpenVinoState;
  struct TensorRtState;

  Params params_;
  std::unique_ptr<OrtState> ort_;
  std::unique_ptr<OpenVinoState> openvino_;
  std::unique_ptr<TensorRtState> tensorrt_;
  std::string backend_fallback_reason_;
  Timing last_timing_;
};

}  // namespace armor_detector

#endif  // ARMOR_DETECTOR__ARMOR_CORE_HPP_
