// 装甲板检测核心算法实现
// 算法逻辑来自 lookl/auto_detector.cpp，未做修改：
//   letterbox -> 0526.onnx 推理 -> 解析 22 列 -> NMS -> 传统角点精修
//
// 只有两点适配：
//   1. 模型从全局变量改成类成员
//   2. 输出从"直接画图"改成"返回结构体"，绘制拆到 draw()

#include "armor_detector/armor_core.hpp"
#if defined(ARMOR_DETECTOR_HAS_TENSORRT)
#include "armor_detector/tensorrt_preprocess.hpp"
#endif

#include <onnxruntime_cxx_api.h>
#if defined(ARMOR_DETECTOR_HAS_OPENVINO)
#include <openvino/openvino.hpp>
#endif
#if defined(ARMOR_DETECTOR_HAS_TENSORRT)
#include <NvInfer.h>
#include <cuda_fp16.h>
#include <cuda_runtime_api.h>
#endif
#include <opencv2/dnn.hpp>
#include <opencv2/imgproc.hpp>

#include <algorithm>
#include <array>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <exception>
#include <fstream>
#include <stdexcept>
#include <string>
#include <utility>
#include <vector>

namespace armor_detector
{
namespace
{

constexpr int kOnnxRuntimeThreads = 8;

// 精修单条灯条：沿主轴往外走，找"亮 -> 暗"跳变最大的点
bool refine_one_bar(
  const cv::Mat & gray, const cv::Point2f & top, const cv::Point2f & bottom,
  cv::Point2f & out_top, cv::Point2f & out_bottom)
{
  out_top = top;
  out_bottom = bottom;

  cv::Point2f d = bottom - top;
  float len = static_cast<float>(cv::norm(d));
  if (len < 10.f) return false;

  cv::Point2f axis = d / len;
  cv::Point2f perp(-axis.y, axis.x);
  cv::Point2f center = (top + bottom) * 0.5f;

  const int half_w = std::max(1, (int)(len * 0.12f));

  float sum = 0.f;
  int cnt = 0;
  for (int t = -(int)(len * 0.3f); t <= (int)(len * 0.3f); ++t) {
    cv::Point2f p = center + axis * (float)t;
    int x = cvRound(p.x), y = cvRound(p.y);
    if (x < 0 || y < 0 || x >= gray.cols || y >= gray.rows) continue;
    sum += gray.at<uchar>(y, x);
    ++cnt;
  }
  if (cnt == 0) return false;
  const float ref = sum / (float)cnt;
  if (ref < 20.f) return false;

  auto find_end = [&](int dir, cv::Point2f & out) -> bool {
    std::vector<cv::Point2f> cands;
    const int steps = (int)(len * 0.35f);
    for (int off = -half_w; off <= half_w; ++off) {
      cv::Point2f start = center + axis * (len * 0.35f * dir) + perp * (float)off;
      float best_diff = 0.f;
      cv::Point2f best(-1.f, -1.f);
      for (int t = 0; t < steps; ++t) {
        cv::Point2f cur = start + axis * (float)(t * dir);
        cv::Point2f prev = start + axis * (float)((t - 1) * dir);
        int cx = cvRound(cur.x), cy = cvRound(cur.y);
        int px = cvRound(prev.x), py = cvRound(prev.y);
        if (cx < 0 || cy < 0 || cx >= gray.cols || cy >= gray.rows) break;
        if (px < 0 || py < 0 || px >= gray.cols || py >= gray.rows) continue;
        float prev_v = gray.at<uchar>(py, px);
        float cur_v = gray.at<uchar>(cy, cx);
        float diff = prev_v - cur_v;
        if (diff > best_diff && prev_v > ref * 0.5f) {
          best_diff = diff;
          best = prev;
        }
      }
      if (best.x >= 0.f) cands.push_back(best);
    }
    if (cands.empty()) return false;
    cv::Point2f m(0.f, 0.f);
    for (auto & c : cands) m += c;
    out = m / (float)cands.size();
    return true;
  };

  bool ok_a = find_end(-1, out_top);
  bool ok_b = find_end(+1, out_bottom);
  return ok_a || ok_b;
}

// 4 个角点 -> 左右两条灯条 -> 各自精修 -> 拼回 4 个角点
std::vector<cv::Point2f> refine_corners(
  const cv::Mat & gray, const std::vector<cv::Point2f> & p)
{
  std::vector<cv::Point2f> out = p;
  refine_one_bar(gray, p[0], p[1], out[0], out[1]);  // 左灯条
  refine_one_bar(gray, p[3], p[2], out[3], out[2]);  // 右灯条
  return out;
}

std::vector<Detection> decode_detections(
  const float * output_data, int N, int C, float r, float padX, float padY,
  const cv::Mat & bgr, const ArmorCore::Params & params)
{
  std::vector<Detection> dets;
  if (output_data == nullptr || C != 22) return dets;

  const float threshold = std::clamp(params.score_threshold, 1e-6F, 1.0F - 1e-6F);
  const float logit_threshold = std::log(threshold / (1.0F - threshold));
  for (int i = 0; i < N; ++i) {
    const float * row = output_data + static_cast<std::size_t>(i) * C;
    if (row[8] < logit_threshold) continue;

    const float conf = 1.0F / (1.0F + std::exp(-row[8]));
    if (conf < params.score_threshold) continue;

    Detection d;
    d.conf = conf;
    d.pts.resize(4);
    for (int k = 0; k < 4; ++k) {
      d.pts[k].x = (row[2 * k] - padX) / r;
      d.pts[k].y = (row[2 * k + 1] - padY) / r;
    }
    d.color = static_cast<int>(std::max_element(row + 9, row + 13) - (row + 9));
    d.number = static_cast<int>(std::max_element(row + 13, row + 22) - (row + 13));

    float x0 = d.pts[0].x, x1 = x0, y0 = d.pts[0].y, y1 = y0;
    for (int k = 1; k < 4; ++k) {
      x0 = std::min(x0, d.pts[k].x);
      x1 = std::max(x1, d.pts[k].x);
      y0 = std::min(y0, d.pts[k].y);
      y1 = std::max(y1, d.pts[k].y);
    }
    d.box = cv::Rect(cv::Point((int)x0, (int)y0), cv::Point((int)x1, (int)y1));
    dets.push_back(d);
  }

  if (dets.empty()) return dets;

  std::vector<cv::Rect> nms_boxes;
  std::vector<float> nms_scores;
  nms_boxes.reserve(dets.size());
  nms_scores.reserve(dets.size());
  for (const auto & d : dets) {
    nms_boxes.push_back(d.box);
    nms_scores.push_back(d.conf);
  }

  std::vector<int> keep;
  cv::dnn::NMSBoxes(
    nms_boxes, nms_scores, params.score_threshold, params.nms_threshold, keep);

  cv::Mat gray;
  if (params.enable_refine && !keep.empty()) {
    cv::cvtColor(bgr, gray, cv::COLOR_BGR2GRAY);
  }

  std::vector<Detection> result;
  result.reserve(keep.size());
  for (int idx : keep) {
    Detection d = dets[idx];
    if (params.enable_refine) {
      std::vector<cv::Point2f> rp = refine_corners(gray, d.pts);
      for (int k = 0; k < 4; ++k) {
        if (cv::norm(rp[k] - d.pts[k]) > params.refine_max_shift) {
          rp = d.pts;
          break;
        }
      }
      d.pts = rp;
    }
    result.push_back(d);
  }
  return result;
}

}  // namespace

struct ArmorCore::OrtState
{
  OrtState(const std::string & model_path)
  : env(ORT_LOGGING_LEVEL_WARNING, "armor_detector"),
    memory_info(Ort::MemoryInfo::CreateCpu(OrtArenaAllocator, OrtMemTypeDefault))
  {
    Ort::SessionOptions options;
    options.SetIntraOpNumThreads(kOnnxRuntimeThreads);
    options.SetInterOpNumThreads(1);
    options.SetExecutionMode(ExecutionMode::ORT_SEQUENTIAL);
    // ORT 1.24 on aarch64 turns this model's MaxPool into a version-incompatible
    // com.ms.internal.nhwc kernel when ALL optimizations are enabled.
    options.SetGraphOptimizationLevel(GraphOptimizationLevel::ORT_ENABLE_EXTENDED);
    options.AddConfigEntry("session.intra_op.allow_spinning", "0");
    options.AddConfigEntry("session.inter_op.allow_spinning", "0");
    session = std::make_unique<Ort::Session>(env, model_path.c_str(), options);

    Ort::AllocatorWithDefaultOptions allocator;
    input_name = session->GetInputNameAllocated(0, allocator).get();
    output_name = session->GetOutputNameAllocated(0, allocator).get();
  }

  Ort::Env env;
  Ort::MemoryInfo memory_info;
  std::unique_ptr<Ort::Session> session;
  std::string input_name;
  std::string output_name;
};

struct ArmorCore::OpenVinoState
{
#if defined(ARMOR_DETECTOR_HAS_OPENVINO)
  OpenVinoState(
    const std::string & model_path, int source_width, int source_height)
  : input_shape{
      1, static_cast<std::size_t>(source_height),
      static_cast<std::size_t>(source_width), 3}
  {
    auto model = core.read_model(model_path);
    const auto model_input_shape = model->input(0).get_shape();
    if (model_input_shape.size() != 4) {
      throw std::runtime_error("OpenVINO model input must be NCHW");
    }
    scale_x = static_cast<float>(model_input_shape[3]) / static_cast<float>(source_width);
    scale_y = static_cast<float>(model_input_shape[2]) / static_cast<float>(source_height);
    if (std::abs(scale_x - scale_y) > 1e-4F) {
      throw std::runtime_error(
              "OpenVINO source and model aspect ratios differ; using CPU letterbox");
    }

    ov::preprocess::PrePostProcessor preprocess(model);
    preprocess.input()
      .tensor()
      .set_element_type(ov::element::u8)
      .set_layout("NHWC")
      .set_shape(input_shape)
      .set_color_format(ov::preprocess::ColorFormat::BGR);
    preprocess.input()
      .preprocess()
      .resize(ov::preprocess::ResizeAlgorithm::RESIZE_LINEAR)
      .convert_element_type(ov::element::f16)
      .convert_color(ov::preprocess::ColorFormat::RGB)
      .scale(255.0);
    preprocess.input().model().set_layout("NCHW");
    model = preprocess.build();

    compiled_model = core.compile_model(
      model, "GPU",
      ov::hint::performance_mode(ov::hint::PerformanceMode::LATENCY));
    request = compiled_model.create_infer_request();
  }

  ov::Core core;
  ov::CompiledModel compiled_model;
  ov::InferRequest request;
  ov::Shape input_shape;
  float scale_x;
  float scale_y;
#endif
};

#if defined(ARMOR_DETECTOR_HAS_TENSORRT)
struct ArmorCore::TensorRtState
{
  class Logger final : public nvinfer1::ILogger
  {
  public:
    void log(Severity severity, const char * message) noexcept override
    {
      if (severity <= Severity::kWARNING) {
        std::fprintf(stderr, "[TensorRT] %s\n", message);
      }
    }
  };

  struct Result
  {
    const float * data{nullptr};
    int rows{0};
    int cols{0};
    float scale{1.0F};
    float pad_x{0.0F};
    float pad_y{0.0F};
    double preprocess_ms{0.0};
    double inference_ms{0.0};
  };

  static std::size_t volume(const nvinfer1::Dims & dims)
  {
    std::size_t result = 1;
    for (int i = 0; i < dims.nbDims; ++i) {
      if (dims.d[i] <= 0) {
        throw std::runtime_error("TensorRT engine contains a dynamic tensor dimension");
      }
      result *= static_cast<std::size_t>(dims.d[i]);
    }
    return result;
  }

  static void checkCuda(cudaError_t error, const char * action)
  {
    if (error != cudaSuccess) {
      throw std::runtime_error(
              std::string(action) + " failed: " + cudaGetErrorString(error));
    }
  }

  static std::size_t dataTypeSize(nvinfer1::DataType type)
  {
    switch (type) {
      case nvinfer1::DataType::kFLOAT:
        return sizeof(float);
      case nvinfer1::DataType::kHALF:
        return sizeof(__half);
      default:
        throw std::runtime_error("unsupported TensorRT tensor data type");
    }
  }

  TensorRtState(
    const std::string & engine_path, int source_width, int source_height)
  : source_width(source_width), source_height(source_height)
  {
    std::ifstream input(engine_path, std::ios::binary);
    if (!input) {
      throw std::runtime_error("cannot open TensorRT engine: " + engine_path);
    }
    input.seekg(0, std::ios::end);
    const auto size = static_cast<std::size_t>(input.tellg());
    input.seekg(0, std::ios::beg);
    std::vector<char> serialized(size);
    input.read(serialized.data(), static_cast<std::streamsize>(serialized.size()));
    if (!input || serialized.empty()) {
      throw std::runtime_error("failed to read TensorRT engine: " + engine_path);
    }

    runtime.reset(nvinfer1::createInferRuntime(logger));
    if (!runtime) {
      throw std::runtime_error("failed to create TensorRT runtime");
    }
    engine.reset(runtime->deserializeCudaEngine(serialized.data(), serialized.size()));
    if (!engine) {
      throw std::runtime_error("failed to deserialize TensorRT engine");
    }
    context.reset(engine->createExecutionContext());
    if (!context) {
      throw std::runtime_error("failed to create TensorRT execution context");
    }

    for (int i = 0; i < engine->getNbIOTensors(); ++i) {
      const char * name = engine->getIOTensorName(i);
      const auto mode = engine->getTensorIOMode(name);
      if (mode == nvinfer1::TensorIOMode::kINPUT) {
        input_name = name;
        input_dims = engine->getTensorShape(name);
        input_type = engine->getTensorDataType(name);
      } else if (mode == nvinfer1::TensorIOMode::kOUTPUT) {
        output_name = name;
        output_dims = engine->getTensorShape(name);
        output_type = engine->getTensorDataType(name);
      }
    }
    if (input_name.empty() || output_name.empty()) {
      throw std::runtime_error("TensorRT engine must have one input and one output");
    }
    if (input_dims.nbDims != 4 || input_dims.d[0] != 1 || input_dims.d[1] != 3 ||
      output_dims.nbDims != 3)
    {
      throw std::runtime_error("unexpected TensorRT input/output dimensions");
    }

    input_size = input_dims.d[2];
    if (input_dims.d[3] != input_size || input_size <= 0) {
      throw std::runtime_error("TensorRT input must be square");
    }
    output_rows = output_dims.d[1];
    output_cols = output_dims.d[2];
    if (output_rows <= 0 || output_cols != 22) {
      throw std::runtime_error("unexpected TensorRT detection output shape");
    }

    input_bytes = volume(input_dims) * dataTypeSize(input_type);
    output_bytes = volume(output_dims) * dataTypeSize(output_type);
    source_bytes =
      static_cast<std::size_t>(source_width) * source_height * 3U * sizeof(unsigned char);
    checkCuda(cudaMalloc(&device_source, source_bytes), "cudaMalloc(source)");
    checkCuda(cudaMalloc(&device_input, input_bytes), "cudaMalloc(input)");
    checkCuda(cudaMalloc(&device_output, output_bytes), "cudaMalloc(output)");
    checkCuda(cudaMallocHost(&host_output, output_bytes), "cudaMallocHost(output)");
    checkCuda(cudaStreamCreate(&stream), "cudaStreamCreate");
    if (!context->setTensorAddress(input_name.c_str(), device_input) ||
      !context->setTensorAddress(output_name.c_str(), device_output))
    {
      throw std::runtime_error("failed to bind TensorRT tensors");
    }
  }

  ~TensorRtState()
  {
    if (stream) cudaStreamDestroy(stream);
    if (host_output) cudaFreeHost(host_output);
    if (device_input) cudaFree(device_input);
    if (device_output) cudaFree(device_output);
    if (device_source) cudaFree(device_source);
    context.reset();
    engine.reset();
    runtime.reset();
  }

  Result infer(const cv::Mat & bgr)
  {
    const auto preprocess_start = std::chrono::steady_clock::now();
    const int S = input_size;
    const float r = std::min(S / static_cast<float>(bgr.cols), S / static_cast<float>(bgr.rows));
    const int nw = static_cast<int>(bgr.cols * r);
    const int nh = static_cast<int>(bgr.rows * r);
    if (input_type != nvinfer1::DataType::kHALF) {
      throw std::runtime_error("GPU preprocess expects a TensorRT FP16 input");
    }
    if (
      bgr.type() != CV_8UC3 ||
      bgr.cols != source_width || bgr.rows != source_height)
    {
      throw std::runtime_error("camera frame does not match TensorRT source size");
    }

    cv::Mat contiguous;
    const cv::Mat * image = &bgr;
    if (!bgr.isContinuous()) {
      contiguous = bgr.clone();
      image = &contiguous;
    }
    checkCuda(
      cudaMemcpyAsync(
        device_source, image->data, source_bytes, cudaMemcpyHostToDevice, stream),
      "cudaMemcpyAsync(source)");
    launchBgrToRgbHalfNchw(
      static_cast<const unsigned char *>(device_source), source_width, source_height,
      static_cast<__half *>(device_input), S, r,
      (S - nw) / 2, (S - nh) / 2, stream);
    const auto preprocess_end = std::chrono::steady_clock::now();

    if (!context->enqueueV3(stream)) {
      throw std::runtime_error("TensorRT enqueueV3 failed");
    }
    checkCuda(
      cudaMemcpyAsync(host_output, device_output, output_bytes, cudaMemcpyDeviceToHost, stream),
      "cudaMemcpyAsync(output)");
    checkCuda(cudaStreamSynchronize(stream), "cudaStreamSynchronize");
    const auto inference_end = std::chrono::steady_clock::now();
    const double preprocess_ms =
      std::chrono::duration<double, std::milli>(preprocess_end - preprocess_start).count();
    const double inference_ms =
      std::chrono::duration<double, std::milli>(inference_end - preprocess_end).count();

    if (output_type == nvinfer1::DataType::kFLOAT) {
      const float * data = static_cast<const float *>(host_output);
      return Result{
        data, output_rows, output_cols, r,
        (S - nw) / 2.0F, (S - nh) / 2.0F, preprocess_ms, inference_ms};
    }

    output_float.resize(static_cast<std::size_t>(output_rows * output_cols));
    const auto * src = static_cast<const __half *>(host_output);
    for (std::size_t i = 0; i < output_float.size(); ++i) {
      output_float[i] = __half2float(src[i]);
    }
    return Result{
      output_float.data(), output_rows, output_cols, r,
      (S - nw) / 2.0F, (S - nh) / 2.0F, preprocess_ms, inference_ms};
  }

  Logger logger;
  std::unique_ptr<nvinfer1::IRuntime> runtime;
  std::unique_ptr<nvinfer1::ICudaEngine> engine;
  std::unique_ptr<nvinfer1::IExecutionContext> context;
  std::string input_name;
  std::string output_name;
  nvinfer1::Dims input_dims{};
  nvinfer1::Dims output_dims{};
  nvinfer1::DataType input_type{nvinfer1::DataType::kFLOAT};
  nvinfer1::DataType output_type{nvinfer1::DataType::kFLOAT};
  int input_size{0};
  int output_rows{0};
  int output_cols{0};
  std::size_t input_bytes{0};
  std::size_t output_bytes{0};
  std::size_t source_bytes{0};
  int source_width{0};
  int source_height{0};
  void * device_source{nullptr};
  void * device_input{nullptr};
  void * device_output{nullptr};
  void * host_output{nullptr};
  cudaStream_t stream{nullptr};
  std::vector<float> output_float;
};
#else
struct ArmorCore::TensorRtState
{
  struct Result
  {
    const float * data{nullptr};
    int rows{0};
    int cols{0};
    float scale{1.0F};
    float pad_x{0.0F};
    float pad_y{0.0F};
    double preprocess_ms{0.0};
    double inference_ms{0.0};
  };
  TensorRtState(const std::string &, int, int) {}
};
#endif

ArmorCore::ArmorCore(const Params & params) : params_(params)
{
  if (params_.model_path.empty()) {
    throw std::runtime_error("ArmorCore: model_path is empty");
  }

  if (params_.prefer_tensorrt && !params_.tensorrt_engine_path.empty()) {
#if defined(ARMOR_DETECTOR_HAS_TENSORRT)
    try {
      tensorrt_ = std::make_unique<TensorRtState>(
        params_.tensorrt_engine_path, params_.source_width, params_.source_height);
    } catch (const std::exception & e) {
      backend_fallback_reason_ = std::string("TensorRT: ") + e.what();
    }
#else
    backend_fallback_reason_ = "TensorRT support was not compiled in";
#endif
  }

  if (!tensorrt_ && params_.prefer_openvino_gpu && !params_.fast_model_path.empty()) {
#if defined(ARMOR_DETECTOR_HAS_OPENVINO)
    try {
      openvino_ = std::make_unique<OpenVinoState>(
        params_.fast_model_path, params_.source_width, params_.source_height);
    } catch (const std::exception & e) {
      backend_fallback_reason_ = e.what();
    }
#else
    backend_fallback_reason_ = "OpenVINO support was not compiled in";
#endif
  }

  if (!tensorrt_ && !openvino_) {
    ort_ = std::make_unique<OrtState>(params_.model_path);
  }
}

ArmorCore::~ArmorCore() = default;

bool ArmorCore::openvinoActive() const
{
  return static_cast<bool>(openvino_);
}

bool ArmorCore::tensorrtActive() const
{
  return static_cast<bool>(tensorrt_);
}

std::string ArmorCore::backendName() const
{
  if (tensorrtActive()) return "TensorRT FP16";
  return openvinoActive() ? "OpenVINO GPU 640x480" : "ONNX Runtime CPU";
}

std::string ArmorCore::backendFallbackReason() const
{
  return backend_fallback_reason_;
}

std::vector<Detection> ArmorCore::detect(const cv::Mat & bgr)
{
  if (bgr.empty()) return {};

#if defined(ARMOR_DETECTOR_HAS_TENSORRT)
  if (tensorrt_) {
    try {
      const auto result = tensorrt_->infer(bgr);
      const auto postprocess_start = std::chrono::steady_clock::now();
      auto detections = decode_detections(
        result.data, result.rows, result.cols, result.scale,
        result.pad_x, result.pad_y, bgr, params_);
      const auto postprocess_end = std::chrono::steady_clock::now();
      last_timing_.preprocess_ms = result.preprocess_ms;
      last_timing_.inference_ms = result.inference_ms;
      last_timing_.postprocess_ms =
        std::chrono::duration<double, std::milli>(
          postprocess_end - postprocess_start).count();
      return detections;
    } catch (const std::exception & e) {
      backend_fallback_reason_ =
        std::string("TensorRT inference failed: ") + e.what();
      tensorrt_.reset();
    }
  }
#endif

#if defined(ARMOR_DETECTOR_HAS_OPENVINO)
  if (openvino_) {
    if (bgr.cols != params_.source_width || bgr.rows != params_.source_height) {
      backend_fallback_reason_ =
        "OpenVINO input size changed from " + std::to_string(params_.source_width) + "x" +
        std::to_string(params_.source_height) + " to " + std::to_string(bgr.cols) + "x" +
        std::to_string(bgr.rows) + "; using ONNX Runtime CPU";
      openvino_.reset();
    } else {
      try {
        cv::Mat contiguous;
        const cv::Mat * input = &bgr;
        if (!bgr.isContinuous()) {
          contiguous = bgr.clone();
          input = &contiguous;
        }

        ov::Tensor input_tensor(
          ov::element::u8, openvino_->input_shape,
          const_cast<unsigned char *>(input->data));
        openvino_->request.set_input_tensor(input_tensor);
        openvino_->request.infer();
        const auto output = openvino_->request.get_output_tensor();
        const auto output_shape = output.get_shape();
        if (output_shape.size() != 3 || output.get_element_type() != ov::element::f32) {
          throw std::runtime_error("unexpected OpenVINO output tensor");
        }
        return decode_detections(
          output.data<float>(), static_cast<int>(output_shape[1]),
          static_cast<int>(output_shape[2]), openvino_->scale_x, 0.0F, 0.0F, bgr,
          params_);
      } catch (const std::exception & e) {
        backend_fallback_reason_ =
          std::string("OpenVINO inference failed: ") + e.what();
        openvino_.reset();
      }
    }
  }
#endif

  if (!ort_) {
    ort_ = std::make_unique<OrtState>(params_.model_path);
  }

  const int S = params_.input_size;

  // ---- letterbox 到 S x S ----
  float r = std::min(S / (float)bgr.cols, S / (float)bgr.rows);
  int nw = (int)(bgr.cols * r), nh = (int)(bgr.rows * r);

  cv::Mat canvas(S, S, CV_8UC3, cv::Scalar(114, 114, 114));
  cv::Mat resized;
  cv::resize(bgr, resized, cv::Size(nw, nh));
  resized.copyTo(canvas(cv::Rect((S - nw) / 2, (S - nh) / 2, nw, nh)));

  // ---- 推理：BGR -> RGB + /255（swapRB = true）----
  cv::Mat blob = cv::dnn::blobFromImage(
    canvas, 1.0 / 255.0, cv::Size(S, S), cv::Scalar(), true, false, CV_32F);
  std::vector<Ort::Float16_t> input_data(
    static_cast<std::size_t>(blob.total()));
  const float * blob_data = blob.ptr<float>();
  for (std::size_t i = 0; i < input_data.size(); ++i) {
    input_data[i] = Ort::Float16_t(blob_data[i]);
  }

  const std::array<int64_t, 4> input_shape{1, 3, S, S};
  auto input_tensor = Ort::Value::CreateTensor<Ort::Float16_t>(
    ort_->memory_info, input_data.data(), input_data.size(),
    input_shape.data(), input_shape.size());
  const char * input_names[] = {ort_->input_name.c_str()};
  const char * output_names[] = {ort_->output_name.c_str()};
  auto outputs = ort_->session->Run(
    Ort::RunOptions{nullptr}, input_names, &input_tensor, 1, output_names, 1);
  if (outputs.empty()) return {};

  const auto output_info = outputs[0].GetTensorTypeAndShapeInfo();
  const auto output_shape = output_info.GetShape();
  if (output_shape.size() != 3) return {};
  const int N = static_cast<int>(output_shape[1]);
  const int C = static_cast<int>(output_shape[2]);
  if (C != 22) return {};
  const float * output_data = outputs[0].GetTensorData<float>();

  const float padX = (S - nw) / 2.0f, padY = (S - nh) / 2.0f;
  return decode_detections(output_data, N, C, r, padX, padY, bgr, params_);
}

void ArmorCore::draw(cv::Mat & img, const std::vector<Detection> & dets)
{
  for (const auto & d : dets) {
    cv::Scalar c = (d.color == 1)   ? cv::Scalar(0, 0, 255)     // 红方
                   : (d.color == 0) ? cv::Scalar(255, 0, 0)     // 蓝方
                                    : cv::Scalar(0, 255, 0);    // 其他
    std::vector<cv::Point> poly(d.pts.begin(), d.pts.end());
    cv::polylines(img, poly, true, c, 2);
    cv::putText(
      img, std::to_string(d.number), cv::Point((int)d.pts[0].x, (int)d.pts[0].y - 6),
      cv::FONT_HERSHEY_SIMPLEX, 0.6, c, 2);
  }
}

}  // namespace armor_detector
