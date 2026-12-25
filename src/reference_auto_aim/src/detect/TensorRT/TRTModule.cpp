#include "TRTModule.hpp"

#include <opencv2/dnn.hpp>

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <filesystem>
#include <fstream>
#include <stdexcept>
#include <vector>

namespace
{
constexpr float kConfidenceThreshold = 0.65F;
constexpr float kLogitThreshold = 0.619F;
constexpr float kNmsThreshold = 0.45F;
constexpr int kOutputStride = 22;

void check_cuda(cudaError_t result, const char * operation)
{
  if (result != cudaSuccess) {
    throw std::runtime_error(
      std::string(operation) + " failed: " + cudaGetErrorString(result));
  }
}

std::size_t tensor_elements(const nvinfer1::Dims & dimensions)
{
  std::size_t elements = 1;
  for (int i = 0; i < dimensions.nbDims; ++i) {
    if (dimensions.d[i] <= 0) {
      throw std::runtime_error("TensorRT engine contains a dynamic tensor shape");
    }
    elements *= static_cast<std::size_t>(dimensions.d[i]);
  }
  return elements;
}

float sigmoid(float value)
{
  return 1.0F / (1.0F + std::exp(-value));
}

std::vector<char> read_file(const std::string & path)
{
  std::ifstream stream(path, std::ios::binary | std::ios::ate);
  if (!stream) {
    throw std::runtime_error("cannot open TensorRT engine: " + path);
  }
  const auto size = stream.tellg();
  if (size <= 0) {
    throw std::runtime_error("TensorRT engine is empty: " + path);
  }
  std::vector<char> data(static_cast<std::size_t>(size));
  stream.seekg(0, std::ios::beg);
  if (!stream.read(data.data(), size)) {
    throw std::runtime_error("cannot read TensorRT engine: " + path);
  }
  return data;
}
}  // namespace

TRTModule::TRTModule(const std::string & engine_file)
: input_name_("images_fp32"), output_name_("output")
{
  if (std::filesystem::path(engine_file).extension() != ".engine") {
    throw std::runtime_error(
      "TensorRT backend requires a prebuilt .engine file, got: " + engine_file);
  }

  const auto data = read_file(engine_file);
  Logger logger;
  runtime_ = nvinfer1::createInferRuntime(logger);
  if (!runtime_) {
    throw std::runtime_error("cannot create TensorRT runtime");
  }
  engine_ = runtime_->deserializeCudaEngine(data.data(), data.size());
  if (!engine_) {
    throw std::runtime_error("cannot deserialize TensorRT engine: " + engine_file);
  }
  context_ = engine_->createExecutionContext();
  if (!context_) {
    throw std::runtime_error("cannot create TensorRT execution context");
  }

  bool found_input = false;
  bool found_output = false;
  for (int index = 0; index < engine_->getNbIOTensors(); ++index) {
    const std::string name = engine_->getIOTensorName(index);
    found_input = found_input || name == input_name_;
    found_output = found_output || name == output_name_;
  }
  if (!found_input || !found_output) {
    throw std::runtime_error("TensorRT engine lacks images_fp32/output tensors");
  }
  if (engine_->getTensorDataType(input_name_.c_str()) !=
    nvinfer1::DataType::kFLOAT ||
    engine_->getTensorDataType(output_name_.c_str()) !=
    nvinfer1::DataType::kFLOAT)
  {
    throw std::runtime_error("TensorRT input and output must be float32 tensors");
  }

  input_elements_ = tensor_elements(engine_->getTensorShape(input_name_.c_str()));
  output_elements_ = tensor_elements(engine_->getTensorShape(output_name_.c_str()));
  if (input_elements_ != static_cast<std::size_t>(3 * 512 * 640)) {
    throw std::runtime_error("TensorRT input is not 1x3x512x640");
  }
  if (output_elements_ % kOutputStride != 0) {
    throw std::runtime_error("TensorRT output does not match the 22-value detector format");
  }

  check_cuda(cudaMalloc(&input_device_, input_elements_ * sizeof(float)), "cudaMalloc(input)");
  check_cuda(cudaMalloc(&output_device_, output_elements_ * sizeof(float)), "cudaMalloc(output)");
  check_cuda(cudaStreamCreate(&stream_), "cudaStreamCreate");
  output_host_ = new float[output_elements_];

  if (!context_->setTensorAddress(input_name_.c_str(), input_device_) ||
    !context_->setTensorAddress(output_name_.c_str(), output_device_))
  {
    throw std::runtime_error("cannot bind TensorRT tensor addresses");
  }

  LOGM_S(
    "[TensorRT] loaded %s: input %zu, output %d x %d, FP16 Orin engine",
    engine_file.c_str(), input_elements_,
    static_cast<int>(output_elements_ / kOutputStride), kOutputStride);
}

TRTModule::~TRTModule()
{
  delete[] output_host_;
  if (stream_) {
    cudaStreamDestroy(stream_);
  }
  if (input_device_) {
    cudaFree(input_device_);
  }
  if (output_device_) {
    cudaFree(output_device_);
  }
  delete context_;
  delete engine_;
  delete runtime_;
}

void TRTModule::operator()(const cv::Mat & src, std::vector<bbox_t> & det)
{
  det.clear();
  if (src.cols != 640 || src.rows != 512) {
    throw std::runtime_error("TensorRT input image is not 640x512");
  }

  cv::Mat blob;
  cv::dnn::blobFromImage(
    src, blob, 1.0 / 255.0, cv::Size(), cv::Scalar(0, 0, 0), false, false);
  if (!blob.isContinuous()) {
    blob = blob.clone();
  }
  if (blob.total() != input_elements_) {
    throw std::runtime_error("TensorRT input blob size mismatch");
  }

  check_cuda(
    cudaMemcpyAsync(
      input_device_, blob.data, input_elements_ * sizeof(float),
      cudaMemcpyHostToDevice, stream_),
    "cudaMemcpyAsync(input)");
  if (!context_->enqueueV3(stream_)) {
    throw std::runtime_error("TensorRT enqueueV3 failed");
  }
  check_cuda(
    cudaMemcpyAsync(
      output_host_, output_device_, output_elements_ * sizeof(float),
      cudaMemcpyDeviceToHost, stream_),
    "cudaMemcpyAsync(output)");
  check_cuda(cudaStreamSynchronize(stream_), "cudaStreamSynchronize");

  const int anchor_count = static_cast<int>(output_elements_ / kOutputStride);
  std::vector<bbox_t> candidates;
  std::vector<cv::Rect> boxes_nms;
  std::vector<float> scores_nms;
  candidates.reserve(128);
  boxes_nms.reserve(128);
  scores_nms.reserve(128);

  // Must remain byte-for-byte equivalent to ONNX::operator(): same sigmoid
  // threshold, color/class mapping and OpenCV NMS.
  for (int i = 0; i < anchor_count; ++i) {
    const float * row = output_host_ + i * kOutputStride;
    if (row[8] < kLogitThreshold) {
      continue;
    }

    const float confidence = sigmoid(row[8]);
    int color_id = 0;
    float maximum_color = row[9];
    for (int color = 1; color < 4; ++color) {
      if (row[9 + color] > maximum_color) {
        maximum_color = row[9 + color];
        color_id = color;
      }
    }
    if (color_id == 2 || color_id == 3) {
      continue;
    }

    int class_id = 0;
    float maximum_class = row[13];
    for (int category = 1; category < 9; ++category) {
      if (row[13 + category] > maximum_class) {
        maximum_class = row[13 + category];
        class_id = category;
      }
    }
    if (class_id == 7 || class_id == 8) {
      class_id = 9;
    } else if (class_id == 0) {
      class_id = 7;
    } else if (class_id == 6) {
      class_id = 8;
    }

    color_id = color_id == 0 ? 1 : (color_id == 1 ? 0 : color_id);

    bbox_t box{};
    box.confidence = confidence;
    box.color_id = color_id;
    box.tag_id = class_id;
    box.source = DetectionSource::NEURAL_NETWORK;

    float x_min = 1.0e5F;
    float y_min = 1.0e5F;
    float x_max = -1.0e5F;
    float y_max = -1.0e5F;
    for (int corner = 0; corner < 4; ++corner) {
      const float x = row[2 * corner];
      const float y = row[2 * corner + 1];
      box.pts[corner] = cv::Point2f(x, y);
      x_min = std::min(x_min, x);
      x_max = std::max(x_max, x);
      y_min = std::min(y_min, y);
      y_max = std::max(y_max, y);
    }

    candidates.push_back(box);
    const float width = x_max - x_min;
    const float height = y_max - y_min;
    boxes_nms.emplace_back(
      cvRound(x_min - 0.1F * width),
      cvRound(y_min - 0.1F * height),
      cvRound(width * 1.2F),
      cvRound(height * 1.2F));
    scores_nms.push_back(confidence);
  }

  std::vector<int> indices;
  cv::dnn::NMSBoxes(
    boxes_nms, scores_nms, kConfidenceThreshold, kNmsThreshold, indices);
  det.reserve(indices.size());
  for (const int index : indices) {
    det.push_back(candidates[static_cast<std::size_t>(index)]);
  }
  std::sort(det.begin(), det.end(), std::greater<bbox_t>());
}
