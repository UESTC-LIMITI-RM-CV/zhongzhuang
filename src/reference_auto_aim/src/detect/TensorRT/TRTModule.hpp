#ifndef REFERENCE_TRT_MODULE_HPP
#define REFERENCE_TRT_MODULE_HPP

#include "../backend.hpp"

#include <NvInfer.h>
#include <cuda_runtime_api.h>

#include <cstddef>
#include <string>

class Logger final : public nvinfer1::ILogger
{
public:
  void log(Severity severity, const char * message) noexcept override
  {
    if (severity == Severity::kINTERNAL_ERROR || severity == Severity::kERROR) {
      LOGE_S("[TensorRT] %s", message);
    } else if (severity == Severity::kWARNING) {
      LOGW_S("[TensorRT] %s", message);
    }
  }
};

class TRTModule final : public BackEnd
{
public:
  explicit TRTModule(const std::string & engine_file);
  ~TRTModule() override;

  TRTModule(const TRTModule &) = delete;
  TRTModule & operator=(const TRTModule &) = delete;

  void operator()(const cv::Mat & src, std::vector<bbox_t> & det) override;

private:
  nvinfer1::IRuntime * runtime_{nullptr};
  nvinfer1::ICudaEngine * engine_{nullptr};
  nvinfer1::IExecutionContext * context_{nullptr};
  cudaStream_t stream_{nullptr};
  void * input_device_{nullptr};
  void * output_device_{nullptr};
  float * output_host_{nullptr};
  std::size_t input_elements_{0};
  std::size_t output_elements_{0};
  std::string input_name_;
  std::string output_name_;
};

#endif
