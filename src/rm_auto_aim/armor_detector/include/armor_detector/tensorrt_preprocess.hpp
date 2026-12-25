#ifndef ARMOR_DETECTOR__TENSORRT_PREPROCESS_HPP_
#define ARMOR_DETECTOR__TENSORRT_PREPROCESS_HPP_

#include <cuda_fp16.h>
#include <cuda_runtime_api.h>

namespace armor_detector
{

void launchBgrToRgbHalfNchw(
  const unsigned char * source,
  int source_width,
  int source_height,
  __half * destination,
  int destination_size,
  float scale,
  int pad_x,
  int pad_y,
  cudaStream_t stream);

}  // namespace armor_detector

#endif  // ARMOR_DETECTOR__TENSORRT_PREPROCESS_HPP_
