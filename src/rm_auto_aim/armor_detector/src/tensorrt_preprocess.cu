#include "armor_detector/tensorrt_preprocess.hpp"

#include <cuda_runtime.h>

namespace armor_detector
{
namespace
{

__device__ __forceinline__ float sampleBgr(
  const unsigned char * source, int source_width, int x, int y, int channel)
{
  return static_cast<float>(source[(y * source_width + x) * 3 + channel]) / 255.0F;
}

__global__ void bgrToRgbHalfNchwKernel(
  const unsigned char * source,
  int source_width,
  int source_height,
  __half * destination,
  int destination_size,
  float scale,
  int pad_x,
  int pad_y)
{
  const int index = blockIdx.x * blockDim.x + threadIdx.x;
  const int pixels = destination_size * destination_size;
  if (index >= pixels) return;

  const int x = index % destination_size;
  const int y = index / destination_size;
  const int resized_width =
    static_cast<int>(static_cast<float>(source_width) * scale);
  const int resized_height =
    static_cast<int>(static_cast<float>(source_height) * scale);

  float red = 114.0F / 255.0F;
  float green = red;
  float blue = red;
  if (
    x >= pad_x && x < pad_x + resized_width &&
    y >= pad_y && y < pad_y + resized_height)
  {
    const float source_x =
      (static_cast<float>(x - pad_x) + 0.5F) / scale - 0.5F;
    const float source_y =
      (static_cast<float>(y - pad_y) + 0.5F) / scale - 0.5F;
    const int x0 = max(0, min(source_width - 1, static_cast<int>(floorf(source_x))));
    const int y0 = max(0, min(source_height - 1, static_cast<int>(floorf(source_y))));
    const int x1 = min(source_width - 1, x0 + 1);
    const int y1 = min(source_height - 1, y0 + 1);
    const float wx = fmaxf(0.0F, fminf(1.0F, source_x - floorf(source_x)));
    const float wy = fmaxf(0.0F, fminf(1.0F, source_y - floorf(source_y)));

    const float top_blue =
      sampleBgr(source, source_width, x0, y0, 0) * (1.0F - wx) +
      sampleBgr(source, source_width, x1, y0, 0) * wx;
    const float top_green =
      sampleBgr(source, source_width, x0, y0, 1) * (1.0F - wx) +
      sampleBgr(source, source_width, x1, y0, 1) * wx;
    const float top_red =
      sampleBgr(source, source_width, x0, y0, 2) * (1.0F - wx) +
      sampleBgr(source, source_width, x1, y0, 2) * wx;
    const float bottom_blue =
      sampleBgr(source, source_width, x0, y1, 0) * (1.0F - wx) +
      sampleBgr(source, source_width, x1, y1, 0) * wx;
    const float bottom_green =
      sampleBgr(source, source_width, x0, y1, 1) * (1.0F - wx) +
      sampleBgr(source, source_width, x1, y1, 1) * wx;
    const float bottom_red =
      sampleBgr(source, source_width, x0, y1, 2) * (1.0F - wx) +
      sampleBgr(source, source_width, x1, y1, 2) * wx;
    blue = top_blue * (1.0F - wy) + bottom_blue * wy;
    green = top_green * (1.0F - wy) + bottom_green * wy;
    red = top_red * (1.0F - wy) + bottom_red * wy;
  }

  destination[index] = __float2half_rn(red);
  destination[pixels + index] = __float2half_rn(green);
  destination[2 * pixels + index] = __float2half_rn(blue);
}

}  // namespace

void launchBgrToRgbHalfNchw(
  const unsigned char * source,
  int source_width,
  int source_height,
  __half * destination,
  int destination_size,
  float scale,
  int pad_x,
  int pad_y,
  cudaStream_t stream)
{
  const int pixels = destination_size * destination_size;
  constexpr int threads = 256;
  const int blocks = (pixels + threads - 1) / threads;
  bgrToRgbHalfNchwKernel<<<blocks, threads, 0, stream>>>(
    source, source_width, source_height, destination, destination_size,
    scale, pad_x, pad_y);
}

}  // namespace armor_detector
