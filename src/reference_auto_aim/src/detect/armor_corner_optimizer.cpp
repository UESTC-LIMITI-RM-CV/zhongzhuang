// The reference project deliberately does not replace this stage.
// This file is the original project's light-bar endpoint refinement, isolated
// behind the reference detector's existing corner-refinement interface.

#include "armor_corner_optimizer.hpp"

#include <chrono>
#include <utility>

namespace detect
{
namespace
{
bool refine_one_bar(
  const cv::Mat & gray,
  const cv::Point2f & top,
  const cv::Point2f & bottom,
  cv::Point2f & out_top,
  cv::Point2f & out_bottom)
{
  out_top = top;
  out_bottom = bottom;

  const cv::Point2f direction = bottom - top;
  const float length = static_cast<float>(cv::norm(direction));
  if (length < 10.0F) {
    return false;
  }

  const cv::Point2f axis = direction / length;
  const cv::Point2f perpendicular(-axis.y, axis.x);
  const cv::Point2f center = (top + bottom) * 0.5F;
  const int half_width = std::max(1, static_cast<int>(length * 0.12F));

  float sum = 0.0F;
  int count = 0;
  for (int t = -static_cast<int>(length * 0.3F);
    t <= static_cast<int>(length * 0.3F); ++t)
  {
    const cv::Point2f point = center + axis * static_cast<float>(t);
    const int x = cvRound(point.x);
    const int y = cvRound(point.y);
    if (x < 0 || y < 0 || x >= gray.cols || y >= gray.rows) {
      continue;
    }
    sum += gray.at<unsigned char>(y, x);
    ++count;
  }
  if (count == 0) {
    return false;
  }
  const float reference = sum / static_cast<float>(count);
  if (reference < 20.0F) {
    return false;
  }

  const auto find_endpoint = [&](int direction_sign, cv::Point2f & output) {
    std::vector<cv::Point2f> candidates;
    const int steps = static_cast<int>(length * 0.35F);
    for (int offset = -half_width; offset <= half_width; ++offset) {
      const cv::Point2f start =
        center + axis * (length * 0.35F * direction_sign) +
        perpendicular * static_cast<float>(offset);
      float best_difference = 0.0F;
      cv::Point2f best(-1.0F, -1.0F);
      for (int step = 0; step < steps; ++step) {
        const cv::Point2f current =
          start + axis * static_cast<float>(step * direction_sign);
        const cv::Point2f previous =
          start + axis * static_cast<float>((step - 1) * direction_sign);
        const int cx = cvRound(current.x);
        const int cy = cvRound(current.y);
        const int px = cvRound(previous.x);
        const int py = cvRound(previous.y);
        if (cx < 0 || cy < 0 || cx >= gray.cols || cy >= gray.rows) {
          break;
        }
        if (px < 0 || py < 0 || px >= gray.cols || py >= gray.rows) {
          continue;
        }
        const float previous_value = gray.at<unsigned char>(py, px);
        const float current_value = gray.at<unsigned char>(cy, cx);
        const float difference = previous_value - current_value;
        if (difference > best_difference && previous_value > reference * 0.5F) {
          best_difference = difference;
          best = previous;
        }
      }
      if (best.x >= 0.0F) {
        candidates.push_back(best);
      }
    }
    if (candidates.empty()) {
      return false;
    }

    cv::Point2f mean(0.0F, 0.0F);
    for (const auto & candidate : candidates) {
      mean += candidate;
    }
    output = mean / static_cast<float>(candidates.size());
    return true;
  };

  const bool top_refined = find_endpoint(-1, out_top);
  const bool bottom_refined = find_endpoint(1, out_bottom);
  return top_refined || bottom_refined;
}
}  // namespace

ArmorCornerOptimizer::ArmorCornerOptimizer(
  const bool,
  const int & binary_threshold,
  const LightParams & light_parameters,
  const YoloModelCharacteristics & model_characteristics)
: binary_thres(binary_threshold),
  light_params(light_parameters),
  yolo_params(model_characteristics)
{
}

std::optional<std::array<cv::Point2f, 4>> ArmorCornerOptimizer::optimizeCorners(
  const cv::Mat & input,
  const cv::Point2f yolo_corners[],
  const bool,
  CornerRefineCallStats * stats)
{
  if (stats) {
    *stats = {};
  }
  if (input.empty() || yolo_corners == nullptr) {
    return std::nullopt;
  }

  const auto started = std::chrono::steady_clock::now();
  cv::Mat gray;
  if (input.channels() == 1) {
    gray = input;
  } else if (input.channels() == 3) {
    cv::cvtColor(input, gray, cv::COLOR_BGR2GRAY);
  } else if (input.channels() == 4) {
    cv::cvtColor(input, gray, cv::COLOR_BGRA2GRAY);
  } else {
    return std::nullopt;
  }

  std::array<cv::Point2f, 4> optimized{};
  std::copy_n(yolo_corners, optimized.size(), optimized.begin());

  // The reference detector orders corners left-top, left-bottom, right-top,
  // right-bottom. Refine the two light bars independently.
  const bool left_ok = refine_one_bar(
    gray, optimized[0], optimized[1], optimized[0], optimized[1]);
  const bool right_ok = refine_one_bar(
    gray, optimized[2], optimized[3], optimized[2], optimized[3]);

  // Keep the original project's 12 px guard. A noisy jump reverts the whole
  // armor instead of combining refined and unrefined endpoints.
  for (size_t i = 0; i < optimized.size(); ++i) {
    if (cv::norm(optimized[i] - yolo_corners[i]) > 12.0F) {
      std::copy_n(yolo_corners, optimized.size(), optimized.begin());
      break;
    }
  }

  // The detector model outputs corners as
  //   [0] left-top, [1] left-bottom, [2] right-top, [3] right-bottom,
  // while CoordTransformer::pnp_get_measurement expects the object model
  // points in the order
  //   [0] left-top, [1] left-bottom, [2] right-bottom, [3] right-top.
  // The reference project's full corner optimizer performs this reordering
  // as part of refinement; this localized refiner copies the detector order
  // verbatim, so without the normalization below corners 2 and 3 are swapped
  // in solvePnP. That corrupts the fitted rotation (and therefore the armor
  // normal / phase used by the tracker) as soon as the plate yaws away from
  // fronto-parallel, which shows up as the predicted point and the estimated
  // vehicle center drifting to one side while the measured point follows the
  // plate.
  auto order_vertical = [](cv::Point2f & a, cv::Point2f & b) {
      if (a.y > b.y) {
        std::swap(a, b);
      }
    };
  order_vertical(optimized[0], optimized[1]);
  order_vertical(optimized[2], optimized[3]);
  if ((optimized[0].x + optimized[1].x) >
      (optimized[2].x + optimized[3].x)) {
    std::swap(optimized[0], optimized[2]);
    std::swap(optimized[1], optimized[3]);
  }
  // [0]=left-top, [1]=left-bottom, [2]=right-top, [3]=right-bottom now.
  std::swap(optimized[2], optimized[3]);
  // [0]=left-top, [1]=left-bottom, [2]=right-bottom, [3]=right-top.

  if (stats) {
    stats->successful_lights = static_cast<int>(left_ok) + static_cast<int>(right_ok);
    stats->candidate_light_bars = stats->successful_lights;
    stats->find_light_ms =
      std::chrono::duration<double, std::milli>(
      std::chrono::steady_clock::now() - started).count();
  }
  return optimized;
}
}  // namespace detect
