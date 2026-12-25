// 从参考工程 shtech_auto_aim 的 mathutils/math_tools.hpp 移植（逐字保留计算部分）。
// 改动只有：去掉 OpenCV 相关函数（points_center / get_ROI / get_bbox_size，
// Tracker 用不到），把 CV_PI 换成 M_PI。
#ifndef SHTECH_CORE_MATH_TOOLS_HPP_
#define SHTECH_CORE_MATH_TOOLS_HPP_

#include <Eigen/Dense>

#include <cmath>

namespace mathutils
{

using Pos3D = Eigen::Vector3d;

// 重力加速度（参考工程取值）
constexpr double g = 9.7946;

static inline double distance_2D(const Pos3D & m_pw)
{
  return std::sqrt(m_pw(0, 0) * m_pw(0, 0) + m_pw(1, 0) * m_pw(1, 0));
}

static inline double distance_3D(const Pos3D & m_pw)
{
  return std::sqrt(
    m_pw(0, 0) * m_pw(0, 0) + m_pw(1, 0) * m_pw(1, 0) + m_pw(2, 0) * m_pw(2, 0));
}

static inline double pw_to_pitch(const Pos3D & m_pw)
{
  return std::atan2(m_pw(2, 0), distance_2D(m_pw));
}

static inline double pw_to_yaw(const Pos3D & m_pw)
{
  return std::atan2(m_pw(1, 0), m_pw(0, 0));
}

// 弹道飞行时间（参考工程算法，未考虑空气阻力版本 + 可选阻力版本）
static inline double cal_fly_time(
  const Pos3D & pw, double shoot_speed = 23., bool consider_resistence = false)
{
  if (consider_resistence) {
    double theta = -std::atan(pw(1, 0) / pw(2, 0));
    double delta_z;
    double k1 = 0.5 * 1.225 * (2 * 3.14159f * 0.021 * 0.021) / 2 / 0.041;
    for (int i = 0; i < 100; i++) {
      double t = (std::pow(2.718281828, k1 * distance_2D(pw)) - 1) /
        (k1 * shoot_speed * std::cos(theta));
      delta_z = pw(2, 0) - shoot_speed * std::sin(theta) * t / std::cos(theta) +
        4.9 * t * t / std::cos(theta) / std::cos(theta);
      if (std::fabs(delta_z) < 0.000001) {
        break;
      }
      theta -= delta_z / (
        -(shoot_speed * t) / std::pow(std::cos(theta), 2) +
        9.8 * t * t / (shoot_speed * shoot_speed) * std::sin(theta) /
        std::pow(std::cos(theta), 3));
    }
    return std::abs(distance_2D(pw) / (shoot_speed * std::cos(theta)));
  }

  const double d = distance_2D(pw);   // 水平距离
  const double h = -pw(2, 0);         // 高度差

  // 目标几乎在正上方/脚下时 a->0，会除零；直接返回 0 表示"无需提前量"
  if (d < 1e-6) {
    return 0.0;
  }

  const double a = g * d * d / (2 * shoot_speed * shoot_speed);
  const double b = -d;
  const double c = a + h;
  const double delta = b * b - 4 * a * c;

  if (delta < 0) {
    return -1;  // 目标不可达
  }

  const double tan_pitch_1 = (-b + std::sqrt(delta)) / (2 * a);
  const double tan_pitch_2 = (-b - std::sqrt(delta)) / (2 * a);
  const double pitch_1 = std::atan(tan_pitch_1);
  const double pitch_2 = std::atan(tan_pitch_2);

  const double t_1 = d / (shoot_speed * std::cos(pitch_1));
  const double t_2 = d / (shoot_speed * std::cos(pitch_2));

  return (t_1 < t_2) ? t_1 : t_2;
}

static inline Eigen::Vector3d xyz2ypd(const Eigen::Vector3d & xyz)
{
  const double x = xyz[0], y = xyz[1], z = xyz[2];
  const double yaw = std::atan2(y, x);
  const double pitch = std::atan2(z, std::sqrt(x * x + y * y));
  const double distance = std::sqrt(x * x + y * y + z * z);
  return {yaw, pitch, distance};
}

static inline double limit_rad(double angle)
{
  while (angle > M_PI) angle -= 2 * M_PI;
  while (angle <= -M_PI) angle += 2 * M_PI;
  return angle;
}

}  // namespace mathutils

#endif  // SHTECH_CORE_MATH_TOOLS_HPP_
