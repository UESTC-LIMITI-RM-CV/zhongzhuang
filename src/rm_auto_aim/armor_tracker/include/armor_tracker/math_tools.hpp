// 数学小工具：角度归一化、xyz <-> yaw/pitch/distance 转换
// 从 sp_vision_25 的 tools/math_tools 里挑出滤波器需要的三个函数。

#ifndef ARMOR_TRACKER__MATH_TOOLS_HPP_
#define ARMOR_TRACKER__MATH_TOOLS_HPP_

#include <Eigen/Dense>

#include <algorithm>
#include <cmath>

namespace rm_auto_aim
{

// 把角度折到 (-pi, pi]
inline double limitRad(double angle)
{
  while (angle > M_PI) angle -= 2.0 * M_PI;
  while (angle <= -M_PI) angle += 2.0 * M_PI;
  return angle;
}

// 直角坐标 -> [yaw, pitch, distance]
// 这是 sp_vision 的测量空间：深度误差只落在 distance 一维，不会污染 yaw/pitch
inline Eigen::Vector3d xyz2ypd(const Eigen::Vector3d & xyz)
{
  const double x = xyz[0], y = xyz[1], z = xyz[2];
  const double d = std::sqrt(x * x + y * y + z * z);
  if (d < 1e-6) return {0.0, 0.0, 0.0};

  const double yaw = std::atan2(y, x);
  const double pitch = std::asin(std::max(-1.0, std::min(1.0, z / d)));
  return {yaw, pitch, d};
}

// d(yaw, pitch, distance) / d(x, y, z)
inline Eigen::Matrix3d xyz2ypdJacobian(const Eigen::Vector3d & xyz)
{
  const double x = xyz[0], y = xyz[1], z = xyz[2];
  const double d2 = x * x + y * y + z * z;
  const double d = std::sqrt(d2);
  Eigen::Matrix3d J = Eigen::Matrix3d::Zero();
  if (d < 1e-6) return J;

  const double rho2 = x * x + y * y;
  // 目标在正上方/正下方时 yaw 不可定义，这里直接返回零雅可比（等于本次不更新），
  // 避免 -y/rho2 变成 inf 把滤波器搞崩。
  if (rho2 < 1e-6) {
    return J;
  }
  const double rho = std::sqrt(rho2);

  J(0, 0) = -y / rho2;
  J(0, 1) = x / rho2;
  J(0, 2) = 0.0;

  J(1, 0) = -x * z / (d2 * rho);
  J(1, 1) = -y * z / (d2 * rho);
  J(1, 2) = rho / d2;

  J(2, 0) = x / d;
  J(2, 1) = y / d;
  J(2, 2) = z / d;

  return J;
}

}  // namespace rm_auto_aim

#endif  // ARMOR_TRACKER__MATH_TOOLS_HPP_
