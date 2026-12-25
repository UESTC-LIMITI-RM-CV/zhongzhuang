// 单个目标的 11 维状态估计（移植自 sp_vision_25 的 Target，去掉了 ROS 依赖）
//
// 状态 x = [xc, vx, yc, vy, zc, vz, yaw, v_yaw, r, l, h]
//   r : 第一圈装甲板半径
//   l : 第二圈半径 - 第一圈半径  (r2 - r1)
//   h : 第二圈高度 - 第一圈高度  (z2 - z1)
//
// 比 rm_vision 的 9 维模型多 l、h：4 板机器人上下两排半径/高度不同，
// 原来用一个 dz 常数，换板时会跳；这里 l、h 是持续估计的状态。
//
// 测量 z = [yaw, pitch, distance, armor_angle]（极坐标）
// PnP 的深度误差最大，用 xyz 会同时污染 x/y，用 ypda 则只落在 distance 一维。
//
// 2026 改动（参考 shtech_auto_aim）：
//   1. 量测噪声改成「极坐标物理模型」：切向 = dist*方位角σ、垂直 = dist*俯仰角σ、
//      径向 = dist*测距相对误差。它随距离自适应，比原来的经验常数更容易调。
//   2. 支持迭代 EKF（IEKF）：近距离/大角度时线性化误差小很多。
//   3. 支持从「装甲板模型」状态重新初始化（双模型切换用），并把速度一起灌进来，
//      避免出现参考工程里「切回整车模型时速度恒为 0」的问题。

#ifndef ARMOR_TRACKER__TARGET_HPP_
#define ARMOR_TRACKER__TARGET_HPP_

#include <Eigen/Dense>

#include <string>
#include <vector>

#include "armor_tracker/extended_kalman_filter.hpp"
#include "armor_tracker/tracker_types.hpp"

namespace rm_auto_aim
{

class Target
{
public:
  Target() = default;

  Target(
    const ArmorData & armor, int armor_num, double radius, const Eigen::VectorXd & p0_diag,
    const TrackerConfig & config);

  void predict(double dt);
  void update(const ArmorData & armor);

  // 用「装甲板模型」的状态重建整车 EKF（低速 -> 转起来时切换用）
  void resetFromArmorModel(
    const Eigen::Vector3d & armor_position, const Eigen::Vector3d & armor_velocity,
    double armor_yaw, double yaw_rate);

  const Eigen::VectorXd & x() const { return ekf_.x; }
  const ExtendedKalmanFilter & ekf() const { return ekf_; }
  // 供上层做限幅（速度、半径）时直接改状态
  ExtendedKalmanFilter & ekfMutable() { return ekf_; }
  int armorNum() const { return armor_num_; }
  const TrackerConfig & config() const { return config_; }

  // 由当前状态推出全部 armor_num 块板的 [x, y, z, yaw]
  std::vector<Eigen::Vector4d> armorXyzaList() const;

  // 由当前状态推出第 id 块板的世界坐标
  Eigen::Vector3d armorXyz(int id) const { return hArmorXyz(ekf_.x, id); }

  bool diverged() const;
  bool convergened();

  bool jumped = false;
  int last_id = 0;

  std::string number;
  std::string type;

private:
  int armor_num_ = 4;
  int update_count_ = 0;
  bool is_converged_ = false;

  TrackerConfig config_{};
  Eigen::VectorXd p0_diag_;
  ExtendedKalmanFilter ekf_;

  void updateYpda(const ArmorData & armor, int id);
  Eigen::Matrix4d measurementNoise(const ArmorData & armor) const;
  Eigen::Vector3d hArmorXyz(const Eigen::VectorXd & x, int id) const;
  Eigen::MatrixXd hJacobian(const Eigen::VectorXd & x, int id) const;
};

}  // namespace rm_auto_aim

#endif  // ARMOR_TRACKER__TARGET_HPP_
