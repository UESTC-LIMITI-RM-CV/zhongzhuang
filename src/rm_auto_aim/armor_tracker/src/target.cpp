#include "armor_tracker/target.hpp"

#include <algorithm>
#include <cmath>
#include <utility>

#include "armor_tracker/math_tools.hpp"

namespace rm_auto_aim
{

Target::Target(
  const ArmorData & armor, int armor_num, double radius, const Eigen::VectorXd & p0_diag,
  const TrackerConfig & config)
: number(armor.number), type(armor.type), armor_num_(std::max(1, armor_num)),
  config_(config), p0_diag_(p0_diag)
{
  // 装甲板在 中心 + r*(cos yaw, sin yaw) 处，所以中心在板的反方向
  const bool single_armor = armor_num_ == 1;
  const double cx = single_armor ?
    armor.xyz[0] : armor.xyz[0] + radius * std::cos(armor.yaw);
  const double cy = single_armor ?
    armor.xyz[1] : armor.xyz[1] + radius * std::sin(armor.yaw);

  Eigen::VectorXd x0(11);
  x0 << cx, 0.0, cy, 0.0, armor.xyz[2], 0.0, armor.yaw, 0.0, radius, 0.0, 0.0;

  // 角度是连续量，加减后折回 (-pi, pi]，否则过 ±pi 会跳变
  auto x_add = [](const Eigen::VectorXd & a, const Eigen::VectorXd & b) {
    Eigen::VectorXd c = a + b;
    c[6] = limitRad(c[6]);
    return c;
  };
  // 状态差：yaw 分量同样要折回，IEKF 迭代和角度流形都依赖它
  auto x_minus = [](const Eigen::VectorXd & a, const Eigen::VectorXd & b) {
    Eigen::VectorXd c = a - b;
    c[6] = limitRad(c[6]);
    return c;
  };

  ekf_ = ExtendedKalmanFilter(x0, p0_diag.asDiagonal(), x_add, x_minus);
}

void Target::predict(double dt)
{
  Eigen::MatrixXd F = Eigen::MatrixXd::Identity(11, 11);
  F(0, 1) = dt;
  F(2, 3) = dt;
  F(4, 5) = dt;
  F(6, 7) = dt;

  // 过程噪声：前哨站转速慢，用更小的加速度方差
  double v1, v2;
  if (number == "outpost") {
    v1 = 10.0;
    v2 = 0.1;
  } else {
    v1 = 100.0;
    v2 = 64.0;
  }

  const double a = dt * dt * dt * dt / 4.0;
  const double b = dt * dt * dt / 2.0;
  const double c = dt * dt;

  Eigen::MatrixXd Q = Eigen::MatrixXd::Zero(11, 11);
  for (const int i : {0, 2, 4}) {
    Q(i, i) = a * v1;
    Q(i, i + 1) = b * v1;
    Q(i + 1, i) = b * v1;
    Q(i + 1, i + 1) = c * v1;
  }
  Q(6, 6) = a * v2;
  Q(6, 7) = b * v2;
  Q(7, 6) = b * v2;
  Q(7, 7) = c * v2;

  // r / l / h 给一点过程噪声，否则会被"冻死"（rm_vision 老毛病）
  Q(8, 8) = 1e-6;
  Q(9, 9) = 1e-6;
  Q(10, 10) = 1e-6;

  auto f = [&](const Eigen::VectorXd & x) {
    Eigen::VectorXd xp = F * x;
    xp[6] = limitRad(xp[6]);
    return xp;
  };

  // 前哨站转速固定 2.51 rad/s
  if (convergened() && number == "outpost" && std::abs(ekf_.x[7]) > 2.0) {
    ekf_.x[7] = (ekf_.x[7] > 0) ? 2.51 : -2.51;
  }

  ekf_.predict(F, Q, f);
}

void Target::resetFromArmorModel(
  const Eigen::Vector3d & armor_position, const Eigen::Vector3d & armor_velocity,
  double armor_yaw, double yaw_rate)
{
  const double radius = std::max(
    config_.min_radius, std::min(config_.max_radius, config_.init_radius));
  const double yaw = limitRad(armor_yaw);

  Eigen::VectorXd x0(11);
  x0 << armor_position.x() + radius * std::cos(yaw), armor_velocity.x(),
    armor_position.y() + radius * std::sin(yaw), armor_velocity.y(),
    armor_position.z(), armor_velocity.z(),
    yaw, yaw_rate, radius, 0.0, 0.0;

  ekf_.x = x0;
  ekf_.P = p0_diag_.asDiagonal();
  update_count_ = 0;
  is_converged_ = false;
  last_id = 0;
  jumped = false;
}

void Target::update(const ArmorData & armor)
{
  if (!armor.xyz.allFinite() || !std::isfinite(armor.yaw)) {
    return;
  }

  const Eigen::Vector3d armor_ypd = xyz2ypd(armor.xyz);
  const auto xyza_list = armorXyzaList();

  // 候选板按「到本帧观测位置的距离」排序，只对最近的 3 块做角度残差匹配。
  // 原来按「到 odom 原点的距离」排序（4 块板只差 ±r，5 m 处差异只有 ±0.25 m），
  // 近距离或侧向偏移时可能把真正观测到的那块板剪掉，导致 id 选错、h() 角度差
  // 90° 直接把 yaw 拽走。
  std::vector<std::pair<Eigen::Vector4d, int>> candidates;
  candidates.reserve(xyza_list.size());
  for (int i = 0; i < static_cast<int>(xyza_list.size()); ++i) {
    candidates.emplace_back(xyza_list[static_cast<size_t>(i)], i);
  }
  std::sort(candidates.begin(), candidates.end(), [&armor](const auto & a, const auto & b) {
    return (a.first.head(3) - armor.xyz).squaredNorm() <
           (b.first.head(3) - armor.xyz).squaredNorm();
  });

  int id = 0;
  double min_angle_error = 1e10;
  const int n = std::min<int>(3, static_cast<int>(candidates.size()));
  for (int i = 0; i < n; ++i) {
    const Eigen::Vector4d & xyza = candidates[static_cast<size_t>(i)].first;
    const Eigen::Vector3d ypd = xyz2ypd(xyza.head(3));
    // 角度残差匹配：不受距离误差影响
    const double err = std::abs(limitRad(armor.yaw - xyza[3])) +
      std::abs(limitRad(armor_ypd[0] - ypd[0]));
    if (err < min_angle_error) {
      min_angle_error = err;
      id = candidates[static_cast<size_t>(i)].second;
    }
  }

  jumped = (id != last_id);
  last_id = id;
  ++update_count_;

  updateYpda(armor, id);
}

Eigen::Matrix4d Target::measurementNoise(const ArmorData & armor) const
{
  const Eigen::Vector3d & p = armor.xyz;
  const double d_xy = std::hypot(p.x(), p.y());
  const bool physical_ok =
    config_.use_physical_measurement_noise && d_xy > 0.2 && p.allFinite();

  Eigen::Matrix4d R = Eigen::Matrix4d::Zero();

  if (physical_ok) {
    // 极坐标物理模型（参考 shtech_auto_aim）：
    //   切向误差   = 距离 * 方位角标准差
    //   垂直误差   = 距离 * 俯仰角标准差
    //   径向误差   = 距离 * 测距相对误差
    // 先把三个方向的物理误差写进世界系 3x3，再用 ypd 的雅可比转到量测空间，
    // 这样 R 会随距离自动变化，并且保留径向/切向的各向异性。
    const double dist_xy = std::max(d_xy, 0.1);
    const double dist_3d = std::max(p.norm(), 0.1);
    const double deg2rad = M_PI / 180.0;

    const Eigen::Vector2d u_radial(p.x() / dist_xy, p.y() / dist_xy);
    const Eigen::Vector2d u_tangent(-p.y() / dist_xy, p.x() / dist_xy);

    const double sigma_tangent = dist_3d * config_.azimuth_std_deg * deg2rad;
    const double sigma_vertical = dist_3d * config_.elevation_std_deg * deg2rad;
    const double sigma_radial = dist_3d * config_.distance_std_ratio;

    Eigen::Matrix3d R_xyz = Eigen::Matrix3d::Zero();
    R_xyz.topLeftCorner<2, 2>() =
      sigma_radial * sigma_radial * (u_radial * u_radial.transpose()) +
      sigma_tangent * sigma_tangent * (u_tangent * u_tangent.transpose());
    R_xyz(2, 2) = sigma_vertical * sigma_vertical;

    const Eigen::Matrix3d J = xyz2ypdJacobian(p);
    R.topLeftCorner<3, 3>() = J * R_xyz * J.transpose();

    const double sigma_yaw = config_.target_yaw_std_deg * deg2rad;
    R(3, 3) = sigma_yaw * sigma_yaw;

    if (R.allFinite() && R(0, 0) > 0.0 && R(1, 1) > 0.0 && R(2, 2) > 0.0) {
      return R;
    }
    R.setZero();
  }

  // 旧的经验常数：yaw/pitch/distance/armor_yaw 的方差
  const Eigen::Vector3d ypd = xyz2ypd(armor.xyz);
  const double center_yaw = std::atan2(armor.xyz[1], armor.xyz[0]);
  const double delta_angle = limitRad(armor.yaw - center_yaw);

  R(0, 0) = 4e-1;
  R(1, 1) = 4e-1;
  R(2, 2) = std::log(std::abs(delta_angle) + 1.0) + 1.0;
  R(3, 3) = std::log(std::abs(ypd[2]) + 1.0) / 200.0 + 9e-2;
  return R;
}

void Target::updateYpda(const ArmorData & armor, int id)
{
  const Eigen::Matrix4d R = measurementNoise(armor);

  const Eigen::Vector3d ypd = xyz2ypd(armor.xyz);

  auto h = [&](const Eigen::VectorXd & x) -> Eigen::VectorXd {
    const Eigen::Vector3d p = xyz2ypd(hArmorXyz(x, id));
    const double angle = limitRad(x[6] + id * 2.0 * M_PI / armor_num_);
    Eigen::VectorXd z(4);
    z << p[0], p[1], p[2], angle;
    return z;
  };

  auto z_subtract = [](const Eigen::VectorXd & a, const Eigen::VectorXd & b) {
    Eigen::VectorXd c = a - b;
    c[0] = limitRad(c[0]);
    c[1] = limitRad(c[1]);
    c[3] = limitRad(c[3]);
    return c;
  };

  Eigen::VectorXd z(4);
  z << ypd[0], ypd[1], ypd[2], armor.yaw;

  // 迭代 EKF：线性化点从先验出发迭代收敛；iekf_iterations=1 时等价于普通 EKF
  auto h_jacobian = [&](const Eigen::VectorXd & x) -> Eigen::MatrixXd {
    return hJacobian(x, id);
  };
  ekf_.updateIterated(
    z, h_jacobian, R, h, z_subtract, config_.iekf_iterations, config_.iekf_stop_threshold);
}

std::vector<Eigen::Vector4d> Target::armorXyzaList() const
{
  std::vector<Eigen::Vector4d> list;
  list.reserve(static_cast<size_t>(armor_num_));
  for (int i = 0; i < armor_num_; ++i) {
    const double angle = limitRad(ekf_.x[6] + i * 2.0 * M_PI / armor_num_);
    const Eigen::Vector3d xyz = hArmorXyz(ekf_.x, i);
    list.emplace_back(xyz[0], xyz[1], xyz[2], angle);
  }
  return list;
}

Eigen::Vector3d Target::hArmorXyz(const Eigen::VectorXd & x, int id) const
{
  if (armor_num_ == 1) {
    return {x[0], x[2], x[4]};
  }

  const double angle = limitRad(x[6] + id * 2.0 * M_PI / armor_num_);
  // 4 板机器人的 1、3 号板在第二圈（半径 +l、高度 +h）
  const bool use_l_h = (armor_num_ == 4) && (id == 1 || id == 3);

  const double r = use_l_h ? (x[8] + x[9]) : x[8];
  const double ax = x[0] - r * std::cos(angle);
  const double ay = x[2] - r * std::sin(angle);
  const double az = use_l_h ? (x[4] + x[10]) : x[4];
  return {ax, ay, az};
}

Eigen::MatrixXd Target::hJacobian(const Eigen::VectorXd & x, int id) const
{
  if (armor_num_ == 1) {
    Eigen::MatrixXd H_xyza = Eigen::MatrixXd::Zero(4, 11);
    H_xyza(0, 0) = 1.0;
    H_xyza(1, 2) = 1.0;
    H_xyza(2, 4) = 1.0;
    H_xyza(3, 6) = 1.0;

    const Eigen::Matrix3d H_ypd = xyz2ypdJacobian(hArmorXyz(x, id));
    Eigen::MatrixXd H = Eigen::MatrixXd::Zero(4, 11);
    H.block<3, 11>(0, 0) = H_ypd * H_xyza.topRows(3);
    H(3, 6) = 1.0;
    return H;
  }

  const double angle = limitRad(x[6] + id * 2.0 * M_PI / armor_num_);
  const bool use_l_h = (armor_num_ == 4) && (id == 1 || id == 3);

  const double r = use_l_h ? (x[8] + x[9]) : x[8];
  const double dx_da = r * std::sin(angle);
  const double dy_da = -r * std::cos(angle);
  const double dx_dr = -std::cos(angle);
  const double dy_dr = -std::sin(angle);
  const double dx_dl = use_l_h ? -std::cos(angle) : 0.0;
  const double dy_dl = use_l_h ? -std::sin(angle) : 0.0;
  const double dz_dh = use_l_h ? 1.0 : 0.0;

  // 状态顺序: xc vx yc vy zc vz yaw v_yaw r l h
  Eigen::MatrixXd H_xyza = Eigen::MatrixXd::Zero(4, 11);
  H_xyza(0, 0) = 1.0;
  H_xyza(0, 6) = dx_da;
  H_xyza(0, 8) = dx_dr;
  H_xyza(0, 9) = dx_dl;

  H_xyza(1, 2) = 1.0;
  H_xyza(1, 6) = dy_da;
  H_xyza(1, 8) = dy_dr;
  H_xyza(1, 9) = dy_dl;

  H_xyza(2, 4) = 1.0;
  H_xyza(2, 10) = dz_dh;

  H_xyza(3, 6) = 1.0;

  const Eigen::Matrix3d H_ypd = xyz2ypdJacobian(hArmorXyz(x, id));

  Eigen::MatrixXd H = Eigen::MatrixXd::Zero(4, 11);
  H.block<3, 11>(0, 0) = H_ypd * H_xyza.topRows(3);
  H(3, 6) = 1.0;
  return H;
}

bool Target::diverged() const
{
  if (!ekf_.x.allFinite()) {
    return true;
  }
  // 界限必须和 Tracker::applyStateLimits 的钳位范围自洽，否则一个"钳位合法"
  // 的估计（例如 r=0.35、l=0.04 → r2=0.39）会被这里判发散，目标被反复重建。
  const double r = ekf_.x[8];
  const double r2 = ekf_.x[8] + ekf_.x[9];
  const double lo = 0.5 * config_.min_radius;
  const double hi_r = 1.25 * config_.max_radius;
  const double hi_r2 = config_.max_radius + 0.06;
  return !(r > lo && r < hi_r && r2 > lo && r2 < hi_r2);
}

bool Target::convergened()
{
  if (is_converged_) {
    return true;
  }
  const int need = (number == "outpost") ? 10 : 3;
  if (update_count_ > need && !diverged()) {
    is_converged_ = true;
  }
  return is_converged_;
}

}  // namespace rm_auto_aim
