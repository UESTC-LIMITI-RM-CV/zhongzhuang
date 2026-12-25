// 低速「装甲板模型」滤波器（参考 shtech_auto_aim 的 armor model 思路重写）
//
// 背景：
//   现有的 11 维整车 EKF 把「车心 + 旋转半径 + 板号」放在同一个滤波器里估计。
//   目标只是平移、不旋转时，半径 r / 第二圈半径差 l / 高度差 h / 板号都无法被
//   观测充分约束，会来回漂移；一旦匹配到的板号在 0/1/2/3 之间翻转，观测到的
//   装甲板 z 就会跳 h，直接表现为瞄准 Pitch 十几度到几十度的乱跳。
//
// 这个滤波器只跟踪「当前匹配到的那一块装甲板」：
//   x, y, z, yaw 各一个独立的 [位置, 速度] 卡尔曼滤波器（匀速模型）。
//   观测什么就跟什么，没有半径/板号耦合，因此低速平移目标下非常稳。
//
// 转速上来（目标开始绕中心转）之后，整车 EKF 才是有意义的模型，由 Tracker
// 里的双模型滞回切换负责切换。
//
// 换板检测：
//   目标绕自身转 90° 后，同一台车的另一块板会进入视野，此时新观测位置与预测
//   位置相差一个板间距（约 0.3~0.4 m）。用「一步预测残差」而不是「与上一帧
//   观测的差」判断，可以避免把目标真实高速平移误判成换板。

#ifndef ARMOR_TRACKER__ARMOR_MODEL_HPP_
#define ARMOR_TRACKER__ARMOR_MODEL_HPP_

#include <Eigen/Dense>

#include <algorithm>
#include <cmath>

#include "armor_tracker/math_tools.hpp"
#include "armor_tracker/tracker_types.hpp"

namespace rm_auto_aim
{

// 一维「位置-速度」卡尔曼滤波器。
// 状态 x = [p, v]，匀速模型，过程噪声用连续白噪声加速度离散化。
class CvKalman1D
{
public:
  void init(double position, double velocity, double position_var)
  {
    x_ << position, velocity;
    P_.setZero();
    P_(0, 0) = std::max(position_var, 1e-9);
    // 速度初始不确定度 (0.5 m/s)^2：速度从 0 慢慢收敛，
    // 不要给太大，否则单帧观测噪声会被放大成很大的速度估计。
    P_(1, 1) = 0.25;
    initialized_ = true;
  }

  void predict(double dt, double q)
  {
    if (!initialized_) {
      return;
    }

    const double dt2 = dt * dt;
    Eigen::Matrix2d F;
    F << 1.0, dt,
      0.0, 1.0;

    Eigen::Matrix2d Q;
    Q << dt2 * dt2 * 0.25 * q, dt2 * dt * 0.5 * q,
      dt2 * dt * 0.5 * q, dt2 * q;

    x_ = F * x_;
    P_ = F * P_ * F.transpose() + Q;
  }

  // 直角坐标量测：z = 位置
  void correct(double z, double r)
  {
    applyCorrection(z - x_(0, 0), r);
  }

  // 角度量测：残差先折到 (-pi, pi]，否则过 ±pi 会跳变
  void correctAngle(double z, double r)
  {
    applyCorrection(limitRad(z - x_(0, 0)), r);
    if (initialized_) {
      x_(0, 0) = limitRad(x_(0, 0));
    }
  }

  void clampVelocity(double max_abs_speed)
  {
    if (!initialized_) {
      return;
    }
    x_(1, 0) = std::max(-max_abs_speed, std::min(max_abs_speed, x_(1, 0)));
  }

  double position() const { return x_(0, 0); }
  double velocity() const { return x_(1, 0); }
  bool initialized() const { return initialized_; }

private:
  void applyCorrection(double innovation, double r)
  {
    if (!initialized_) {
      return;
    }

    const double s = P_(0, 0) + std::max(r, 1e-9);
    if (!(s > 1e-12)) {
      return;
    }

    const Eigen::Vector2d k = P_.col(0) / s;
    x_ += k * innovation;

    Eigen::Matrix<double, 1, 2> h;
    h << 1.0, 0.0;
    P_ = (Eigen::Matrix2d::Identity() - k * h) * P_;
    // 对称化，防止长期数值漂移（先落到临时变量，避免 Eigen 自赋值别名问题）
    const Eigen::Matrix2d symmetric = 0.5 * (P_ + P_.transpose());
    P_ = symmetric;
  }

  bool initialized_{false};
  Eigen::Matrix<double, 2, 1> x_ = Eigen::Matrix<double, 2, 1>::Zero();
  Eigen::Matrix<double, 2, 2> P_ = Eigen::Matrix<double, 2, 2>::Identity();
};

// 单块装甲板的运动模型：4 个独立的 CV 滤波器。
class ArmorModel
{
public:
  // 参数全部来自 TrackerConfig，构造后由 Tracker 注入。
  void configure(
    double q_position, double q_yaw, double r_position, double r_yaw,
    double jump_threshold, double jump_yaw_threshold,
    double max_linear_speed, double max_yaw_speed)
  {
    q_position_ = q_position;
    q_yaw_ = q_yaw;
    r_position_ = r_position;
    r_yaw_ = r_yaw;
    jump_threshold_ = jump_threshold;
    jump_yaw_threshold_ = jump_yaw_threshold;
    max_linear_speed_ = max_linear_speed;
    max_yaw_speed_ = max_yaw_speed;
  }

  // 用一块观测初始化（跟踪器重新建立目标时调用）
  void reset(const ArmorData & armor)
  {
    kx_.init(armor.xyz.x(), 0.0, r_position_);
    ky_.init(armor.xyz.y(), 0.0, r_position_);
    kz_.init(armor.xyz.z(), 0.0, r_position_);
    kyaw_.init(limitRad(armor.yaw), 0.0, r_yaw_);
    initialized_ = true;
  }

  // 直接从整车模型的状态初始化（整车模型切回装甲板模型时调用，保证连续）
  void resetState(
    const Eigen::Vector3d & position, const Eigen::Vector3d & velocity, double yaw, double yaw_rate)
  {
    kx_.init(position.x(), velocity.x(), r_position_);
    ky_.init(position.y(), velocity.y(), r_position_);
    kz_.init(position.z(), velocity.z(), r_position_);
    kyaw_.init(limitRad(yaw), yaw_rate, r_yaw_);
    initialized_ = true;
  }

  void predict(double dt)
  {
    if (!initialized_) {
      return;
    }
    kx_.predict(dt, q_position_);
    ky_.predict(dt, q_position_);
    kz_.predict(dt, q_position_);
    kyaw_.predict(dt, q_yaw_);
  }

  // 一步预测位置与观测位置差超过门限、并且 yaw 也差了一整块板的角度，
  // 才判为「换板」。加 yaw 条件是因为：纯深度/PnP 误差也会让位置残差变大，
  // 但那种情况 yaw 基本不变，不应该重设滤波器（交给卡尔曼正常吸收）。
  // 必须在 predict() 之后调用，用的是预测位置而不是上一帧观测。
  bool jumpDetected(const ArmorData & armor) const
  {
    if (!initialized_) {
      return false;
    }
    if ((armor.xyz - position()).norm() <= jump_threshold_) {
      return false;
    }
    const double yaw_diff = std::abs(limitRad(armor.yaw - kyaw_.position()));
    return yaw_diff > jump_yaw_threshold_;
  }

  // 返回本帧是否发生换板（换板时内部滤波器会按新板重设）。
  bool update(const ArmorData & armor)
  {
    if (!initialized_) {
      reset(armor);
      return false;
    }

    const bool jumped = jumpDetected(armor);
    if (jumped) {
      // 换成同一台车的另一块板：位置按新观测重设，速度沿用（车整体运动是连续的），
      // yaw 因为是另一块板，速度重设为 0。
      kx_.init(armor.xyz.x(), kx_.velocity(), r_position_);
      ky_.init(armor.xyz.y(), ky_.velocity(), r_position_);
      kz_.init(armor.xyz.z(), kz_.velocity(), r_position_);
      kyaw_.init(limitRad(armor.yaw), 0.0, r_yaw_);
    } else {
      kx_.correct(armor.xyz.x(), r_position_);
      ky_.correct(armor.xyz.y(), r_position_);
      kz_.correct(armor.xyz.z(), r_position_);
      kyaw_.correctAngle(armor.yaw, r_yaw_);
    }

    applyLimits();
    return jumped;
  }

  void applyLimits()
  {
    if (!initialized_) {
      return;
    }
    kx_.clampVelocity(max_linear_speed_);
    ky_.clampVelocity(max_linear_speed_);
    kz_.clampVelocity(max_linear_speed_);
    kyaw_.clampVelocity(max_yaw_speed_);
  }

  bool initialized() const { return initialized_; }
  Eigen::Vector3d position() const { return {kx_.position(), ky_.position(), kz_.position()}; }
  Eigen::Vector3d velocity() const { return {kx_.velocity(), ky_.velocity(), kz_.velocity()}; }
  double yaw() const { return kyaw_.position(); }
  double yawRate() const { return kyaw_.velocity(); }

private:
  double q_position_{5.0};
  double q_yaw_{1.5};
  double r_position_{3e-4};
  double r_yaw_{3e-3};
  double jump_threshold_{0.25};
  double jump_yaw_threshold_{0.6};
  double max_linear_speed_{8.0};
  double max_yaw_speed_{25.0};

  bool initialized_{false};
  CvKalman1D kx_;
  CvKalman1D ky_;
  CvKalman1D kz_;
  CvKalman1D kyaw_;
};

}  // namespace rm_auto_aim

#endif  // ARMOR_TRACKER__ARMOR_MODEL_HPP_
