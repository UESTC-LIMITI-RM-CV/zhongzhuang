// 从参考工程 shtech_auto_aim 的 common/datatype.hpp 中抽出跟踪需要的类型。
// 只删掉与图像/可视化有关的字段（bbox_t 的 4 个角点 pts、source 的显示用途），
// 跟踪算法本身用到的字段和公式完全保留。
#ifndef SHTECH_CORE_CORE_TYPES_HPP_
#define SHTECH_CORE_CORE_TYPES_HPP_

#include <Eigen/Dense>

#include <cstdint>
#include <cmath>
#include <string>

namespace predict
{

enum class TrackingState : uint8_t
{
  IDLE,       // 空闲
  DETECTING,  // 发现目标，尚未稳定
  TRACKING,   // 稳定跟踪
  TEMP_LOST,  // 暂时丢失，保持预测
};

enum class UpdatingModelType : uint8_t
{
  ARMOR_MODEL,    // 低速：只更新装甲板模型（4 个一维 KF）
  VEHICLE_MODEL,  // 高速：只更新整车模型（11 维 IESEKF）
  BOTH,           // 中速过渡：两个都更新
};

enum class DetectionSource : uint8_t
{
  NEURAL_NETWORK = 0,
  TRADITIONAL = 1,
};

class Attitude
{
public:
  Attitude() : Attitude(0.0F, 0.0F, 0.0F) {}

  Attitude(float yaw, float pitch, float roll)
  : yaw_(yaw), pitch_(pitch), roll_(roll)
  {
    const double deg2rad = M_PI / 180.0;
    const Eigen::Matrix3d R_WG =
      (Eigen::AngleAxisd(-yaw * deg2rad, Eigen::Vector3d::UnitZ()) *
      Eigen::AngleAxisd(-pitch * deg2rad, Eigen::Vector3d::UnitY()))
      .toRotationMatrix();

    Eigen::Matrix3d B;
    B << 0, -1, 0,
      0, 0, -1,
      1, 0, 0;
    Eigen::Matrix3d A;
    A << 0, 1, 0,
      1, 0, 0,
      0, 0, -1;
    R_world2imu_ = B * R_WG.transpose() * A.transpose();
  }

  float yaw() const {return yaw_;}
  float pitch() const {return pitch_;}
  float roll() const {return roll_;}
  const Eigen::Matrix3d & R_world2imu() const {return R_world2imu_;}

private:
  float yaw_{0.0F};
  float pitch_{0.0F};
  float roll_{0.0F};
  Eigen::Matrix3d R_world2imu_ = Eigen::Matrix3d::Identity();
};

enum class AimedTargetType : uint8_t
{
  NONE,
  ARMOR_WITH_NO_MODEL,
  ARMOR_WITH_ARMOR_MODEL,
  ARMOR_WITH_VEHICLE_MODEL,
  VEHICLE_CENTER_WITH_VEHICLE_MODEL,
};

struct Plan
{
  AimedTargetType aimed_target_type{AimedTargetType::NONE};
  Eigen::Matrix<double, 3, 1> aimed_armor_pos = Eigen::Matrix<double, 3, 1>::Zero();
  double target_yaw{0.0};
  double target_yaw_speed{0.0};
  double target_yaw_acc{0.0};
  double target_pitch{0.0};
  double target_pitch_speed{0.0};
  double target_pitch_acc{0.0};
  int fire_enable{0};
  double target_distance{0.0};
};

// 参考工程用 4 个角点 + 置信度 + 颜色 + 标签表示一块装甲板。
// 本适配层不需要像素角点（PnP 已经在上游 pnp_solver 做过），只保留跟踪会用到的字段。
struct bbox_t
{
  float confidence{0.0f};
  int color_id{0};  // 0: red, 1: blue, 2: gray
  int tag_id{0};    // 1-7: robot, 8: outpost, 9: base
  DetectionSource source{DetectionSource::NEURAL_NETWORK};
};

struct Target
{
  TrackingState predictor_state{TrackingState::IDLE};
  UpdatingModelType updating_model_type{UpdatingModelType::ARMOR_MODEL};

  int ab_counter{0};
  bool vehicle_model_trust{false};

  // 整车状态 [yc, vy, xc, vx, zc, vz, yaw, vyaw, r, l, h]
  Eigen::Matrix<double, 11, 1> tracked_state = Eigen::Matrix<double, 11, 1>::Zero();
  // 整车观测 [y, x, z, yaw]
  Eigen::Matrix<double, 4, 1> tracked_measurement = Eigen::Matrix<double, 4, 1>::Zero();

  bbox_t tracked_armor{};
  // 当前应该打的那块板（由整车状态 + 匹配到的板号算出）[x, y, z, yaw]
  Eigen::Matrix<double, 4, 1> estimated_armor_m = Eigen::Matrix<double, 4, 1>::Zero();

  double another_r{0.26};
  double dz{0.0};

  // 装甲板模型的一维 KF 状态
  Eigen::Matrix<double, 2, 1> yaw_state = Eigen::Matrix<double, 2, 1>::Zero();
  Eigen::Matrix<double, 1, 1> yaw_measurement = Eigen::Matrix<double, 1, 1>::Zero();
  Eigen::Matrix<double, 2, 1> armor_x_state = Eigen::Matrix<double, 2, 1>::Zero();
  Eigen::Matrix<double, 1, 1> armor_x_measurement = Eigen::Matrix<double, 1, 1>::Zero();
  Eigen::Matrix<double, 2, 1> armor_y_state = Eigen::Matrix<double, 2, 1>::Zero();
  Eigen::Matrix<double, 1, 1> armor_y_measurement = Eigen::Matrix<double, 1, 1>::Zero();
  Eigen::Matrix<double, 2, 1> armor_z_state = Eigen::Matrix<double, 2, 1>::Zero();
  Eigen::Matrix<double, 1, 1> armor_z_measurement = Eigen::Matrix<double, 1, 1>::Zero();
};

}  // namespace predict

#endif  // SHTECH_CORE_CORE_TYPES_HPP_
