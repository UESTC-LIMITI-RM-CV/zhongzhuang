// 跟踪算法层：状态机 + 匹配 + 单目标维护
// 不依赖任何 ROS 消息，节点负责把 msg 转成 std::vector<ArmorData>。
//
// 2026 改动（参考 shtech_auto_aim 的多模型思路）：
//   同时维护两套估计器：
//     1. 装甲板模型（ArmorModel）：只跟踪当前匹配到的那一块板，低速平移时非常稳；
//     2. 整车模型（Target 11 维 EKF）：目标绕自身旋转时才是正确模型。
//   用目标转速做带滞回的三态切换 ARMOR -> BOTH -> VEHICLE：
//     - ARMOR：只更新装甲板模型，输出单块板（armors_num = 1）；
//     - BOTH ：两个模型都更新，输出整车模型；
//     - VEHICLE：只更新整车模型，输出整车模型。
//   切换时用当前可信模型的状态重建另一个模型，保证输出连续。
//   换板（同一台车转到另一块板）用一步预测残差检测，只重设被污染的滤波器。

#ifndef ARMOR_TRACKER__TRACKER_HPP_
#define ARMOR_TRACKER__TRACKER_HPP_

#include <Eigen/Dense>

#include <deque>
#include <memory>
#include <string>
#include <vector>

#include "armor_tracker/armor_model.hpp"
#include "armor_tracker/target.hpp"
#include "armor_tracker/tracker_types.hpp"

namespace rm_auto_aim
{

enum class ArmorsNum { SINGLE_1 = 1, BALANCE_2 = 2, OUTPOST_3 = 3, NORMAL_4 = 4 };

// 当前采用的运动模型
enum class ModelType { ARMOR = 0, BOTH = 1, VEHICLE = 2 };

class Tracker
{
public:
  explicit Tracker(const TrackerConfig & config);

  enum State { LOST, DETECTING, TRACKING, TEMP_LOST, CHANGE_TARGET };

  void init(const std::vector<ArmorData> & armors);
  void update(const std::vector<ArmorData> & armors, double dt);

  // ---- 对外状态（节点读取）----
  State tracker_state = LOST;

  int tracking_thres = 3;
  int lost_thres = 24;
  int change_thres = 20;

  std::string tracked_id;
  ArmorData tracked_armor;
  ArmorsNum tracked_armors_num = ArmorsNum::NORMAL_4;

  double info_position_diff = 0.0;
  double info_yaw_diff = 0.0;

  Eigen::VectorXd measurement{Eigen::VectorXd::Zero(4)};
  Eigen::VectorXd target_state{Eigen::VectorXd::Zero(11)};

  // 兼容旧节点字段：每帧由状态推出
  double dz = 0.0;
  double another_r = 0.2;

  // ---- 双模型输出 ----
  // true  -> 本帧输出「装甲板模型」：position 就是瞄准点，节点应发布 armors_num = 1，
  //          radius_1 / radius_2 无意义。
  // false -> 输出整车模型（原来的 11 维 EKF）。
  bool armorModelOutput() const { return armor_model_output_; }
  ModelType modelType() const { return model_type_; }
  Eigen::Vector3d armorModelPosition() const { return armor_model_.position(); }
  Eigen::Vector3d armorModelVelocity() const { return armor_model_.velocity(); }
  double armorModelYaw() const { return armor_model_.yaw(); }
  double armorModelYawRate() const { return armor_model_.yawRate(); }

  // 由换板节奏估算的目标转速 rad/s（只在 ARMOR 模式下有意义）
  double rotationSpeedEstimate() const;

private:
  void initTarget(const ArmorData & armor);
  void updateArmorsNum(const ArmorData & armor);

  const ArmorData * matchArmorModel(const std::vector<ArmorData> & armors);
  const ArmorData * matchVehicleModel(const std::vector<ArmorData> & armors);

  void updateTrackerState(bool matched);
  void applyStateLimits();

  void selectModelType();
  void transitionTo(ModelType next);
  void registerJump();

  void syncOutputs();

  TrackerConfig config_{};
  bool dual_model_{false};

  ModelType model_type_{ModelType::VEHICLE};
  ModelType pending_model_{ModelType::VEHICLE};
  int pending_model_count_{0};
  bool armor_model_output_{false};

  ArmorModel armor_model_;
  std::unique_ptr<Target> target_;

  int armor_num_{4};  // 整车模型的板数（= tracked_armors_num）
  double time_s_{0.0};
  double last_switch_time_{-1.0e9};
  std::deque<double> jump_times_;

  int detect_count_ = 0;
  int lost_count_ = 0;
  int change_count_ = 0;
};

}  // namespace rm_auto_aim

#endif  // ARMOR_TRACKER__TRACKER_HPP_
