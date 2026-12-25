#include "armor_tracker/tracker.hpp"

#include <algorithm>
#include <cmath>
#include <cstddef>
#include <limits>

#include "armor_tracker/math_tools.hpp"

namespace rm_auto_aim
{
namespace
{
Eigen::VectorXd defaultP0()
{
  Eigen::VectorXd p(11);
  p << 0.08 * 0.08,  // xc
    1.0,             // vx
    0.08 * 0.08,     // yc
    1.0,             // vy
    0.08 * 0.08,     // zc
    1.0,             // vz
    0.25 * 0.25,     // yaw
    3.0 * 3.0,       // v_yaw
    0.15 * 0.15,     // r   （比 rm_vision 放宽，避免一开始就"锁死"）
    0.10 * 0.10,     // l
    0.10 * 0.10;     // h
  return p;
}

// 换板统计窗口：只在这个时间窗内统计换板次数来估转速
constexpr double kJumpWindowSeconds = 2.0;
// 至少要几个换板事件才认为"确实在转"，避免一两帧误检把模型切走
constexpr std::size_t kJumpCountForRotation = 3;
// 换板间隔的最大变异系数：真实旋转间隔规律，误检间隔杂乱
constexpr double kJumpIntervalMaxCv = 0.35;
// 两次模型切换之间的最小间隔（秒）。切换会改变下游 armors_num 语义，
// 太频繁会让瞄准点反复跳。
constexpr double kMinSwitchInterval = 1.0;
}  // namespace

Tracker::Tracker(const TrackerConfig & config)
: config_(config)
{
  dual_model_ = config_.enable_dual_model && config_.fixed_armors_num != 1;
  armor_model_.configure(
    config_.armor_model_q_position, config_.armor_model_q_yaw,
    config_.armor_model_r_position, config_.armor_model_r_yaw,
    config_.armor_jump_threshold, config_.armor_jump_yaw_threshold,
    config_.max_linear_speed, config_.max_yaw_speed);
  tracking_thres = config_.tracking_thres;
  model_type_ = dual_model_ ? ModelType::ARMOR : ModelType::VEHICLE;
  pending_model_ = model_type_;
}

void Tracker::init(const std::vector<ArmorData> & armors)
{
  if (armors.empty()) {
    return;
  }

  // 选离画面中心最近的那块
  const ArmorData * best = &armors.front();
  for (const auto & a : armors) {
    if (a.distance_to_center < best->distance_to_center) {
      best = &a;
    }
  }

  tracked_armor = *best;
  tracked_id = best->number;
  updateArmorsNum(*best);
  initTarget(*best);

  tracker_state = DETECTING;
  detect_count_ = 0;
  lost_count_ = 0;
  change_count_ = 0;
  time_s_ = 0.0;
  jump_times_.clear();
  pending_model_count_ = 0;
  last_switch_time_ = -kMinSwitchInterval;

  if (dual_model_) {
    armor_model_.reset(*best);
    // 前哨站转得很快，直接用整车模型，避免开局先走一段装甲板模型
    model_type_ = (tracked_armors_num == ArmorsNum::OUTPOST_3) ?
      ModelType::VEHICLE : ModelType::ARMOR;
  } else {
    model_type_ = ModelType::VEHICLE;
  }
  pending_model_ = model_type_;
  armor_model_output_ = (model_type_ == ModelType::ARMOR) && armor_model_.initialized();

  syncOutputs();
}

void Tracker::initTarget(const ArmorData & armor)
{
  const double radius = std::max(
    config_.min_radius, std::min(config_.max_radius, config_.init_radius));
  target_ = std::make_unique<Target>(
    armor, armor_num_, radius, defaultP0(), config_);
  syncOutputs();
}

void Tracker::updateArmorsNum(const ArmorData &)
{
  if (config_.fixed_armors_num == 1) {
    tracked_armors_num = ArmorsNum::SINGLE_1;
  } else if (config_.fixed_armors_num == 2) {
    tracked_armors_num = ArmorsNum::BALANCE_2;
  } else if (config_.fixed_armors_num == 3 || tracked_id == "outpost") {
    tracked_armors_num = ArmorsNum::OUTPOST_3;
  } else if (config_.fixed_armors_num == 4 || config_.fixed_armors_num == 0) {
    tracked_armors_num = ArmorsNum::NORMAL_4;
  }
  armor_num_ = static_cast<int>(tracked_armors_num);
}

const ArmorData * Tracker::matchArmorModel(const std::vector<ArmorData> & armors)
{
  // 装甲板模型只管"当前这一块板"。
  // 这里不做 yaw 门限匹配：目标转到另一块板时，新板和旧板的 yaw 差 90°、
  // 位置差 0.3~0.4 m，如果按整车模型的严格门限会直接判成"没匹配上"→ 丢目标。
  // 正确做法是照常接受同号板的观测，交给装甲板模型内部的换板检测去重设滤波器。
  if (!armor_model_.initialized()) {
    info_position_diff = std::numeric_limits<double>::infinity();
    info_yaw_diff = std::numeric_limits<double>::infinity();
    return nullptr;
  }

  const Eigen::Vector3d predicted = armor_model_.position();
  const double predicted_yaw = armor_model_.yaw();
  const double plate_step =
    2.0 * M_PI / static_cast<double>(std::max(2, armor_num_));

  const ArmorData * best = nullptr;
  double best_pos_diff = std::numeric_limits<double>::infinity();
  double best_yaw_diff = std::numeric_limits<double>::infinity();

  for (const auto & armor : armors) {
    if (armor.number != tracked_id) {
      continue;
    }
    if (!armor.xyz.allFinite() || !std::isfinite(armor.yaw)) {
      continue;
    }

    const double pos_diff = (predicted - armor.xyz).norm();
    if (pos_diff >= std::max(config_.armor_model_match_distance, config_.max_match_distance)) {
      continue;
    }
    const double yaw_diff = std::abs(limitRad(armor.yaw - predicted_yaw));

    // 门限放得很宽是为了不在换板时丢目标；但"位置跳了很多"必须同时满足
    // "yaw 正好差了一整块板的角度"才接受，避免把另一台同号/误识别的车
    // 当成换板锁过去（同号车相距 0.5~1.5 m 时这种情况会真的发生）。
    if (pos_diff > config_.armor_jump_threshold) {
      const bool looks_like_plate_switch =
        std::abs(yaw_diff - plate_step) < config_.armor_jump_yaw_threshold ||
        std::abs(yaw_diff - 2.0 * plate_step) < config_.armor_jump_yaw_threshold;
      if (!looks_like_plate_switch) {
        continue;
      }
    }

    if (pos_diff < best_pos_diff) {
      best_pos_diff = pos_diff;
      best_yaw_diff = yaw_diff;
      best = &armor;
    }
  }

  info_position_diff = best ? best_pos_diff : std::numeric_limits<double>::infinity();
  info_yaw_diff = best ? best_yaw_diff : std::numeric_limits<double>::infinity();
  return best;
}

const ArmorData * Tracker::matchVehicleModel(const std::vector<ArmorData> & armors)
{
  // 原来的匹配：只用同号装甲板，按"位置 + 角度"的归一化代价选最优
  const auto xyza_list = target_->armorXyzaList();

  const ArmorData * best = nullptr;
  double best_cost = std::numeric_limits<double>::max();
  double best_pos_diff = 0.0;
  double best_yaw_diff = 0.0;

  for (const auto & armor : armors) {
    if (armor.number != tracked_id) {
      continue;
    }
    if (!armor.xyz.allFinite() || !std::isfinite(armor.yaw)) {
      continue;
    }

    for (const auto & xyza : xyza_list) {
      const Eigen::Vector3d pred(xyza[0], xyza[1], xyza[2]);
      const double pos_diff = (pred - armor.xyz).norm();
      const double yaw_diff = std::abs(limitRad(armor.yaw - xyza[3]));

      if (pos_diff >= config_.max_match_distance || yaw_diff >= config_.max_match_yaw_diff) {
        continue;
      }

      const double cost =
        pos_diff / config_.max_match_distance + yaw_diff / config_.max_match_yaw_diff;
      if (cost < best_cost) {
        best_cost = cost;
        best = &armor;
        best_pos_diff = pos_diff;
        best_yaw_diff = yaw_diff;
      }
    }
  }

  info_position_diff = best ? best_pos_diff : std::numeric_limits<double>::infinity();
  info_yaw_diff = best ? best_yaw_diff : std::numeric_limits<double>::infinity();
  return best;
}

void Tracker::update(const std::vector<ArmorData> & armors, double dt)
{
  if (!target_) {
    tracker_state = LOST;
    return;
  }

  time_s_ += dt;

  target_->predict(dt);
  if (dual_model_) {
    armor_model_.predict(dt);
  }

  // 整车模型只有在被信任（不是 ARMOR 模式）时才用发散判据；
  // ARMOR 模式下它只是陪跑，不代表目标真实状态。
  if (model_type_ != ModelType::ARMOR && target_->diverged()) {
    if (dual_model_ && armor_model_.initialized()) {
      // 装甲板模型还在跟目标，只是整车模型发散：用它重建整车模型，
      // 不应该因为陪跑的模型发散就把整个目标丢掉。
      target_->resetFromArmorModel(
        armor_model_.position(), armor_model_.velocity(),
        armor_model_.yaw(), armor_model_.yawRate());
    } else {
      tracker_state = LOST;
      target_.reset();
      armor_model_output_ = false;
      jump_times_.clear();
      return;
    }
  }

  const ArmorData * best = nullptr;
  if (dual_model_ && model_type_ == ModelType::ARMOR) {
    best = matchArmorModel(armors);
  } else {
    best = matchVehicleModel(armors);
  }
  const bool matched = (best != nullptr);
  if (matched) {
    tracked_armor = *best;
  }

  // 两个模型都持续更新，只切换「用哪个模型的输出」。
  // 参考工程在未激活时不更新另一个模型，但它自己也记录了副作用：
  // 切回整车模型时速度恒为 0，需要重新收敛；而切换瞬间匹配门限一旦不满足
  // 就会直接丢目标。这里改成两套模型全程陪跑，切换时输出是连续的。
  bool jumped = false;
  if (dual_model_) {
    if (matched) {
      // 只用装甲板模型的「观测位置跳变」判换板。
      // 整车模型的板号会在低速时因 yaw 估计模糊而翻转，那不是真实换板，
      // 如果把它算进来会误判成目标在旋转，把模型切走。
      jumped = armor_model_.update(*best);
      target_->update(*best);
      applyStateLimits();
    }
    // ARMOR 模式下整车模型只是陪跑，万一发散了就用装甲板状态重建，
    // 避免将来切过去时输出垃圾。
    if (model_type_ == ModelType::ARMOR && target_->diverged() &&
      armor_model_.initialized())
    {
      target_->resetFromArmorModel(
        armor_model_.position(), armor_model_.velocity(),
        armor_model_.yaw(), armor_model_.yawRate());
    }
  } else {
    if (matched) {
      target_->update(*best);
      applyStateLimits();
      jumped = jumped || target_->jumped;
    }
  }

  if (jumped) {
    registerJump();
  }

  selectModelType();
  updateTrackerState(matched);
  syncOutputs();
}

void Tracker::applyStateLimits()
{
  auto & x = target_->ekfMutable().x;
  if (!x.allFinite()) {
    return;
  }

  Eigen::Vector2d v(x[1], x[3]);
  const double speed = v.norm();
  if (speed > config_.max_linear_speed && speed > 1e-9) {
    v *= config_.max_linear_speed / speed;
    x[1] = v.x();
    x[3] = v.y();
  }
  x[5] = std::max(-config_.max_linear_speed, std::min(config_.max_linear_speed, x[5]));
  x[7] = std::max(-config_.max_yaw_speed, std::min(config_.max_yaw_speed, x[7]));
  x[6] = limitRad(x[6]);
  x[8] = std::max(config_.min_radius, std::min(config_.max_radius, x[8]));
  // l 是「第二圈半径 - 第一圈半径」。RM 的 4 板车两组板基本同半径，l 应该在 0 附近；
  // 这里钳到 ±0.05 是为了保证 r2 = r + l 始终落在 Target::diverged() 的合法区间内
  // （否则一个钳位内合法的 l 会让 r2 越过发散判据，目标被反复重建）。
  x[9] = std::max(-0.05, std::min(0.05, x[9]));
  x[10] = std::max(-0.2, std::min(0.2, x[10]));
}

void Tracker::registerJump()
{
  jump_times_.push_back(time_s_);
  while (!jump_times_.empty() && (time_s_ - jump_times_.front()) > kJumpWindowSeconds) {
    jump_times_.pop_front();
  }
}

double Tracker::rotationSpeedEstimate() const
{
  if (armor_num_ < 2 || jump_times_.size() < kJumpCountForRotation) {
    return 0.0;
  }

  // 真实旋转时换板间隔基本相等；误检造成的换板间隔很不规律。
  // 用间隔的变异系数做一次筛选，避免几帧噪声把模型切到整车模式。
  const std::size_t n = jump_times_.size();
  double sum = 0.0;
  for (std::size_t i = 1; i < n; ++i) {
    sum += jump_times_[i] - jump_times_[i - 1];
  }
  const double mean = sum / static_cast<double>(n - 1);
  if (mean < 0.05) {
    return 0.0;
  }
  double var_sum = 0.0;
  for (std::size_t i = 1; i < n; ++i) {
    const double d = (jump_times_[i] - jump_times_[i - 1]) - mean;
    var_sum += d * d;
  }
  const double std_dev = std::sqrt(var_sum / static_cast<double>(n - 1));
  if (std_dev > kJumpIntervalMaxCv * mean) {
    return 0.0;
  }

  const double plate_angle = 2.0 * M_PI / static_cast<double>(armor_num_);
  return plate_angle / mean;
}

void Tracker::selectModelType()
{
  if (!dual_model_ || !target_) {
    model_type_ = ModelType::VEHICLE;
    armor_model_output_ = false;
    return;
  }

  // 装甲板模型侧的转速：yaw 滤波器速度（换板后的片段内它等于目标真实转速）
  // 加上换板节奏估计（换板被重置后速度信号会短暂丢失，用节奏补上）。
  const double armor_rate =
    std::max(std::abs(armor_model_.yawRate()), rotationSpeedEstimate());
  const double vehicle_rate = std::abs(target_->x()[7]);

  ModelType desired = model_type_;
  if (model_type_ == ModelType::ARMOR) {
    if (armor_rate > config_.armor_model_threshold) {
      desired = ModelType::BOTH;
    }
  } else if (model_type_ == ModelType::BOTH) {
    if (vehicle_rate > config_.vehicle_model_threshold) {
      desired = ModelType::VEHICLE;
    } else if (armor_rate < 0.5 * config_.armor_model_threshold) {
      desired = ModelType::ARMOR;
    }
  } else {
    if (vehicle_rate < 0.7 * config_.vehicle_model_threshold) {
      desired = ModelType::BOTH;
    }
  }

  // 切换代价很高：armors_num 会从 1 变 4，下游选板要重新锁定，瞄准点会跳。
  // 所以要求「条件连续满足若干帧」+「距上次切换至少 kMinSwitchInterval 秒」。
  const bool can_switch = (time_s_ - last_switch_time_) > kMinSwitchInterval;

  if (desired == model_type_) {
    pending_model_count_ = 0;
    pending_model_ = model_type_;
  } else {
    if (desired != pending_model_) {
      pending_model_ = desired;
      pending_model_count_ = 1;
    } else {
      ++pending_model_count_;
    }
    // 回落到低速模型更保守一些，避免在阈值附近来回切
    const int need = (desired == ModelType::ARMOR) ? 8 : 5;
    if (pending_model_count_ >= need && can_switch) {
      transitionTo(desired);
      last_switch_time_ = time_s_;
      pending_model_count_ = 0;
      pending_model_ = model_type_;
    }
  }

  armor_model_output_ = (model_type_ == ModelType::ARMOR) && armor_model_.initialized();
}

void Tracker::transitionTo(ModelType next)
{
  // 两套模型全程都在更新，切换输出模型不需要再重建状态，保证输出连续。
  model_type_ = next;
}

void Tracker::updateTrackerState(bool matched)
{
  // ---- 状态机 ----
  if (tracker_state == DETECTING) {
    if (matched) {
      if (++detect_count_ > tracking_thres) {
        detect_count_ = 0;
        tracker_state = TRACKING;
      }
    } else {
      detect_count_ = 0;
      tracker_state = LOST;
      target_.reset();
    }
  } else if (tracker_state == TRACKING) {
    if (!matched) {
      tracker_state = TEMP_LOST;
      lost_count_ = 1;
    }
  } else if (tracker_state == TEMP_LOST) {
    if (matched) {
      tracker_state = TRACKING;
      lost_count_ = 0;
    } else if (++lost_count_ > lost_thres) {
      lost_count_ = 0;
      tracker_state = LOST;
      target_.reset();
    }
  } else if (tracker_state == CHANGE_TARGET) {
    if (++change_count_ > change_thres) {
      change_count_ = 0;
      tracker_state = TRACKING;
    }
  }
}

void Tracker::syncOutputs()
{
  if (!target_) {
    return;
  }

  target_state = target_->x();
  if (target_state.size() >= 11) {
    another_r = target_state[8] + target_state[9];  // 第二圈半径
    dz = target_state[10];                          // 第二圈高度差
  }

  if (dual_model_ && model_type_ == ModelType::ARMOR && armor_model_.initialized()) {
    // 装甲板模式下 measurement 直接用装甲板模型的输出，调试信息才对得上
    measurement << armor_model_.position(), armor_model_.yaw();
    return;
  }

  const auto xyza_list = target_->armorXyzaList();
  if (!xyza_list.empty()) {
    measurement << xyza_list[0][0], xyza_list[0][1], xyza_list[0][2], xyza_list[0][3];
  }
}

}  // namespace rm_auto_aim
