// 从参考工程 shtech_auto_aim 的 predict/Tracker.cpp 移植。
//
// 逐字保留的算法部分：
//   - 4 个一维 KF 的装甲板模型（yaw / x / y / z）
//   - 11 维整车 IESEKF（f / h / F / H / Q / R 全部按参考工程公式）
//   - 基于 yaw KF 转速的三态切换 ARMOR_MODEL <-> BOTH <-> VEHICLE_MODEL
//   - 换板检测（same_position_threshold=0.2 m）与分组 reset
//   - 熵权法板号匹配 match_armor_id()
//   - 前哨站专用约束（|ω|>2.5 钉到 ±3.14、r=0.33、l=0）
//   - 半径钳位 radium_limit()
//
// 仅有两处刻意改动（都会在本文件的注释和移植记录里标出）：
//   1. dt 做了 [1ms, 100ms] 钳位（参考工程 dt 无上限，掉帧时 CWNA 的 dt^4 项会炸）；
//   2. 删掉全部 std::cout 调试输出和 debug_gui 参数面板。
#include "shtech_core/Tracker.hpp"

#include <algorithm>
#include <string>

namespace predict
{

Tracker::Tracker()
: last_tp(std::chrono::high_resolution_clock::now()),
  detecting_counter(0),
  temp_lost_counter(0),
  yaw_speed_diverge_counter(0),
  rotate_counter(0)
{
  target_init();
  armor_state_kf_init();
  whole_state_ekf_init();
}

void Tracker::force_idle()
{
  target.predictor_state = TrackingState::IDLE;
  detecting_counter = 0;
  temp_lost_counter = 0;
  rotate_counter = 0;
  target.vehicle_model_trust = false;
}

const Target & Tracker::reset_target(const Eigen::Matrix<double, 4, 1> & measurement, TP & tp)
{
  // 新目标状态对应当前观测时刻，避免把建轨前等待时间计入下一帧 dt
  last_tp = tp;
  target.tracked_measurement = measurement;

  reset_whole_state_ekf();
  reset_yaw_kf();
  reset_armor_x_kf();
  reset_armor_y_kf();
  reset_armor_z_kf();

  detecting_counter++;
  target.predictor_state = TrackingState::DETECTING;
  target.updating_model_type = UpdatingModelType::ARMOR_MODEL;

  rotate_counter = 0;
  target.vehicle_model_trust = false;

  return target;
}

const Target & Tracker::get_target() const
{
  return target;
}

TrackingState Tracker::get_tracker_state() const
{
  return target.predictor_state;
}

const Target & Tracker::track(
  const Eigen::Matrix<double, 4, 1> & measurement,
  const Eigen::Matrix<double, 4, 1> & secondary_measurement,
  const int same_id_armor_count, const int tag_id, const TP & tp, const double attitude_yaw)
{
  (void)secondary_measurement;  // 参考工程里该形参也未使用，保留签名以便对照
  (void)attitude_yaw;           // 只被未调用的 check_ekf_divergence 使用

  dt = std::chrono::duration_cast<std::chrono::microseconds>(tp - last_tp).count() / 1e6;
  // 刻意改动 1：dt 钳位，防止掉帧/时间戳回跳把过程噪声炸掉
  dt = std::max(0.001, std::min(0.1, dt));

  Eigen::Matrix<double, 3, 1> measured_pw(
    target.tracked_measurement(1, 0), target.tracked_measurement(0, 0),
    target.tracked_measurement(2, 0));
  Eigen::Matrix<double, 3, 1> tracked_pw(measurement(1, 0), measurement(0, 0), measurement(2, 0));
  double min_position_diff = (measured_pw - tracked_pw).norm();

  if (same_id_armor_count) {
    target.tracked_measurement = measurement;
    target.tracked_measurement(3, 0) =
      mathutils::limit_rad(target.tracked_measurement(3, 0));
  }

  // === 预测 ===
  target.tracked_state = whole_state_ekf.predict();

  // 前哨站专用状态约束
  if (tag_id == 8) {
    if (std::abs(target.tracked_state(7, 0)) > outpost_fix_yaw_speed_threshold) {
      target.tracked_state(7, 0) =
        target.tracked_state(7, 0) > 0 ? outpost_yaw_speed : -outpost_yaw_speed;
    }
    target.tracked_state(8, 0) = outpost_r;
    target.tracked_state(9, 0) = 0.0;

    p_coord = 1e2;
    p_yaw = 1e1;
  } else {
    p_coord = 1e2;
    p_yaw = 4e2;
  }

  update_tracker_state(same_id_armor_count);

  // === 偏航角 KF（用于模型选择） ===
  if (same_id_armor_count) {
    if (min_position_diff < same_position_threshold) {
      target.yaw_measurement << target.tracked_measurement(3, 0);
      target.yaw_state = yaw_kf.update(target.yaw_measurement);
    } else {
      reset_yaw_kf();  // 装甲板跳变
    }
  }

  // === 模型选择 ===
  tracker_model_select();

  // === 装甲板模型更新（x/y/z） ===
  if (same_id_armor_count) {
    if (target.updating_model_type != UpdatingModelType::VEHICLE_MODEL) {
      if (min_position_diff < same_position_threshold) {
        target.armor_y_measurement << target.tracked_measurement(0, 0);
        target.armor_y_state = armor_y_kf.update(target.armor_y_measurement);

        target.armor_x_measurement << target.tracked_measurement(1, 0);
        target.armor_x_state = armor_x_kf.update(target.armor_x_measurement);

        target.armor_z_measurement << target.tracked_measurement(2, 0);
        target.armor_z_state = armor_z_kf.update(target.armor_z_measurement);
      } else {
        reset_armor_y_kf();
        reset_armor_x_kf();
        reset_armor_z_kf();
      }
    } else {
      reset_armor_y_kf();
      reset_armor_x_kf();
      reset_armor_z_kf();
    }
  }

  // === 整车模型更新 ===
  if (same_id_armor_count) {
    if (target.updating_model_type != UpdatingModelType::ARMOR_MODEL) {
      if (same_id_armor_count == 1 || same_id_armor_count == 2) {
        int id = match_armor_id(target.tracked_measurement);
        target.tracked_state = whole_state_ekf.update(target.tracked_measurement, id);
      }

      if (min_position_diff > same_position_threshold) {
        target.ab_counter = 1 - target.ab_counter;
        if (rotate_counter < least_rotate_count) {
          rotate_counter++;
        }
        target.vehicle_model_trust = (rotate_counter >= least_rotate_count);
      }

      radium_limit();
    } else {
      reset_whole_state_ekf();
    }
  }

  last_tp = tp;
  return target;
}

Eigen::Vector3d Tracker::h_armor_xyz(const Eigen::Matrix<double, 11, 1> & x, int id)
{
  auto angle = mathutils::limit_rad(x[6] + id * M_PI_2);
  auto use_l_h = id == 1 || id == 3;

  auto r = (use_l_h) ? x[8] + x[9] : x[8];
  auto armor_x = x[0] - r * std::cos(angle);
  auto armor_y = x[2] - r * std::sin(angle);
  auto armor_z = (use_l_h) ? x[4] + x[10] : x[4];

  return {armor_x, armor_y, armor_z};
}

std::vector<Eigen::Vector4d> Tracker::armor_xyza_list()
{
  std::vector<Eigen::Vector4d> _armor_xyza_list;
  for (int i = 0; i < 4; i++) {
    auto angle = mathutils::limit_rad(target.tracked_state(6, 0) + i * M_PI_2);
    Eigen::Vector3d xyz = h_armor_xyz(target.tracked_state, i);
    _armor_xyza_list.push_back({xyz[0], xyz[1], xyz[2], angle});
  }
  return _armor_xyza_list;
}

// 熵权法板号匹配（参考工程原算法）
int Tracker::match_armor_id(const Eigen::Matrix<double, 4, 1> & measurement)
{
  std::vector<Eigen::Vector4d> standard_armors = armor_xyza_list();
  mathutils::Pos3D matched_armor_pos = {measurement(1, 0), measurement(0, 0), measurement(2, 0)};

  Eigen::Matrix<double, 4, 2> negative_score;
  for (int j = 0; j < 4; j++) {
    mathutils::Pos3D standard_armor_pos = {
      standard_armors[j][1], standard_armors[j][0], standard_armors[j][2]};
    negative_score(j, 0) = mathutils::distance_3D(matched_armor_pos - standard_armor_pos);
    negative_score(j, 1) =
      std::abs(mathutils::limit_rad(measurement(3, 0) - standard_armors[j](3, 0)));
  }

  Eigen::Matrix<double, 4, 2> regular_score;
  for (int i = 0; i < regular_score.rows(); i++) {
    const double rng0 = negative_score.col(0).maxCoeff() - negative_score.col(0).minCoeff();
    const double rng1 = negative_score.col(1).maxCoeff() - negative_score.col(1).minCoeff();
    // 防除零：4 块板位置/角度完全一致时极差为 0（参考工程未处理）
    regular_score(i, 0) = (rng0 > 1e-12) ?
      (negative_score.col(0).maxCoeff() - negative_score(i, 0)) / rng0 : 0.25;
    regular_score(i, 1) = (rng1 > 1e-12) ?
      (negative_score.col(1).maxCoeff() - negative_score(i, 1)) / rng1 : 0.25;
  }

  Eigen::Matrix<double, 4, 2> score_weight;
  Eigen::RowVector2d col_sum = regular_score.colwise().sum();
  for (int i = 0; i < score_weight.rows(); i++) {
    score_weight(i, 0) = (col_sum(0) > 1e-12) ? regular_score(i, 0) / col_sum(0) : 0.25;
    score_weight(i, 1) = (col_sum(1) > 1e-12) ? regular_score(i, 1) / col_sum(1) : 0.25;
  }

  Eigen::Vector2d entropy = Eigen::Vector2d::Zero();
  for (int i = 0; i < score_weight.rows(); i++) {
    if (score_weight(i, 0) != 0) entropy(0) -= score_weight(i, 0) * std::log(score_weight(i, 0));
    if (score_weight(i, 1) != 0) entropy(1) -= score_weight(i, 1) * std::log(score_weight(i, 1));
  }
  entropy /= std::log(static_cast<double>(score_weight.rows()));

  const double denom = 2 - entropy.sum();
  Eigen::Vector2d weight =
    denom > 1e-12 ? Eigen::Vector2d((Eigen::Vector2d::Ones() - entropy) / denom)
                  : Eigen::Vector2d(0.5, 0.5);

  Eigen::Matrix<double, 1, 4> score;
  for (int j = 0; j < 4; j++) {
    // 用 dot 而不是 1x1 乘积表达式，避免依赖 Eigen 对 Product 的标量隐式转换
    score(0, j) = negative_score.row(j).dot(weight);
  }

  int index = 0;
  Eigen::Index idx = 0;
  score.row(0).minCoeff(&idx);
  index = static_cast<int>(idx);
  return index;
}

void Tracker::target_init()
{
  target.predictor_state = TrackingState::IDLE;
  target.updating_model_type = UpdatingModelType::ARMOR_MODEL;
  target.ab_counter = 0;
  target.vehicle_model_trust = false;

  target.tracked_state.setZero();
  target.tracked_measurement.setZero();
  target.estimated_armor_m.setZero();

  target.yaw_state.setZero();
  target.yaw_measurement.setZero();
  target.armor_x_state.setZero();
  target.armor_x_measurement.setZero();
  target.armor_y_state.setZero();
  target.armor_y_measurement.setZero();
  target.armor_z_state.setZero();
  target.armor_z_measurement.setZero();

  target.another_r = 0.26;
  target.dz = 0.0;

  target.tracked_armor = bbox_t{};
  target.tracked_armor.confidence = 0.0f;
  target.tracked_armor.color_id = 0;
  target.tracked_armor.tag_id = 0;
  target.tracked_armor.source = DetectionSource::NEURAL_NETWORK;
}

void Tracker::armor_state_kf_init()
{
  // === 偏航角 KF ===
  auto yaw_update_A = [this](const Eigen::Matrix<double, 2, 1> &) {
    Eigen::Matrix<double, 2, 2> A;
    A << 1, dt, 0, 1;
    return A;
  };
  auto yaw_update_H = [this](const Eigen::Matrix<double, 1, 1> &) {
    Eigen::Matrix<double, 1, 2> H;
    H << 1, 0;
    return H;
  };
  auto yaw_update_Q = [this](const Eigen::Matrix<double, 2, 1> &) {
    Eigen::Matrix<double, 2, 2> Q;
    Q << std::pow(dt, 4) / 4 * q_kf_yaw, std::pow(dt, 3) / 2 * q_kf_yaw,
      std::pow(dt, 3) / 2 * q_kf_yaw, std::pow(dt, 2) * q_kf_yaw;
    return Q;
  };
  auto yaw_update_R = [this](const Eigen::Matrix<double, 1, 1> &) {
    Eigen::Matrix<double, 1, 1> R;
    R << r_yaw;
    return R;
  };
  yaw_kf = filter_2d(
    yaw_update_A, yaw_update_H, yaw_update_Q, yaw_update_R,
    Eigen::Matrix<double, 2, 2>::Zero(), Eigen::Matrix<double, 2, 1>::Zero());

  // === Y KF ===
  auto y_update_A = [this](const Eigen::Matrix<double, 2, 1> &) {
    Eigen::Matrix<double, 2, 2> A;
    A << 1, dt, 0, 1;
    return A;
  };
  auto y_update_H = [this](const Eigen::Matrix<double, 1, 1> &) {
    Eigen::Matrix<double, 1, 2> H;
    H << 1, 0;
    return H;
  };
  auto y_update_Q = [this](const Eigen::Matrix<double, 2, 1> &) {
    Eigen::Matrix<double, 2, 2> Q;
    Q << std::pow(dt, 4) / 4 * q_kf_y, std::pow(dt, 3) / 2 * q_kf_y,
      std::pow(dt, 3) / 2 * q_kf_y, std::pow(dt, 2) * q_kf_y;
    return Q;
  };
  auto y_update_R = [this](const Eigen::Matrix<double, 1, 1> &) {
    Eigen::Matrix<double, 1, 1> R;
    R << r_ycoord;
    return R;
  };
  armor_y_kf = filter_2d(
    y_update_A, y_update_H, y_update_Q, y_update_R,
    Eigen::Matrix<double, 2, 2>::Zero(), Eigen::Matrix<double, 2, 1>::Zero());

  // === X KF ===
  auto x_update_A = [this](const Eigen::Matrix<double, 2, 1> &) {
    Eigen::Matrix<double, 2, 2> A;
    A << 1, dt, 0, 1;
    return A;
  };
  auto x_update_H = [this](const Eigen::Matrix<double, 1, 1> &) {
    Eigen::Matrix<double, 1, 2> H;
    H << 1, 0;
    return H;
  };
  auto x_update_Q = [this](const Eigen::Matrix<double, 2, 1> &) {
    Eigen::Matrix<double, 2, 2> Q;
    Q << std::pow(dt, 4) / 4 * q_kf_x, std::pow(dt, 3) / 2 * q_kf_x,
      std::pow(dt, 3) / 2 * q_kf_x, std::pow(dt, 2) * q_kf_x;
    return Q;
  };
  auto x_update_R = [this](const Eigen::Matrix<double, 1, 1> &) {
    Eigen::Matrix<double, 1, 1> R;
    R << r_xcoord;
    return R;
  };
  armor_x_kf = filter_2d(
    x_update_A, x_update_H, x_update_Q, x_update_R,
    Eigen::Matrix<double, 2, 2>::Zero(), Eigen::Matrix<double, 2, 1>::Zero());

  // === Z KF ===
  auto z_update_A = [this](const Eigen::Matrix<double, 2, 1> &) {
    Eigen::Matrix<double, 2, 2> A;
    A << 1, dt, 0, 1;
    return A;
  };
  auto z_update_H = [this](const Eigen::Matrix<double, 1, 1> &) {
    Eigen::Matrix<double, 1, 2> H;
    H << 1, 0;
    return H;
  };
  auto z_update_Q = [this](const Eigen::Matrix<double, 2, 1> &) {
    Eigen::Matrix<double, 2, 2> Q;
    Q << std::pow(dt, 4) / 4 * q_kf_z, std::pow(dt, 3) / 2 * q_kf_z,
      std::pow(dt, 3) / 2 * q_kf_z, std::pow(dt, 2) * q_kf_z;
    return Q;
  };
  auto z_update_R = [this](const Eigen::Matrix<double, 1, 1> &) {
    Eigen::Matrix<double, 1, 1> R;
    R << r_zcoord;
    return R;
  };
  armor_z_kf = filter_2d(
    z_update_A, z_update_H, z_update_Q, z_update_R,
    Eigen::Matrix<double, 2, 2>::Zero(), Eigen::Matrix<double, 2, 1>::Zero());
}

void Tracker::whole_state_ekf_init()
{
  // 状态: yc, vy, xc, vx, zc, vz, yaw, vyaw, r, l, h
  // 观测: y, x, z, yaw
  auto f_ = [this](const Eigen::Matrix<double, 11, 1> & x) {
    Eigen::Matrix<double, 11, 1> x_pri = x;
    x_pri(0, 0) += x(1, 0) * dt;
    x_pri(2, 0) += x(3, 0) * dt;
    x_pri(4, 0) += x(5, 0) * dt;
    x_pri(6, 0) += x(7, 0) * dt;
    x_pri(6, 0) = mathutils::limit_rad(x_pri(6, 0));
    return x_pri;
  };

  auto cal_F_ = [this](const Eigen::Matrix<double, 11, 1> &) {
    Eigen::Matrix<double, 11, 11> F = Eigen::Matrix<double, 11, 11>::Identity();
    F(0, 1) = dt;
    F(2, 3) = dt;
    F(4, 5) = dt;
    F(6, 7) = dt;
    return F;
  };

  auto h_ = [](const Eigen::Matrix<double, 11, 1> & x, const int id) {
    Eigen::Matrix<double, 4, 1> z;
    auto angle = mathutils::limit_rad(x(6, 0) + id * M_PI_2);
    auto is_another_r = id == 1 || id == 3;
    auto r = is_another_r ? x(8, 0) + x(9, 0) : x(8, 0);

    z(0, 0) = x(0, 0) - r * std::cos(angle);
    z(1, 0) = x(2, 0) - r * std::sin(angle);
    z(2, 0) = is_another_r ? x(4, 0) + x(10, 0) : x(4, 0);
    z(3, 0) = angle;
    return z;
  };

  auto cal_H_ = [](const Eigen::Matrix<double, 11, 1> & x, const int id) {
    auto angle = mathutils::limit_rad(x(6, 0) + id * M_PI_2);
    auto is_another_r = id == 1 || id == 3;
    auto r = is_another_r ? x(8, 0) + x(9, 0) : x(8, 0);

    auto dx_dl = is_another_r ? -std::cos(angle) : 0.0;
    auto dy_dl = is_another_r ? -std::sin(angle) : 0.0;
    auto dz_dh = is_another_r ? 1.0 : 0.0;

    Eigen::Matrix<double, 4, 11> H = Eigen::Matrix<double, 4, 11>::Zero();
    H << 1, 0, 0, 0, 0, 0, r * std::sin(angle), 0, -std::cos(angle), dx_dl, 0,
      0, 0, 1, 0, 0, 0, -r * std::cos(angle), 0, -std::sin(angle), dy_dl, 0,
      0, 0, 0, 0, 1, 0, 0, 0, 0, 0, dz_dh,
      0, 0, 0, 0, 0, 0, 1, 0, 0, 0, 0;
    return H;
  };

  auto update_Q_ = [this](const Eigen::Matrix<double, 11, 1> &) {
    Eigen::Matrix<double, 11, 11> Q = Eigen::Matrix<double, 11, 11>::Zero();
    double q_x_x = std::pow(dt, 4) / 4 * p_coord;
    double q_x_vx = std::pow(dt, 3) / 2 * p_coord;
    double q_vx_vx = std::pow(dt, 2) * p_coord;
    double q_y_y = std::pow(dt, 4) / 4 * p_yaw;
    double q_y_vy = std::pow(dt, 3) / 2 * p_yaw;
    double q_vy_vy = std::pow(dt, 2) * p_yaw;

    Q(0, 0) = q_x_x;
    Q(0, 1) = q_x_vx;
    Q(1, 0) = q_x_vx;
    Q(1, 1) = q_vx_vx;
    Q(2, 2) = q_x_x;
    Q(2, 3) = q_x_vx;
    Q(3, 2) = q_x_vx;
    Q(3, 3) = q_vx_vx;
    Q(4, 4) = q_x_x;
    Q(4, 5) = q_x_vx;
    Q(5, 4) = q_x_vx;
    Q(5, 5) = q_vx_vx;
    Q(6, 6) = q_y_y;
    Q(6, 7) = q_y_vy;
    Q(7, 6) = q_y_vy;
    Q(7, 7) = q_vy_vy;
    Q(8, 8) = p_r;
    Q(9, 9) = p_r;
    Q(10, 10) = p_r;
    return Q;
  };

  // 观测噪声：球坐标 YPD + Yaw 的物理模型，R 随距离自适应、XY 平面各向异性
  auto update_R_ = [this](const Eigen::Matrix<double, 4, 1> & measurement) {
    Eigen::Matrix<double, 4, 4> R = Eigen::Matrix<double, 4, 4>::Zero();

    double meas_y = measurement(0, 0);
    double meas_x = measurement(1, 0);
    double meas_z = measurement(2, 0);

    double dist_xy_sq = meas_y * meas_y + meas_x * meas_x;
    double dist_xy = std::sqrt(dist_xy_sq);
    double dist_3d = std::sqrt(dist_xy_sq + meas_z * meas_z);

    if (dist_xy < 0.1) dist_xy = 0.1;
    if (dist_3d < 0.1) dist_3d = 0.1;

    Eigen::Vector2d u_radial(meas_y / dist_xy, meas_x / dist_xy);
    Eigen::Vector2d u_tangent(-meas_x / dist_xy, meas_y / dist_xy);

    double sigma_pos_tangent = dist_3d * std_dev_azi_angle;
    double sigma_pos_z = dist_3d * std_dev_ele_angle;
    double sigma_pos_radial = dist_3d * std_dev_dist_coeff;
    double sigma_yaw = std_dev_tgt_yaw;

    Eigen::Matrix2d R_pos_xy =
      std::pow(sigma_pos_radial, 2) * (u_radial * u_radial.transpose()) +
      std::pow(sigma_pos_tangent, 2) * (u_tangent * u_tangent.transpose());

    R.block<2, 2>(0, 0) = R_pos_xy;
    R(2, 2) = std::pow(sigma_pos_z, 2);
    R(3, 3) = std::pow(sigma_yaw, 2);
    return R;
  };

  Eigen::Matrix<double, 11, 11> P0;
  P0 = Eigen::Matrix<double, 11, 11>::Identity();

  Eigen::Matrix<double, 11, 1> X0;
  X0.setZero();
  X0(8, 0) = 0.26;  // 初始旋转半径

  auto x_add_ = [](const Eigen::Matrix<double, 11, 1> & x1, const Eigen::Matrix<double, 11, 1> & x2) {
    Eigen::Matrix<double, 11, 1> res = x1 + x2;
    res(6, 0) = mathutils::limit_rad(res(6, 0));
    return res;
  };

  auto x_minus_ = [](const Eigen::Matrix<double, 11, 1> & x1, const Eigen::Matrix<double, 11, 1> & x2) {
    Eigen::Matrix<double, 11, 1> res = x1 - x2;
    while (res(6, 0) > M_PI) res(6, 0) -= 2 * M_PI;
    while (res(6, 0) < -M_PI) res(6, 0) += 2 * M_PI;
    return res;
  };

  whole_state_ekf = mathutils::IESEKF_Double_Armor<4, 11>(
    f_, h_, cal_F_, cal_H_, update_Q_, update_R_, P0, X0, x_add_, x_minus_,
    5,      // max_iter
    1e-4);  // stop_threshold
}

void Tracker::update_tracker_state(const int same_id_armor_count)
{
  if (target.predictor_state == TrackingState::DETECTING) {
    if (same_id_armor_count) {
      detecting_counter++;
      if (detecting_counter > detecting_counter_threshold) {
        detecting_counter = 0;
        target.predictor_state = TrackingState::TRACKING;
      }
    } else {
      detecting_counter = 0;
      target.predictor_state = TrackingState::IDLE;
    }
  } else if (target.predictor_state == TrackingState::TRACKING) {
    if (!same_id_armor_count) {
      temp_lost_counter++;
      target.predictor_state = TrackingState::TEMP_LOST;
      temp_lost_tp = std::chrono::high_resolution_clock::now();
    }
  } else if (target.predictor_state == TrackingState::TEMP_LOST) {
    if (!same_id_armor_count) {
      temp_lost_counter++;
      if (temp_lost_counter > get_temp_lost_threshold()) {
        temp_lost_counter = 0;
        target.predictor_state = TrackingState::IDLE;
      }
    } else {
      temp_lost_counter = 0;
      target.predictor_state = TrackingState::TRACKING;
    }
  }
}

int Tracker::get_temp_lost_threshold() const
{
  return temp_lost_forced_threshold_ > 0 ? temp_lost_forced_threshold_
                                          : temp_lost_counter_threshold;
}

void Tracker::tracker_model_select()
{
  if (target.updating_model_type == UpdatingModelType::ARMOR_MODEL) {
    if (std::abs(target.yaw_state(1, 0)) > armor_model_threshold) {
      target.updating_model_type = UpdatingModelType::BOTH;
    }
  } else if (target.updating_model_type == UpdatingModelType::BOTH) {
    if (std::abs(target.yaw_state(1, 0)) > vehicle_model_threshold) {
      target.updating_model_type = UpdatingModelType::VEHICLE_MODEL;
    } else if (std::abs(target.yaw_state(1, 0)) < armor_model_threshold) {
      target.updating_model_type = UpdatingModelType::ARMOR_MODEL;
    }
  } else if (target.updating_model_type == UpdatingModelType::VEHICLE_MODEL) {
    if (std::abs(target.yaw_state(1, 0)) < vehicle_model_threshold) {
      target.updating_model_type = UpdatingModelType::BOTH;
    }
  }
}

void Tracker::reset_yaw_kf()
{
  target.yaw_measurement << target.tracked_measurement(3, 0);
  target.yaw_state(0, 0) = target.tracked_measurement(3, 0);
  yaw_kf.reset(target.yaw_state);
}

void Tracker::reset_armor_x_kf()
{
  target.armor_x_measurement << target.tracked_measurement(1, 0);
  target.armor_x_state << target.tracked_measurement(1, 0), 0;
  armor_x_kf.reset(target.armor_x_state);
}

void Tracker::reset_armor_y_kf()
{
  target.armor_y_measurement << target.tracked_measurement(0, 0);
  target.armor_y_state << target.tracked_measurement(0, 0), 0;
  armor_y_kf.reset(target.armor_y_state);
}

void Tracker::reset_armor_z_kf()
{
  target.armor_z_measurement << target.tracked_measurement(2, 0);
  target.armor_z_state << target.tracked_measurement(2, 0), 0;
  armor_z_kf.reset(target.armor_z_state);
}

void Tracker::reset_whole_state_ekf()
{
  double yc = target.tracked_measurement(0, 0) + 0.26 * std::cos(target.tracked_measurement(3, 0));
  double xc = target.tracked_measurement(1, 0) + 0.26 * std::sin(target.tracked_measurement(3, 0));

  target.tracked_state << yc, 0, xc, 0, target.tracked_measurement(2, 0), 0,
    target.tracked_measurement(3, 0), 0, 0.26, 0, 0;

  whole_state_ekf.reset(target.tracked_state);

  target.another_r = 0.26;
  target.dz = 0;
  target.ab_counter = 0;
  yaw_speed_diverge_counter = 0;
  rotate_counter = 0;
  target.vehicle_model_trust = false;
}

void Tracker::radium_limit()
{
  if (target.tracked_state(8, 0) < 0.12) {
    target.tracked_state(8, 0) = 0.12;
  } else if (target.tracked_state(8, 0) > 0.4) {
    target.tracked_state(8, 0) = 0.4;
  }

  if (target.tracked_state(8, 0) + target.tracked_state(9, 0) < 0.12) {
    target.tracked_state(9, 0) = 0.12 - target.tracked_state(8, 0);
  } else if (target.tracked_state(8, 0) + target.tracked_state(9, 0) > 0.4) {
    target.tracked_state(9, 0) = 0.4 - target.tracked_state(8, 0);
  }

  whole_state_ekf.reset(target.tracked_state);
}

// 参考工程定义了但从未调用；这里保留实现以便将来接入（不在 track() 里使用）
bool Tracker::check_ekf_divergence(const double attitude_yaw)
{
  bool yaw_diverge = false;
  if (target.tracked_state(6, 0) > M_PI_2 - attitude_yaw ||
    target.tracked_state(6, 0) < -M_PI_2 - attitude_yaw)
  {
    yaw_diverge = true;
  }

  if (std::abs(target.tracked_state(7, 0) - target.yaw_state(1, 0)) > yaw_speed_diverge_threshold) {
    yaw_speed_diverge_counter++;
  } else {
    yaw_speed_diverge_counter = 0;
  }

  bool yaw_speed_diverge = false;
  if (yaw_speed_diverge_counter > yaw_speed_diverge_counter_threshold) {
    yaw_speed_diverge_counter = 0;
    yaw_speed_diverge = true;
  }

  return yaw_diverge || yaw_speed_diverge;
}

}  // namespace predict
