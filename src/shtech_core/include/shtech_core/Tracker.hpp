// 从参考工程 shtech_auto_aim 的 predict/Tracker.hpp 移植。
// 保留：多模型自适应跟踪（装甲板模型 4×一维KF + 整车模型 11 维 IESEKF）、
//       基于转速的三态切换、状态机、换板检测、半径约束、熵权法板号匹配。
// 删除：debug_gui 参数面板、set_adjust/set_debug、可视化相关（与跟踪算法无关）。
#ifndef SHTECH_CORE_TRACKER_HPP_
#define SHTECH_CORE_TRACKER_HPP_

#include <Eigen/Dense>

#include <chrono>
#include <cmath>
#include <cfloat>
#include <vector>

#include "shtech_core/IESEKF_Double_Armor.hpp"
#include "shtech_core/Kalman.hpp"
#include "shtech_core/core_types.hpp"
#include "shtech_core/math_tools.hpp"

namespace predict
{

class Tracker
{
public:
  using TP = std::chrono::high_resolution_clock::time_point;

  // 一维 KF 类型：1 维观测 / 2 维状态（位置 + 速度）
  using filter_2d = mathutils::Kalman<1, 2>;
  using Matx1_2d = filter_2d::Matrix_x1d;
  using Matxx_2d = filter_2d::Matrix_xxd;
  using Matxz_2d = filter_2d::Matrix_xzd;
  using Matz1_2d = filter_2d::Matrix_z1d;
  using Matzx_2d = filter_2d::Matrix_zxd;
  using Matzz_2d = filter_2d::Matrix_zzd;

  // ==== 跟踪参数（参考工程默认值，未改） ====
  const double max_yaw_accept = 0.85;                  // 视野内可接受偏航角
  const double same_position_threshold = 0.2;          // 换板判定距离阈值 (m)
  const int detecting_counter_threshold = 4;           // 连续检出帧数 -> TRACKING
  const int temp_lost_counter_threshold = 30;          // 丢失帧数 -> IDLE
  const double yaw_speed_diverge_threshold = 3;        // rad/s
  const int yaw_speed_diverge_counter_threshold = 30;  // 帧

  const double armor_model_threshold = 0.7;    // rad/s，低于它只用装甲板模型
  const double vehicle_model_threshold = 2.7;  // rad/s，高于它只用整车模型
  const int least_rotate_count = 3;            // 连续换板几次才信任整车模型

  const double outpost_r = 0.33;
  const double outpost_yaw_speed = 3.14;
  const double outpost_fix_yaw_speed_threshold = 2.5;

private:
  // ==== 滤波器噪声参数（参考工程默认值，单位与含义见注释） ====
  int p_coord_mant = 1;
  int p_coord_exp = 2 + 10;
  int p_yaw_mant = 4;
  int p_yaw_exp = 2 + 10;
  int p_r_mant = 1;
  int p_r_exp = -5 + 10;

  // 观测噪声（球坐标 YPD + Yaw 物理模型）
  int azi_angle_deg_int = 36;  // 0.1 度 * 36 = 3.6 度
  int azi_angle_deg_frac = 0;
  int ele_angle_deg_int = 36;
  int ele_angle_deg_frac = 0;
  int dist_coeff_percent = 20;  // 20% 相对测距误差
  int tgt_yaw_deg_int = 200;    // 0.1 度 * 200 = 20 度
  int tgt_yaw_deg_frac = 0;

  int r_ycoord_mant = 3;
  int r_ycoord_exp = -4 + 10;
  int r_xcoord_mant = 3;
  int r_xcoord_exp = -4 + 10;
  int r_zcoord_mant = 3;
  int r_zcoord_exp = -4 + 10;
  int r_yaw_mant = 3;
  int r_yaw_exp = -3 + 10;

  int kf_yaw_mant = 15;
  int kf_yaw_exp = -1 + 10;
  int kf_y_mant = 5;
  int kf_y_exp = 0 + 10;
  int kf_x_mant = 5;
  int kf_x_exp = 0 + 10;
  int kf_z_mant = 5;
  int kf_z_exp = 0 + 10;

  double std_dev_azi_angle = (azi_angle_deg_int + azi_angle_deg_frac / 10.0) * 0.1 * (M_PI / 180.0);
  double std_dev_ele_angle = (ele_angle_deg_int + ele_angle_deg_frac / 10.0) * 0.1 * (M_PI / 180.0);
  double std_dev_dist_coeff = dist_coeff_percent / 100.0;
  double std_dev_tgt_yaw = (tgt_yaw_deg_int + tgt_yaw_deg_frac / 10.0) * 0.1 * (M_PI / 180.0);

  // 科学计数法转浮点（尾数 * 10^指数），参考工程原样
  inline float sci_to_float(int mant, int exp) const
  {
    return static_cast<float>(mant * std::pow(10.0f, static_cast<float>(exp)));
  }

  double p_yaw = sci_to_float(p_yaw_mant, p_yaw_exp - 10);
  double p_coord = sci_to_float(p_coord_mant, p_coord_exp - 10);
  double p_r = sci_to_float(p_r_mant, p_r_exp - 10);

  double r_xcoord = sci_to_float(r_xcoord_mant, r_xcoord_exp - 10);
  double r_ycoord = sci_to_float(r_ycoord_mant, r_ycoord_exp - 10);
  double r_zcoord = sci_to_float(r_zcoord_mant, r_zcoord_exp - 10);
  double r_yaw = sci_to_float(r_yaw_mant, r_yaw_exp - 10);
  double q_kf_yaw = sci_to_float(kf_yaw_mant, kf_yaw_exp - 10);
  double q_kf_y = sci_to_float(kf_y_mant, kf_y_exp - 10);
  double q_kf_x = sci_to_float(kf_x_mant, kf_x_exp - 10);
  double q_kf_z = sci_to_float(kf_z_mant, kf_z_exp - 10);

  TP last_tp;
  double dt = 0.0;

  Target target;

  mathutils::IESEKF_Double_Armor<4, 11> whole_state_ekf;
  int yaw_speed_diverge_counter = 0;

  filter_2d yaw_kf;
  filter_2d armor_x_kf;
  filter_2d armor_y_kf;
  filter_2d armor_z_kf;

  int detecting_counter = 0;
  int temp_lost_counter = 0;
  TP temp_lost_tp;
  int rotate_counter = 0;

  std::vector<Eigen::Vector4d> armor_xyza_list();

  void target_init();
  void armor_state_kf_init();
  void whole_state_ekf_init();

  void reset_yaw_kf();
  void reset_armor_x_kf();
  void reset_armor_y_kf();
  void reset_armor_z_kf();
  void reset_whole_state_ekf();

  void update_tracker_state(const int same_id_armor_count);
  void tracker_model_select();
  void radium_limit();
  bool check_ekf_divergence(const double attitude_yaw);

public:
  Tracker();

  TrackingState get_tracker_state() const;
  const Target & get_target() const;

  // 用新观测重新初始化（新目标 / 丢失后重捕）
  const Target & reset_target(const Eigen::Matrix<double, 4, 1> & measurement, TP & tp);

  // 强制打回 IDLE：下一帧由调用方用新量测 reset_target。
  // 断帧/手动重置时必须调用，否则新目标的量测会被喂进旧 EKF。
  void force_idle();

  Eigen::Vector3d h_armor_xyz(const Eigen::Matrix<double, 11, 1> & x, int id);

  int match_armor_id(const Eigen::Matrix<double, 4, 1> & measurement);

  // 核心一步：measurement = [y, x, z, yaw]（世界系）
  const Target & track(
    const Eigen::Matrix<double, 4, 1> & measurement,
    const Eigen::Matrix<double, 4, 1> & secondary_measurement,
    const int same_id_armor_count, const int tag_id, const TP & tp,
    const double attitude_yaw);

  // 供适配层读取/调整（参考工程里这些是滑条或硬编码）
  double get_dt() const { return dt; }
  void set_temp_lost_threshold(int frames) { temp_lost_forced_threshold_ = frames; }
  int get_temp_lost_threshold() const;

private:
  int temp_lost_forced_threshold_ = -1;  // <0 表示用参考工程默认值
};

}  // namespace predict

#endif  // SHTECH_CORE_TRACKER_HPP_
