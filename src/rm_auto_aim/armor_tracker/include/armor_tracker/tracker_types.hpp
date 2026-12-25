// 跟踪算法层的数据结构：不依赖任何 ROS 消息类型
// 节点负责把 auto_aim_interfaces::msg::Armors 转成 std::vector<ArmorData> 再调算法。

#ifndef ARMOR_TRACKER__TRACKER_TYPES_HPP_
#define ARMOR_TRACKER__TRACKER_TYPES_HPP_

#include <Eigen/Dense>

#include <string>

namespace rm_auto_aim
{

// 一块装甲板的观测值（世界系）
struct ArmorData
{
  Eigen::Vector3d xyz{0.0, 0.0, 0.0};  // 位置（米）
  double yaw = 0.0;                    // 朝向（弧度），即装甲板法向
  double distance_to_center = 0.0;     // 到画面中心的像素距离，仅用于初始化选板
  std::string number;                  // "1"~"5" / "sentry" / "outpost" / "base"
  std::string type;                    // "small" / "large"
};

// Tracker 的全部可调参数。
// 节点从 ROS 参数读出来填这个结构体，算法层不接触 ROS 参数接口。
struct TrackerConfig
{
  // ---- 匹配与状态机 ----
  double max_match_distance = 0.25;      // 匹配位置残差上限 m
  double max_match_yaw_diff = 1.2;       // 匹配 yaw 残差上限 rad
  double max_linear_speed = 8.0;         // 线速度上限 m/s
  double max_yaw_speed = 37.7;           // 角速度上限 rad/s（12*pi）
  double min_radius = 0.12;              // 旋转半径下限 m
  double max_radius = 0.40;              // 旋转半径上限 m
  int fixed_armors_num = 0;              // 0=自动先验，1/2/3/4=强制
  int tracking_thres = 3;                // DETECTING -> TRACKING 的连续匹配帧数

  // ---- 双模型（装甲板模型 / 整车模型）----
  // 注意：要完全回到"改动前"的纯整车 EKF 行为，需要同时设置
  //   enable_dual_model = false
  //   use_physical_measurement_noise = false
  //   iekf_iterations = 1
  bool enable_dual_model = true;               // 双模型总开关
  double armor_model_threshold = 0.7;          // rad/s，低于它只用装甲板模型
  double vehicle_model_threshold = 2.7;        // rad/s，高于它只用整车模型
  double armor_jump_threshold = 0.25;          // m，一阶预测残差超过它判为换板
  double armor_jump_yaw_threshold = 0.6;       // rad，换板时 yaw 至少差这么多（约 34°）
  // 装甲板模型匹配时的位置门限。必须比 armor_jump_threshold 大：
  // 换板时新板和旧板相距 0.3~0.4 m、yaw 差 90°，这里要照常接受观测，
  // 再由 armor_jump_threshold 判成换板，否则换板会被误判成丢目标。
  double armor_model_match_distance = 2.0;

  // ---- 装甲板模型噪声 ----
  // 注意：这里的 q 是「装甲板模型自己」的过程噪声，和整车 EKF 的 p_coord=100 不是一个量级。
  // 参考 shtech_auto_aim：位置 q=5、yaw q=1.5、观测方差 3e-4 / 3e-3。
  double armor_model_q_position = 5.0;         // 位置轴过程噪声（加速度方差）
  double armor_model_q_yaw = 1.5;              // yaw 轴过程噪声
  double armor_model_r_position = 3e-4;        // 位置观测噪声方差 m^2
  double armor_model_r_yaw = 3e-3;             // yaw 观测噪声方差 rad^2

  // ---- 整车 EKF 量测噪声（极坐标物理模型）----
  bool use_physical_measurement_noise = true;  // true=用下面的物理量测噪声，false=旧的经验常数
  double azimuth_std_deg = 3.6;                // 方位角标准差（度）
  double elevation_std_deg = 3.6;              // 俯仰角标准差（度）
  double distance_std_ratio = 0.20;            // 测距相对误差（1 sigma / 距离）
  double target_yaw_std_deg = 20.0;            // 装甲板朝向标准差（度）

  // ---- IEKF ----
  int iekf_iterations = 1;                     // 1 = 普通 EKF；3~5 = 迭代 EKF
  double iekf_stop_threshold = 1e-4;           // 状态修正量收敛阈值

  // ---- 初始化 ----
  double init_radius = 0.20;                   // 目标初始化时的假定旋转半径 m
};

}  // namespace rm_auto_aim

#endif  // ARMOR_TRACKER__TRACKER_TYPES_HPP_
