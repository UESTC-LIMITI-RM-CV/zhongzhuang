// 从参考工程 shtech_auto_aim 的 mathutils/Kalman.hpp 逐字移植（只改了 include guard 和注释）。
// 命名空间保持 mathutils。
#ifndef SHTECH_CORE_KALMAN_HPP_
#define SHTECH_CORE_KALMAN_HPP_

#include <Eigen/Dense>

#include <functional>

namespace mathutils
{

// 线性卡尔曼滤波器：V_Z 观测维，V_X 状态维（1 观测 / 2 状态 = 位置+速度模型）
template <int V_Z = 1, int V_X = 2>
class Kalman
{
public:
  using Matrix_zzd = Eigen::Matrix<double, V_Z, V_Z>;
  using Matrix_xxd = Eigen::Matrix<double, V_X, V_X>;
  using Matrix_zxd = Eigen::Matrix<double, V_Z, V_X>;
  using Matrix_xzd = Eigen::Matrix<double, V_X, V_Z>;
  using Matrix_x1d = Eigen::Matrix<double, V_X, 1>;
  using Matrix_z1d = Eigen::Matrix<double, V_Z, 1>;

  using Func_zxd_z1d = std::function<Matrix_zxd(const Matrix_z1d &)>;
  using Func_xxd_x1d = std::function<Matrix_xxd(const Matrix_x1d &)>;
  using Func_zzd_z1d = std::function<Matrix_zzd(const Matrix_z1d &)>;

private:
  Func_xxd_x1d update_A;
  Matrix_xxd A;

  Func_zxd_z1d update_H;
  Matrix_zxd H;

  Func_xxd_x1d update_Q;
  Matrix_xxd Q;

  Func_zzd_z1d update_R;
  Matrix_zzd R;

  Matrix_xxd P_pri;
  Matrix_xxd P_post;
  Matrix_xzd K;

  Matrix_x1d X_pri;
  Matrix_x1d X_post;

public:
  Kalman() = default;

  Kalman(
    const Func_xxd_x1d & update_A_, const Func_zxd_z1d & update_H_,
    const Func_xxd_x1d & update_Q_, const Func_zzd_z1d & update_R_,
    const Matrix_xxd & P0, const Matrix_x1d & X0)
  : update_A(update_A_), update_H(update_H_), update_Q(update_Q_), update_R(update_R_),
    P_post(P0), X_post(X0)
  {
  }

  void reset(const Matrix_x1d & X0)
  {
    X_post = X0;
  }

  // 预测 + 校正
  Matrix_x1d update(const Matrix_z1d & Z)
  {
    Q = update_Q(X_post);
    R = update_R(Z);
    A = update_A(X_post);
    H = update_H(Z);

    X_pri = A * X_post;
    P_pri = A * P_post * A.transpose() + Q;

    K = P_pri * H.transpose() * (H * P_pri * H.transpose() + R).inverse();
    X_post = X_pri + K * (Z - H * X_pri);
    P_post = (Matrix_xxd::Identity() - K * H) * P_pri;

    return X_post;
  }
};

}  // namespace mathutils

#endif  // SHTECH_CORE_KALMAN_HPP_
