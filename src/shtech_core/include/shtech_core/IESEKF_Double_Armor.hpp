// 从参考工程 shtech_auto_aim 的 mathutils/IESEKF_Double_Armor.hpp 逐字移植
// （只改了 include guard 注释）。这是参考工程真正的核心滤波器：
// 迭代误差状态扩展卡尔曼滤波，5 次迭代 / 1e-4 收敛。
#ifndef SHTECH_CORE_IESEKF_DOUBLE_ARMOR_HPP_
#define SHTECH_CORE_IESEKF_DOUBLE_ARMOR_HPP_

#include <Eigen/Dense>

#include <cmath>
#include <functional>

namespace mathutils
{

template <int V_Z = 4, int V_X = 11>
class IESEKF_Double_Armor
{
public:
  using Matrix_zzd = Eigen::Matrix<double, V_Z, V_Z>;
  using Matrix_xxd = Eigen::Matrix<double, V_X, V_X>;
  using Matrix_zxd = Eigen::Matrix<double, V_Z, V_X>;
  using Matrix_xzd = Eigen::Matrix<double, V_X, V_Z>;
  using Matrix_x1d = Eigen::Matrix<double, V_X, 1>;
  using Matrix_z1d = Eigen::Matrix<double, V_Z, 1>;

  using Func_x1d_x1d = std::function<Matrix_x1d(const Matrix_x1d &)>;
  using Func_z1d_x1d_id = std::function<Matrix_z1d(const Matrix_x1d &, const int)>;
  using Func_zxd_x1d_id = std::function<Matrix_zxd(const Matrix_x1d &, const int)>;
  using Func_xxd_x1d = std::function<Matrix_xxd(const Matrix_x1d &)>;
  using Func_zzd_z1d = std::function<Matrix_zzd(const Matrix_z1d &)>;
  using Add_func = std::function<Matrix_x1d(const Matrix_x1d &, const Matrix_x1d &)>;
  using Minus_func = std::function<Matrix_x1d(const Matrix_x1d &, const Matrix_x1d &)>;

private:
  Func_x1d_x1d f;
  Func_z1d_x1d_id h;
  Func_xxd_x1d calculate_F;
  Func_zxd_x1d_id calculate_H;
  Func_xxd_x1d update_Q;
  Func_zzd_z1d update_R;
  Add_func x_add;
  Minus_func x_minus;

  Matrix_xxd F;
  Matrix_zxd H;
  Matrix_xxd Q;
  Matrix_zzd R;
  Matrix_xxd P_pri;
  Matrix_xxd P_post;
  Matrix_xzd K;
  Matrix_x1d X_pri;
  Matrix_x1d X_post;

  int max_iter;
  double stop_threshold;

public:
  IESEKF_Double_Armor() = default;

  IESEKF_Double_Armor(
    const Func_x1d_x1d & f_, const Func_z1d_x1d_id & h_,
    const Func_xxd_x1d & cal_F_, const Func_zxd_x1d_id cal_H_,
    const Func_xxd_x1d & update_Q_, const Func_zzd_z1d & update_R_,
    const Matrix_xxd & P0, const Matrix_x1d & X0,
    const Add_func & x_add_, const Minus_func & x_minus_,
    int max_iter_ = 5, double stop_threshold_ = 1e-4)
  : f(f_), h(h_), calculate_F(cal_F_), calculate_H(cal_H_), update_Q(update_Q_),
    update_R(update_R_), P_post(P0), X_post(X0),
    x_add(x_add_), x_minus(x_minus_),
    max_iter(max_iter_), stop_threshold(stop_threshold_)
  {
  }

  void reset(const Matrix_x1d & X0)
  {
    X_post = X0;
  }

  void reset(
    const Func_x1d_x1d & f_, const Func_z1d_x1d_id & h_,
    const Func_xxd_x1d & cal_F_, const Func_zxd_x1d_id cal_H_,
    const Func_xxd_x1d & update_Q_, const Func_zzd_z1d & update_R_,
    const Matrix_xxd & P0, const Matrix_x1d & X0,
    const Add_func & x_add_, const Minus_func & x_minus_)
  {
    f = f_;
    h = h_;
    calculate_F = cal_F_;
    calculate_H = cal_H_;
    update_Q = update_Q_;
    update_R = update_R_;
    P_post = P0;
    X_post = X0;
    x_add = x_add_;
    x_minus = x_minus_;
  }

  Func_zzd_z1d get_update_R() { return update_R; }
  Func_z1d_x1d_id get_h() { return h; }
  Func_zxd_x1d_id get_calculate_H() { return calculate_H; }

  Matrix_x1d predict()
  {
    F = calculate_F(X_post);
    Q = update_Q(X_post);
    X_pri = f(X_post);
    P_pri = F * P_post * F.transpose() + Q;
    X_post = X_pri;
    P_post = P_pri;
    return X_pri;
  }

  // 迭代更新：在多个线性化点上重新计算 H，逼近最优后验
  Matrix_x1d update(const Matrix_z1d & Z, const int id)
  {
    R = update_R(Z);

    Matrix_x1d X_cur = X_pri;

    for (int i = 0; i < max_iter; ++i) {
      H = calculate_H(X_cur, id);
      Matrix_zzd S = H * P_pri * H.transpose() + R;
      K = P_pri * H.transpose() * S.inverse();

      Matrix_z1d innovation = Z - h(X_cur, id);
      Matrix_x1d dx_pri = x_minus(X_pri, X_cur);
      Matrix_x1d dx = K * (innovation + H * dx_pri);
      Matrix_x1d X_next = x_add(X_pri, dx);

      Matrix_x1d diff = x_minus(X_next, X_cur);
      if (diff.norm() < stop_threshold) {
        X_cur = X_next;
        break;
      }
      X_cur = X_next;
    }

    X_post = X_cur;
    P_post = (Matrix_xxd::Identity() - K * H) * P_pri;

    return X_post;
  }

  Matrix_xxd get_P() const { return P_post; }
  Matrix_x1d get_X() const { return X_post; }

  void set_iteration_params(int max_iter_, double stop_threshold_)
  {
    max_iter = max_iter_;
    stop_threshold = stop_threshold_;
  }
};

}  // namespace mathutils

#endif  // SHTECH_CORE_IESEKF_DOUBLE_ARMOR_HPP_
