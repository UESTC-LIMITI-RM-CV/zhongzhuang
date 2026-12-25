// 误差状态无关的通用 EKF：把 F/Q/H/R 和 f/h 全部由调用方传入
// 结构与 sp_vision_25 的 tools::ExtendedKalmanFilter 一致，额外保留角度加减法钩子。
//
// 关键点：角度（yaw）在状态里是连续量，普通 a+b 会在 ±pi 处跳变，
// 所以构造时传入 x_add / x_minus，在每次加减后做 limitRad。
//
// 除普通 EKF 更新外，这里还提供一个可选的「迭代 EKF（IEKF）」更新：
//   x_{k+1} = x_prior + K * (z - h(x_k) + H(x_k) * (x_prior - x_k))
// 迭代若干次后在更好的线性化点上取 H，能减小强非线性（近距离、大角度）
// 时的线性化误差。max_iterations = 1 时与普通 EKF 完全等价。

#ifndef ARMOR_TRACKER__EXTENDED_KALMAN_FILTER_HPP_
#define ARMOR_TRACKER__EXTENDED_KALMAN_FILTER_HPP_

#include <Eigen/Dense>

#include <cmath>
#include <functional>
#include <utility>

namespace rm_auto_aim
{

class ExtendedKalmanFilter
{
public:
  using AddFunc = std::function<Eigen::VectorXd(const Eigen::VectorXd &, const Eigen::VectorXd &)>;
  using Func = std::function<Eigen::VectorXd(const Eigen::VectorXd &)>;
  using JacobianFunc = std::function<Eigen::MatrixXd(const Eigen::VectorXd &)>;

  Eigen::VectorXd x;
  Eigen::MatrixXd P;

  // NIS（归一化新息平方）统计，用于判定观测是否离群
  double last_nis = 0.0;
  int nis_failures = 0;
  int nis_total = 0;
  double nis_fail_ratio = 0.0;

  ExtendedKalmanFilter() = default;

  ExtendedKalmanFilter(
    const Eigen::VectorXd & x0, const Eigen::MatrixXd & P0, AddFunc x_add = nullptr,
    AddFunc x_minus = nullptr)
  : x(x0),
    P(P0),
    I_(Eigen::MatrixXd::Identity(x0.rows(), x0.rows())),
    x_add_(std::move(x_add)),
    x_minus_(std::move(x_minus))
  {
  }

  // 线性预测：x = F x, P = F P F' + Q
  Eigen::VectorXd predict(const Eigen::MatrixXd & F, const Eigen::MatrixXd & Q)
  {
    x = x_add_ ? x_add_(F * x, Eigen::VectorXd::Zero(x.rows())) : Eigen::VectorXd(F * x);
    P = F * P * F.transpose() + Q;
    return x;
  }

  // 非线性预测：x = f(x)，P 用给定的 F 近似传播
  Eigen::VectorXd predict(const Eigen::MatrixXd & F, const Eigen::MatrixXd & Q, const Func & f)
  {
    x = f(x);
    P = F * P * F.transpose() + Q;
    return x;
  }

  // 线性观测
  Eigen::VectorXd update(
    const Eigen::VectorXd & z, const Eigen::MatrixXd & H, const Eigen::MatrixXd & R)
  {
    return update(z, H, R, [](const Eigen::VectorXd & state) { return state; }, nullptr);
  }

  // 非线性观测：h(x) 计算预测观测，z_subtract 处理角度差
  Eigen::VectorXd update(
    const Eigen::VectorXd & z, const Eigen::MatrixXd & H, const Eigen::MatrixXd & R, const Func & h,
    AddFunc z_subtract = nullptr)
  {
    const Eigen::VectorXd z_pred = h ? h(x) : x;
    const Eigen::VectorXd nu = z_subtract ? z_subtract(z, z_pred) : (z - z_pred);

    const Eigen::MatrixXd S = H * P * H.transpose() + R;
    const Eigen::MatrixXd K = P * H.transpose() * S.inverse();

    const Eigen::VectorXd dx = K * nu;
    x = x_add_ ? x_add_(x, dx) : Eigen::VectorXd(x + dx);
    P = (I_ - K * H) * P;

    updateNis(nu, S);
    return x;
  }

  // 迭代 EKF（IEKF）：在更新阶段多次重新线性化观测方程。
  // H_func 返回在给定状态处的观测雅可比；max_iterations <= 1 时退化为普通 EKF。
  Eigen::VectorXd updateIterated(
    const Eigen::VectorXd & z, const JacobianFunc & H_func, const Eigen::MatrixXd & R,
    const Func & h, AddFunc z_subtract, int max_iterations, double stop_threshold)
  {
    if (max_iterations <= 1 || !H_func || !h) {
      Eigen::MatrixXd H0;
      if (H_func) {
        H0 = H_func(x);
      } else {
        H0 = Eigen::MatrixXd::Identity(x.rows(), x.rows());
      }
      return update(z, H0, R, h, z_subtract);
    }

    const Eigen::VectorXd x_prior = x;
    const Eigen::MatrixXd P_prior = P;
    Eigen::VectorXd x_cur = x_prior;
    Eigen::MatrixXd H_cur = H_func(x_cur);
    Eigen::MatrixXd K_cur = P_prior * H_cur.transpose() *
      (H_cur * P_prior * H_cur.transpose() + R).inverse();
    Eigen::VectorXd nu = z_subtract ? z_subtract(z, h(x_cur)) : (z - h(x_cur));

    for (int i = 0; i < max_iterations; ++i) {
      H_cur = H_func(x_cur);
      K_cur = P_prior * H_cur.transpose() *
        (H_cur * P_prior * H_cur.transpose() + R).inverse();

      nu = z_subtract ? z_subtract(z, h(x_cur)) : (z - h(x_cur));
      const Eigen::VectorXd dx_prior = subtractState(x_prior, x_cur);
      const Eigen::VectorXd dx = K_cur * (nu + H_cur * dx_prior);
      const Eigen::VectorXd x_next = addState(x_prior, dx);

      const double step = subtractState(x_next, x_cur).norm();
      x_cur = x_next;
      if (step < stop_threshold) {
        break;
      }
    }

    x = x_cur;
    P = (I_ - K_cur * H_cur) * P_prior;

    const Eigen::MatrixXd S = H_cur * P_prior * H_cur.transpose() + R;
    updateNis(nu, S);
    return x;
  }

private:
  void updateNis(const Eigen::VectorXd & nu, const Eigen::MatrixXd & S)
  {
    // NIS：nu' S^-1 nu，4 自由度卡方，0.99 分位约 13.28
    const Eigen::MatrixXd nis_mat = nu.transpose() * S.inverse() * nu;
    last_nis = nis_mat(0, 0);
    ++nis_total;
    if (last_nis > 13.28) {
      ++nis_failures;
    }
    nis_fail_ratio = static_cast<double>(nis_failures) / static_cast<double>(nis_total);
  }

  Eigen::VectorXd addState(const Eigen::VectorXd & a, const Eigen::VectorXd & b) const
  {
    return x_add_ ? x_add_(a, b) : Eigen::VectorXd(a + b);
  }

  Eigen::VectorXd subtractState(const Eigen::VectorXd & a, const Eigen::VectorXd & b) const
  {
    return x_minus_ ? x_minus_(a, b) : Eigen::VectorXd(a - b);
  }

  Eigen::MatrixXd I_;
  AddFunc x_add_;
  AddFunc x_minus_;
};

}  // namespace rm_auto_aim

#endif  // ARMOR_TRACKER__EXTENDED_KALMAN_FILTER_HPP_
