#include "lio/ESKF.h"

#include <stdexcept>

using namespace BASIC;

namespace weg_lio {
// 18 维误差状态顺序：[dtheta, dp, dv, dbg, dba, dg]，每项均为 3 维。
// 姿态采用右扰动 R_true = R * Exp(dtheta)，位置/速度/重力误差在参考系中表达。

/// [1] SEfB: P195：（7.37a） P203: (7.76a) (7.77a)  P220: Table 7-2
/// [2] VSLAM14: P71: (4.26)  P73: (4.32)
/// [3] Proportional Derivative (PD) Control on the Euclidean Group.  A_matrix
/// [1] = [2] <===> [3]

static inline M3d RightJacobianSO3(const V3& ang_vel, const scalar& dt) {
  const V3d w = ang_vel.template cast<double>();
  const double dt_d = static_cast<double>(dt);
  M3d Jr = M3d::Identity();
  if (!w.allFinite() || !std::isfinite(dt_d)) {
    return Jr;
  }
  const V3d phi = w * dt_d;
  const double theta = phi.norm();
  if (!std::isfinite(theta)) {
    return Jr;
  }
  M3d K;
  K << 0.0, -phi.z(), phi.y(), phi.z(), 0.0, -phi.x(), -phi.y(), phi.x(), 0.0;

  const M3d K2 = K * K;
  double A, B;
  // J_r(phi) = I - A * phi^ + B * phi^2
  // A = (1 - cos(theta)) / theta^2
  // B = (theta - sin(theta)) / theta^3
  if (theta < 1e-6) {  // Taylor expansion to avoid small angle numerical reduction
    const double theta2 = theta * theta;
    const double theta4 = theta2 * theta2;
    A = 0.5 - theta2 / 24.0 + theta4 / 720.0;
    B = 1.0 / 6.0 - theta2 / 120.0 + theta4 / 5040.0;
  } else {
    const double theta2 = theta * theta;
    const double theta3 = theta2 * theta;
    A = (1.0 - std::cos(theta)) / theta2;
    B = (theta - std::sin(theta)) / theta3;
  }
  Jr = M3d::Identity() - A * K + B * K2;
  return Jr;
}

/// left jacobian
M3d A_matrix(const V3& v) {
  M3d res;
  double squaredNorm = v[0] * v[0] + v[1] * v[1] + v[2] * v[2];
  double norm = std::sqrt(squaredNorm);
  if (norm < 1e-6) {
    res = M3d::Identity();
  } else {
    M3d K;
    K << 0.0, -v[2], v[1], v[2], 0.0, -v[0], -v[1], v[0], 0.0;
    res = M3d::Identity() + (1 - std::cos(norm)) / squaredNorm * K +
          (1 - std::sin(norm) / norm) / squaredNorm * K * K;
  }
  return res;
}

void ESKF::SetInitialConditions(Options options, const V3& init_bg, const V3& init_ba,
                                const float imu_scale, const V3& gravity,
                                std::optional<double> gravity_magnitude) {
  const double magnitude = gravity_magnitude.value_or(gravity.cast<double>().norm());
  if (!init_bg.allFinite() || !init_ba.allFinite() || !gravity.allFinite() ||
      gravity.norm() < 1e-6 || !std::isfinite(imu_scale) || imu_scale <= 0 ||
      !std::isfinite(magnitude) || magnitude <= 0)
    throw std::invalid_argument("Invalid ESKF initial state");
  BuildNoise(options);
  options_ = options;
  bg_ = init_bg;
  ba_ = init_ba;
  g_ = gravity;
  // Keep the configured double precision magnitude rather than deriving it
  // from the float state vector. Each filter owns this value independently.
  gravity_norm_ = magnitude;
  imu_scale_ = imu_scale;

  P_ = 1e-4 * M18::Identity();
  P_.template block<3, 3>(0, 0) = 0.1 * M_PI / 180.0 * M3::Identity();  // r
}

void ESKF::SetX(const SysState& x) {
  last_imu_time_ = x.timestamp;  // TODO: The timestamp update is not strictly consistent.
  current_time_ = last_imu_time_;
  R_ = x.R;
  p_ = x.p;
  v_ = x.v;
  bg_ = x.bg;
  ba_ = x.ba;
  fw_R_ = R_;
  fw_p_ = p_;
  fw_v_ = v_;
}

void ESKF::InitializePrediction(const SysState& state, const IMUData& last_imu) {
  // 同时初始化扫描滤波状态、IMU 高频外推状态及时间锚点，避免首帧出现虚假的大 dt。
  SetX(state);
  last_imu_ = last_imu;
  last_imu_time_ = last_imu.secs;
  current_time_ = state.timestamp;
  last_obs_time_ = current_obs_time_ = state.timestamp;
  forward_time_ = state.timestamp;
  forward_last_imu_ = last_imu;
  global_acc_ = R_.R_ * (imu_scale_ * last_imu.acc - ba_) + g_;
  body_omega_ = last_imu.gyr - bg_;
  dx_.setZero();
  prediction_enabled_ = true;
}

void ESKF::ChangeReferenceFrame(const SE3& transform, double position_variance,
                                double rotation_variance) {
  // 重定位接管：transform = T_W_S，表示同一物理状态从固定局部系 S 改写到地图系 W。
  // 这是坐标重表达，不是一次 Kalman 观测更新；传感器时间和机体系 IMU 零偏保持原值。
  const M3 A = transform.R_;
  if (!A.allFinite() || !transform.t_.allFinite() ||
      (A.transpose() * A - M3::Identity()).norm() > 1e-3 || std::abs(A.determinant() - 1) > 1e-3 ||
      !std::isfinite(position_variance) || position_variance < 0 ||
      !std::isfinite(rotation_variance) || rotation_variance < 0)
    throw std::invalid_argument("invalid ESKF reference transform or uncertainty");
  // 左乘参考系旋转 A 后，右姿态误差仍在原机体系表达，因此 dtheta 的块为 I。
  // dp、dv、dg 要乘 A；完整 J P J^T 会同时变换它们与其他状态的交叉协方差。
  M18 J = M18::Identity();
  J.block<3, 3>(3, 3) = A;
  J.block<3, 3>(6, 6) = A;
  J.block<3, 3>(15, 15) = A;
  P_ = (J * P_ * J.transpose()).eval();
  // 配准不确定性目前用人工设置的方差膨胀近似，尚非完整的配准协方差传播模型。
  P_.block<3, 3>(0, 0) += rotation_variance * M3::Identity();
  P_.block<3, 3>(3, 3) += position_variance * M3::Identity();
  P_ = ((P_ + P_.transpose()) * .5f).eval();
  R_ = SO3(A * R_.R_);
  p_ = A * p_ + transform.t_;
  v_ = A * v_;
  g_ = A * g_;
  global_acc_ = A * global_acc_;
  // 高频预测缓存也必须同步变换，否则下一条 IMU 输出会回到旧局部系。
  fw_R_ = SO3(A * fw_R_.R_);
  fw_p_ = A * fw_p_ + transform.t_;
  fw_v_ = A * fw_v_;
  dx_.setZero();
  // IMU samples/biases are body-frame quantities. All clocks remain unchanged.
}

void ESKF::BuildNoise(const Options& options) {
  if (options.num_iterations_ <= 0 || !std::isfinite(options.quit_eps_) || options.quit_eps_ < 0)
    throw std::invalid_argument("Invalid ESKF iteration options");
  for (double value :
       {options.gyro_var_, options.acce_var_, options.bias_gyro_var_, options.bias_acce_var_})
    if (!std::isfinite(value) || value < 0)
      throw std::invalid_argument("Invalid ESKF noise variance");
  double et = options.gyro_var_;
  double ev = options.acce_var_;
  double eg = options.bias_gyro_var_;
  double ea = options.bias_acce_var_;

  double et2 = et;  // * et;
  double ev2 = ev;  // * ev;
  double eg2 = eg;  // * eg;
  double ea2 = ea;  // * ea;

  // set Q
  Q_.diagonal() << et2, et2, et2,  // ng: r
      ev2, ev2, ev2,               // na: v  -> p
      eg2, eg2, eg2,               // nbg: bg -> w -> r
      ea2, ea2, ea2;               // nba: ba -> a -> v -> p
}

void ESKF::Update() {
  // 把误差增量注入名义状态：姿态右乘 Exp，欧氏分量直接相加，重力模长重新约束。
  R_ = R_ * SO3::Exp(dx_.template block<3, 1>(0, 0));
  p_ += dx_.template block<3, 1>(3, 0);
  v_ += dx_.template block<3, 1>(6, 0);

  bg_ += dx_.template block<3, 1>(9, 0);
  ba_ += dx_.template block<3, 1>(12, 0);

  g_ += dx_.template block<3, 1>(15, 0);
  g_ = gravity_norm_ * (g_.normalized());

  fw_R_ = R_;
  fw_p_ = p_;
  fw_v_ = v_;
  forward_time_ = current_obs_time_;
}

bool ESKF::Predict(const IMUData& imu, DynamicState& state_imu, DynamicState& state_robot,
                   const SE3& odom_from_robot) {
  // IMU 频率的独立外推分支：更新 fw_* 并输出高频位姿，不在这里传播扫描滤波协方差 P。
  // 每次 LiDAR 观测注入后，Update() 会用校正后的名义状态重新锚定该分支。
  if (!prediction_enabled_) {
    return false;
  }

  /// first time predict
  if (forward_time_ < 0) {
    forward_time_ = imu.secs;
    forward_last_imu_ = imu;
    return false;
  }

  double dt = imu.secs - forward_time_;

  if (dt < 0 || dt > 0.2) {
    return false;
  }
  // 加速度：中值、尺度、零偏
  V3 acc = 0.5 * (imu.acc + forward_last_imu_.acc);
  acc = imu_scale_ * acc;
  acc = acc - ba_;

  // 角速度：中值、尺度、零偏
  V3 gyr = 0.5 * (imu.gyr + forward_last_imu_.gyr) - bg_;

  // 前向传播积分
  V3 new_p = fw_p_ + fw_v_ * dt + 0.5 * (fw_R_.R() * acc) * dt * dt + 0.5 * g_ * dt * dt; // 位置
  V3 new_v = fw_v_ + fw_R_.R() * acc * dt + g_ * dt;                                      // 速度
  SO3 new_R = fw_R_ * SO3::Exp(gyr, dt);                                                  // 旋转

  // 名义设置
  fw_R_ = new_R;
  fw_v_ = new_v;
  fw_p_ = new_p;

  // imu 状态设置
  state_imu.time = imu.secs;
  state_imu.R = fw_R_.R_;
  state_imu.p = fw_p_;
  state_imu.v = fw_v_;
  state_imu.w = gyr;
  state_imu.a = acc;
  forward_time_ = imu.secs;
  forward_last_imu_ = imu;

  new_R.R_ = fw_R_.R_ * odom_from_robot.R_;
  new_p = fw_R_.R_ * (-odom_from_robot.R_ * odom_from_robot.t_) + fw_p_;
  state_robot.time = imu.secs;
  state_robot.R = new_R.R_;
  state_robot.p = new_p;
  // todo: v, w, a

  return true;
}

bool ESKF::Predict(const IMUData& imu) {
  // 扫描滤波分支同时传播名义状态和 P；积分区间裁剪到相邻 LiDAR 观测时刻之间。

  if (last_imu_time_ < 0) {
    last_imu_time_ = imu.secs;
    last_imu_ = imu;
    return false;
  }

  if (imu.secs <= last_obs_time_) {
    last_imu_time_ = imu.secs;
    last_imu_ = imu;
    return false;
  }

  current_time_ = imu.secs;

  double dt;
  if (last_imu_time_ < last_obs_time_) {
    dt = imu.secs - last_obs_time_;
  } else if (imu.secs > current_obs_time_) {
    dt = current_obs_time_ - last_imu_time_;
    current_time_ = current_obs_time_;
  } else {
    dt = imu.secs - last_imu_time_;
  }

  // 相邻 IMU 均值用于本段积分，先扣零偏；加速度转入参考系后再加重力。
  V3 acc = 0.5 * (imu.acc + last_imu_.acc);
  acc = imu_scale_ * acc;
  acc = acc - ba_;
  body_omega_ = 0.5 * (imu.gyr + last_imu_.gyr) - bg_;
  M3 Jr_dt = (dt * RightJacobianSO3(body_omega_, dt)).cast<scalar>();  // J_l(-phi) = J_r(phi)

  M3 R_m3 = R_.R_;
  M3 R_dt = R_m3 * dt;

  // Fx 矩阵
  F_X f_x = F_X::Identity();
  f_x.template block<3, 3>(0, 0) = SO3::Exp(-body_omega_, dt).R_;
  f_x.template block<3, 3>(0, 9) = -Jr_dt;
  f_x.template block<3, 3>(3, 6) = M3::Identity() * dt;
  f_x.template block<3, 3>(6, 0) = -R_m3 * SO3::hat(acc) * dt;
  f_x.template block<3, 3>(6, 12) = -R_dt;
  f_x.template block<3, 3>(6, 15) = M3::Identity() * dt;

  F_W f_w = F_W::Zero();
  f_w.template block<3, 3>(0, 0) = -Jr_dt;
  f_w.template block<3, 3>(6, 3) = -R_dt;                 // v -> na
  f_w.template block<3, 3>(9, 6) = M3::Identity() * dt;   // 陀螺零偏随机游走
  f_w.template block<3, 3>(12, 9) = M3::Identity() * dt;  // 加速度零偏随机游走

  // 离散误差传播：P_next = F_x P F_x^T + F_w Q F_w^T。
  // F_x 的姿态-零偏、速度-姿态/零偏/重力等块负责建立状态间相关性。
  P_ = f_x * P_ * f_x.transpose() + f_w * Q_ * f_w.transpose();

  global_acc_ = R_.R() * acc + g_;
  p_ = p_ + v_ * dt + 0.5 * global_acc_ * dt * dt;
  v_ = v_ + global_acc_ * dt;
  R_ = R_ * SO3::Exp(body_omega_, dt);

  last_imu_time_ = imu.secs;
  last_imu_ = imu;
  return true;
}

bool ESKF::UpdateObserve(ESKF::ObsFunc obs) {
  // 迭代误差状态更新：整帧共享同一个 IMU 传播先验，每轮只重线性化 LiDAR 观测。
  // 若把每轮结果当作新的独立观测先验，会重复计入同一帧信息并使 P 过度收缩。
  // Retain all time anchors and extrapolation caches if a callback or solve fails.
  const ESKF before_update = *this;
  // propagated state
  SO3 R_pred = R_;
  V3 p_pred = p_;
  V3 v_pred = v_;
  V3 bg_pred = bg_;
  V3 ba_pred = ba_;
  V3 g_pred = g_;

  M18 P_pred = P_;

  // 雅可比矩阵
  M6 HTVH;
  V6 HTVr;

  // 卡尔曼滤波参数
  M18 Pk = M18::Zero(); // 观测方程状态的协方差
  M18 Qk = M18::Zero(); // 观测方程噪声的协方差
  M18 K_x = M18::Zero();// 卡尔曼增益

  reuse_correspondences_ = false;

  for (int iter = 0; iter < options_.num_iterations_; ++iter) {
    if (iter > 2) {
      reuse_correspondences_ = true;
    }

    // 回调提供当前位姿处的点到面信息矩阵及负梯度，不在 ESKF 内部保存点云。
    try {
      // 利用回调函数计算梯度
      obs(GetKFState(), HTVH, HTVr);
    } catch (...) {
      *this = before_update;
      throw;
    }
    if (!HTVH.allFinite() || !HTVr.allFinite()) {
      *this = before_update;
      return false;
    }

    // 误差重置
    // 计算前向传播状态和观测更新状态的插值 -> 新的误差状态
    V18 dx_prior = V18::Zero();
    dx_prior.template block<3, 1>(0, 0) = (R_pred.inverse() * R_).log_vee();
    dx_prior.template block<3, 1>(3, 0) = p_ - p_pred;
    dx_prior.template block<3, 1>(6, 0) = v_ - v_pred;
    dx_prior.template block<3, 1>(9, 0) = bg_ - bg_pred;
    dx_prior.template block<3, 1>(12, 0) = ba_ - ba_pred;
    dx_prior.template block<3, 1>(15, 0) = g_ - g_pred;

    M18 G_prior = M18::Identity();

    // BCH 右扰动雅可比
    M3 J_prior = M3::Identity() - 0.5 * SO3::hat(dx_prior.template block<3, 1>(0, 0));

    // 误差重置的协方差更新矩阵
    G_prior.template block<3, 3>(0, 0) = J_prior;

    // 姿态迭代改变误差切空间，先把固定先验协方差搬到当前线性化点再求增量。
    Pk = G_prior * P_pred * G_prior.transpose();

    // 新的误差状态
    dx_prior = G_prior * dx_prior;

    // H^T R^{-1} H
    M18 HTRH = M18::Zero();
    HTRH.template block<6, 6>(0, 0) = HTVH;

    // information form
    // 信息形式融合：Qk = (Pk^-1 + H^T V^-1 H)^-1。
    // 测量虽只有位姿列，完整 18 维求解仍保留速度、零偏和重力的相关性。
    M18 A = Pk.inverse() + HTRH;
    Qk = A.inverse();
    if (!Qk.allFinite()) {
      *this = before_update;
      return false;
    }

    V18 b = V18::Zero();
    b.template head<6>() = HTVr;

    K_x = Qk * HTRH;

    // dx = K_h + (K_x - I) * dx_prior
    dx_ = Qk * b + (K_x - M18::Identity()) * dx_prior;

    if (!dx_.allFinite()) {
      *this = before_update;
      return false;
    }
    Update();
    if (!R_.R_.allFinite() || !p_.allFinite() || !v_.allFinite() || !bg_.allFinite() ||
        !ba_.allFinite() || !g_.allFinite()) {
      *this = before_update;
      return false;
    }

    if (dx_.lpNorm<Eigen::Infinity>() < options_.quit_eps_ && iter > 0) {
      break;
    }
  }

  P_ = Qk;

  // 名义姿态注入后将误差均值重置为零，同时变换 P 到新的右扰动切空间。
  M18 G_reset = M18::Identity();
  M3 J_reset = M3::Identity() - 0.5 * SO3::hat(dx_.template block<3, 1>(0, 0));

  G_reset.template block<3, 3>(0, 0) = J_reset;

  P_ = G_reset * P_ * G_reset.transpose();

  P_ = 0.5 * (P_ + P_.transpose());

  dx_.setZero();

  last_obs_time_ = current_obs_time_;
  return true;
}

}  // namespace weg_lio
