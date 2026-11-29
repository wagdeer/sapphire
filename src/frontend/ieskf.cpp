#include <sapphire/frontend/ieskf.hpp>
#include <sapphire/common/utils.hpp>

namespace sapphire {

Eigen::Matrix3f FilterRotation::hat(const Eigen::Vector3f &v) {
  Eigen::Matrix3f m;
  m << 0.0, -v[2], v[1], v[2], 0.0, -v[0], -v[1], v[0], 0.0;
  return m;
}

Eigen::Vector3f FilterRotation::vee(const Eigen::Matrix3f &w_hat) {
  Eigen::Vector3f w;
  w << -w_hat(1, 2), w_hat(0, 2), -w_hat(0, 1);
  return w;
}

FilterRotation FilterRotation::Exp(const Eigen::Vector3f &ang) {
  float norm = ang.norm();
  Eigen::Matrix3f I = Eigen::Matrix3f::Identity();
  if (norm > 1e-10) {
    Eigen::Vector3f r_ang = ang / norm;
    Eigen::Matrix3f K;
    K = hat(r_ang);
    return FilterRotation(I + std::sin(norm) * K + (1.0 - std::cos(norm)) * K * K);
  } else {
    return FilterRotation(I);
  }
}

FilterRotation FilterRotation::Exp(const Eigen::Vector3f &ang_vel, const float &dt) {
  float ang_vel_norm = ang_vel.norm();
  Eigen::Matrix3f I = Eigen::Matrix3f::Identity();
  if (ang_vel_norm > 1e-12) {
    Eigen::Vector3f r_axis = ang_vel / ang_vel_norm;
    Eigen::Matrix3f K;
    K = hat(r_axis);
    float r_ang = ang_vel_norm * dt;
    return FilterRotation(I + std::sin(r_ang) * K + (1.0 - std::cos(r_ang)) * K * K);
  } else {
    return FilterRotation(I);
  }
}

Eigen::Matrix3f FilterRotation::log(double *ro) const noexcept {
  const Eigen::Matrix3d R_double = R_.cast<double>();

  Eigen::Quaterniond q(R_double);
  q.normalize();

  if (q.w() < 0.0) {
    q.coeffs() *= -1.0;
  }

  const Eigen::Vector3d vector_part(q.x(), q.y(), q.z());

  const double sin_half_theta = vector_part.norm();

  Eigen::Vector3d rotation_vector;
  double theta = 0.0;

  if (sin_half_theta < 1e-12) {
    rotation_vector = 2.0 * vector_part;
    theta = rotation_vector.norm();
  } else {
    theta = 2.0 * std::atan2(sin_half_theta, q.w());

    rotation_vector = theta / sin_half_theta * vector_part;
  }

  if (ro != nullptr) {
    *ro = theta;
  }

  return FilterRotation::hat(rotation_vector.cast<float>());
}

Eigen::Vector3f FilterRotation::log_vee() const noexcept {
  Eigen::Matrix3f w_hat = this->log();
  return vee(w_hat);
}

FilterRotation FilterRotation::inverse(void) const noexcept { return FilterRotation(R_.transpose()); }

FilterPose::FilterPose(const Eigen::Matrix4f &T) : T_(T) {
  R_ = T_.topLeftCorner<3, 3>();
  t_ = T_.topRightCorner<3, 1>();
}

FilterPose::FilterPose(const Eigen::Matrix3f &R, const Eigen::Vector3f &t) : T_(Eigen::Matrix4f::Identity()) {
  T_.block<3, 3>(0, 0) = R;
  T_.block<3, 1>(0, 3) = t;
  R_ = R;
  t_ = t;
}

FilterPose FilterPose::operator*(const FilterPose &rhs) const noexcept {
  Eigen::Matrix4f res = T_ * rhs.T_;
  return FilterPose(res);
}

Eigen::Vector3f FilterPose::operator*(const Eigen::Vector3f &point) const noexcept { return R_ * point + t_; }

/// [1] SEfB: P195：（7.37a） P203: (7.76a) (7.77a)  P220: Table 7-2
/// [2] VSLAM14: P71: (4.26)  P73: (4.32)
/// [1] = [2] <===> [3]

static inline Eigen::Matrix3d RightJacobianSO3(const Eigen::Vector3f& ang_vel, const float& dt) {
  const Eigen::Vector3d w = ang_vel.template cast<double>();
  const double dt_d = static_cast<double>(dt);
  Eigen::Matrix3d Jr = Eigen::Matrix3d::Identity();
  if (!w.allFinite() || !std::isfinite(dt_d)) {
    return Jr;
  }
  const Eigen::Vector3d phi = w * dt_d;
  const double theta = phi.norm();
  if (!std::isfinite(theta)) {
    return Jr;
  }
  Eigen::Matrix3d K;
  K << 0.0, -phi.z(), phi.y(), phi.z(), 0.0, -phi.x(), -phi.y(), phi.x(), 0.0;

  const Eigen::Matrix3d K2 = K * K;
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
  Jr = Eigen::Matrix3d::Identity() - A * K + B * K2;
  return Jr;
}

void iEskf::SetInitialConditions(Options options, const Eigen::Vector3f& init_bg, const Eigen::Vector3f& init_ba, const float imu_scale,
                                 const Eigen::Vector3f& gravity) {
  BuildNoise(options);
  options_ = options;
  bg_ = init_bg;
  ba_ = init_ba;
  g_ = gravity;
  gravity_magnitude_ = std::abs(double(gravity.z()));
  imu_scale_ = imu_scale;

  P_ = 1e-4 * Eigen::Matrix<float, 18, 18>::Identity();
  P_.template block<3, 3>(0, 0) = 0.1 * M_PI / 180.0 * Eigen::Matrix3f::Identity();  // r
}

void iEskf::SetX(const SysState& x) {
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

void iEskf::BuildNoise(const Options& options) {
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

void iEskf::Update() {
  R_ = R_ * FilterRotation::Exp(dx_.template block<3, 1>(0, 0));
  p_ += dx_.template block<3, 1>(3, 0);
  v_ += dx_.template block<3, 1>(6, 0);

  bg_ += dx_.template block<3, 1>(9, 0);
  ba_ += dx_.template block<3, 1>(12, 0);

  g_ += dx_.template block<3, 1>(15, 0);
  g_ = gravity_magnitude_ * (g_.normalized());

  fw_R_ = R_;
  fw_p_ = p_;
  fw_v_ = v_;
  forward_time_ = current_obs_time_;
}

void iEskf::StartTracking(const FilterImuSample& boundary) {
  // The last rigid bootstrap scan sets the initial tracking timestamp.
  current_time_ = last_imu_time_ = last_obs_time_ = current_obs_time_ = boundary.secs;
  last_imu_ = boundary;
  init_ = true;
}

bool iEskf::PredictTip(const FilterImuSample& imu, DynamicState& state_imu) {
  if (!init_) {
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

  Eigen::Vector3f acc = 0.5 * (imu.acc + forward_last_imu_.acc);
  acc = imu_scale_ * acc;
  acc = acc - ba_;

  Eigen::Vector3f gyr = 0.5 * (imu.gyr + forward_last_imu_.gyr) - bg_;
  Eigen::Vector3f new_p = fw_p_ + fw_v_ * dt + 0.5 * (fw_R_.R() * acc) * dt * dt + 0.5 * g_ * dt * dt;
  Eigen::Vector3f new_v = fw_v_ + fw_R_.R() * acc * dt + g_ * dt;
  FilterRotation new_R = fw_R_ * FilterRotation::Exp(gyr, dt);

  fw_R_ = new_R;
  fw_v_ = new_v;
  fw_p_ = new_p;

  state_imu.time = imu.secs;
  state_imu.R = fw_R_.R_;
  state_imu.p = fw_p_;
  state_imu.v = fw_v_;
  state_imu.w = gyr;
  state_imu.a = acc;
  forward_time_ = imu.secs;
  forward_last_imu_ = imu;

  return true;
}

bool iEskf::Predict(const FilterImuSample& imu) {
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

  Eigen::Vector3f acc = 0.5 * (imu.acc + last_imu_.acc);
  acc = imu_scale_ * acc;
  acc = acc - ba_;
  body_omega_ = 0.5 * (imu.gyr + last_imu_.gyr) - bg_;
  Eigen::Matrix3f Jr_dt = (dt * RightJacobianSO3(body_omega_, dt)).cast<float>();  // J_l(-phi) = J_r(phi)

  Eigen::Matrix3f R_m3 = R_.R_;
  Eigen::Matrix3f R_dt = R_m3 * dt;

  // Error-state transition. Rows and columns follow dx_.
  Eigen::Matrix<float, 18, 18> f_x = Eigen::Matrix<float, 18, 18>::Identity();
  f_x.template block<3, 3>(0, 0) = FilterRotation::Exp(-body_omega_, dt).R_;
  f_x.template block<3, 3>(0, 9) = -Jr_dt;
  f_x.template block<3, 3>(3, 6) = Eigen::Matrix3f::Identity() * dt;
  f_x.template block<3, 3>(6, 0) = -R_m3 * FilterRotation::hat(acc) * dt;
  f_x.template block<3, 3>(6, 12) = -R_dt;
  f_x.template block<3, 3>(6, 15) = Eigen::Matrix3f::Identity() * dt;

  // Noise Jacobian. Columns follow Q_: gyro, accelerometer, gyro-bias walk, accelerometer-bias walk.
  Eigen::Matrix<float, 18, 12> f_w = Eigen::Matrix<float, 18, 12>::Zero();
  f_w.template block<3, 3>(0, 0) = -Jr_dt;
  f_w.template block<3, 3>(6, 3) = -R_dt;                 // v -> na
  f_w.template block<3, 3>(9, 6) = Eigen::Matrix3f::Identity() * dt;   // ba
  f_w.template block<3, 3>(12, 9) = Eigen::Matrix3f::Identity() * dt;  // bg

  P_ = f_x * P_ * f_x.transpose() + f_w * Q_ * f_w.transpose();

  global_acc_ = R_.R() * acc + g_;
  p_ = p_ + v_ * dt + 0.5 * global_acc_ * dt * dt;
  v_ = v_ + global_acc_ * dt;
  R_ = R_ * FilterRotation::Exp(body_omega_, dt);

  last_imu_time_ = imu.secs;
  last_imu_ = imu;
  return true;
}

const int STATE_DIM = 18;
bool iEskf::UpdateObserve(iEskf::ObsFunc obs) {
  // propagated state
  FilterRotation R_pred = R_;
  Eigen::Vector3f p_pred = p_;
  Eigen::Vector3f v_pred = v_;
  Eigen::Vector3f bg_pred = bg_;
  Eigen::Vector3f ba_pred = ba_;
  Eigen::Vector3f g_pred = g_;

  Eigen::Matrix<float, 18, 18> P_pred = P_;

  // Pose-block information H^T V^{-1} H and residual H^T V^{-1} r. Rotation, then position.
  Eigen::Matrix<float, 6, 6> HTVH;
  Eigen::Matrix<float, 6, 1> HTVr;

  Eigen::Matrix<float, 18, 18> Pk = Eigen::Matrix<float, 18, 18>::Zero();
  Eigen::Matrix<float, 18, 18> Qk = Eigen::Matrix<float, 18, 18>::Zero();
  Eigen::Matrix<float, 18, 18> K_x = Eigen::Matrix<float, 18, 18>::Zero();

  need_converge_ = false;

  for (int iter = 0; iter < options_.num_iterations_; ++iter) {
    if (iter > 2) {
      need_converge_ = true;
    }

    obs(GetKFState(), HTVH, HTVr);

    Eigen::Matrix<float, 18, 1> dx_prior = Eigen::Matrix<float, 18, 1>::Zero();
    dx_prior.template block<3, 1>(0, 0) = (R_pred.inverse() * R_).log_vee();
    dx_prior.template block<3, 1>(3, 0) = p_ - p_pred;
    dx_prior.template block<3, 1>(6, 0) = v_ - v_pred;
    dx_prior.template block<3, 1>(9, 0) = bg_ - bg_pred;
    dx_prior.template block<3, 1>(12, 0) = ba_ - ba_pred;
    dx_prior.template block<3, 1>(15, 0) = g_ - g_pred;

    Eigen::Matrix<float, 18, 18> G_prior = Eigen::Matrix<float, 18, 18>::Identity();

    Eigen::Matrix3f J_prior = Eigen::Matrix3f::Identity() - 0.5 * FilterRotation::hat(dx_prior.template block<3, 1>(0, 0));

    G_prior.template block<3, 3>(0, 0) = J_prior;

    Pk = G_prior * P_pred * G_prior.transpose();

    dx_prior = G_prior * dx_prior;

    // H^T R^{-1} H
    Eigen::Matrix<float, 18, 18> HTRH = Eigen::Matrix<float, 18, 18>::Zero();
    HTRH.template block<6, 6>(0, 0) = HTVH;

    // information form
    Eigen::Matrix<float, 18, 18> A = Pk.inverse() + HTRH;
    Qk = A.inverse();

    Eigen::Matrix<float, 18, 1> b = Eigen::Matrix<float, 18, 1>::Zero();
    b.template head<6>() = HTVr;

    K_x = Qk * HTRH;

    // dx = K_h + (K_x - I) * dx_prior
    dx_ = Qk * b + (K_x - Eigen::Matrix<float, 18, 18>::Identity()) * dx_prior;

    Update();

    if (dx_.lpNorm<Eigen::Infinity>() < options_.quit_eps_ && iter > 0) {
      break;
    }
  }

  P_ = Qk;

  Eigen::Matrix<float, 18, 18> G_reset = Eigen::Matrix<float, 18, 18>::Identity();
  Eigen::Matrix3f J_reset = Eigen::Matrix3f::Identity() - 0.5 * FilterRotation::hat(dx_.template block<3, 1>(0, 0));

  G_reset.template block<3, 3>(0, 0) = J_reset;

  P_ = G_reset * P_ * G_reset.transpose();

  // Read both triangles before writing either one.
  P_ = (0.5 * (P_ + P_.transpose())).eval();

  dx_.setZero();

  last_obs_time_ = current_obs_time_;
  return true;
}

}  // namespace sapphire
