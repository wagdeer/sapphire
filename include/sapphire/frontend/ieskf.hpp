#pragma once

#include <Eigen/Dense>
#include <functional>
#include <memory>
#include <sapphire/common/types.hpp>
#include <sapphire/common/utils.hpp>

namespace sapphire {

struct FilterRotation {
  FilterRotation() = default;
  FilterRotation(const Eigen::Matrix3f& rotation) : R_(rotation) {}

  static Eigen::Matrix3f hat(const Eigen::Vector3f& vector);
  static Eigen::Vector3f vee(const Eigen::Matrix3f& matrix);
  static FilterRotation Exp(const Eigen::Vector3f& rotation);
  static FilterRotation Exp(const Eigen::Vector3f& rate, const float& dt);
  Eigen::Matrix3f log(double* angle = nullptr) const noexcept;
  Eigen::Vector3f log_vee() const noexcept;
  FilterRotation inverse() const noexcept;
  Eigen::Matrix3f R() const { return R_; }
  FilterRotation operator*(const FilterRotation& rhs) const { return Eigen::Matrix3f(R_ * rhs.R_); }

  Eigen::Matrix3f R_ = Eigen::Matrix3f::Identity();
};

struct FilterPose {
  FilterPose() = default;
  explicit FilterPose(const Eigen::Matrix4f& transform);
  FilterPose(const Eigen::Matrix3f& rotation, const Eigen::Vector3f& position);
  FilterPose(const FilterRotation& rotation, const Eigen::Vector3f& position) : FilterPose(rotation.R_, position) {}
  FilterPose operator*(const FilterPose& rhs) const noexcept;
  Eigen::Vector3f operator*(const Eigen::Vector3f& point) const noexcept;

  Eigen::Matrix4f T_ = Eigen::Matrix4f::Identity();
  Eigen::Matrix3f R_ = Eigen::Matrix3f::Identity();
  Eigen::Vector3f t_ = Eigen::Vector3f::Zero();
};

struct SysState {
  SysState() = default;

  explicit SysState(double time, const FilterRotation& R = FilterRotation(), const Eigen::Vector3f& t = Eigen::Vector3f::Zero(),
                    const Eigen::Vector3f& v = Eigen::Vector3f::Zero(), const Eigen::Vector3f& bg = Eigen::Vector3f::Zero(),
                    const Eigen::Vector3f& ba = Eigen::Vector3f::Zero())
      : timestamp(time), R(R), p(t), v(v), bg(bg), ba(ba) {}

  double timestamp = 0;
  FilterRotation R;
  Eigen::Vector3f p = Eigen::Vector3f::Zero();
  Eigen::Vector3f v = Eigen::Vector3f::Zero();
  Eigen::Vector3f bg = Eigen::Vector3f::Zero();
  Eigen::Vector3f ba = Eigen::Vector3f::Zero();
};

struct NavState {
  NavState() = default;
  explicit NavState(double time, const FilterRotation& R = FilterRotation(), const Eigen::Vector3f& t = Eigen::Vector3f::Zero(),
                    const Eigen::Vector3f& v = Eigen::Vector3f::Zero())
      : timestamp(time), R(R), p(t), v(v) {}

  double timestamp = 0;
  FilterRotation R;
  Eigen::Vector3f p = Eigen::Vector3f::Zero();
  Eigen::Vector3f v = Eigen::Vector3f::Zero();
};

struct DynamicState {
  DynamicState() = default;
  explicit DynamicState(double __time, const Eigen::Matrix3f& __R, const Eigen::Vector3f& __p, const Eigen::Vector3f& __v,
                        const Eigen::Vector3f& __w, const Eigen::Vector3f& __a)
      : time(__time), R(__R), p(__p), v(__v), w(__w), a(__a) {}

  double time = 0;
  Eigen::Matrix3f R = Eigen::Matrix3f::Identity();
  Eigen::Vector3f p = Eigen::Vector3f::Zero();
  Eigen::Vector3f v = Eigen::Vector3f::Zero();
  Eigen::Vector3f w = Eigen::Vector3f::Zero();
  Eigen::Vector3f a = Eigen::Vector3f::Zero();
};

struct FilterImuSample {
  double secs = 0.0;
  Eigen::Vector3f acc = Eigen::Vector3f::Zero();
  Eigen::Vector3f gyr = Eigen::Vector3f::Zero();
  EIGEN_MAKE_ALIGNED_OPERATOR_NEW
};

class iEskf {
 public:
  using Ptr = std::shared_ptr<iEskf>;

  struct Options {
    Options() {}
    int num_iterations_ = 3;
    double quit_eps_ = 1e-6;

    double gyro_var_ = 1e-5;
    double acce_var_ = 1e-2;
    double bias_gyro_var_ = 1e-6;
    double bias_acce_var_ = 1e-4;
  };

  struct KFState {
    bool need_converge = true;
    FilterPose pose;
  };

  iEskf(Options option = Options()) : options_(option) { BuildNoise(option); }

  iEskf(Options options, const Eigen::Vector3f& init_bg, const Eigen::Vector3f& init_ba,
        const Eigen::Vector3f& gravity = Eigen::Vector3f(0, 0, -9.8))
      : options_(options) {
    BuildNoise(options);
    bg_ = init_bg;
    ba_ = init_ba;
    g_ = gravity;
  }

  void SetInitialConditions(Options options, const Eigen::Vector3f& init_bg, const Eigen::Vector3f& init_ba, const float imu_scale = 1.0,
                            const Eigen::Vector3f& gravity = Eigen::Vector3f(0, 0, -9.8));

  bool Predict(const FilterImuSample& imu);

  // Pose observation in information form. HT_Vinv_H is H^T V^{-1} H and HT_Vinv_r is H^T V^{-1} r.
  // The six columns are body rotation, then world position: the leading block of the error state.
  using ObsFunc = std::function<void(const KFState& kf_state, Eigen::Matrix<float, 6, 6>& HT_Vinv_H, Eigen::Matrix<float, 6, 1>& HT_Vinv_r)>;
  bool UpdateObserve(ObsFunc obs);

  double GetTime() const { return current_time_; }

  SysState GetSysState() const { return SysState(current_time_, R_, p_, v_, bg_, ba_); }

  NavState GetNavState() const { return NavState(current_time_, R_, p_, v_); }

  DynamicState GetDynamicState() const { return DynamicState(current_time_, R_.R_, p_, v_, body_omega_, global_acc_); }

  KFState GetKFState() const { return KFState{need_converge_, GetSE3()}; }

  // Error-state covariance. Order matches dx_.
  Eigen::Matrix<float, 18, 18> GetCov() const { return P_; }

  FilterPose GetSE3() const { return FilterPose(R_, p_); }

  void SetObsTime(const double obs_time) { current_obs_time_ = obs_time; }
  void SetLastObsTime(const double obs_time) { last_obs_time_ = obs_time; }

  void SetX(const SysState& x);

  void SetCov(const Eigen::Matrix<float, 18, 18>& cov) { P_ = cov; }

  Eigen::Vector3f GetGravity() const { return g_; }

  bool init_ = false;
  void StartTracking(const FilterImuSample& boundary);
  void SetTipMeasurement(const FilterImuSample& sample) { forward_last_imu_ = sample; }
  bool PredictTip(const FilterImuSample& imu, DynamicState& tip);

 private:
  void BuildNoise(const Options& options);
  void Update();

  bool need_converge_ = true;
  float imu_scale_ = 1.0;
  FilterImuSample last_imu_;
  double current_time_ = 0.0;
  double last_imu_time_ = -1.0;
  double last_obs_time_ = 0.0;
  double current_obs_time_ = 0.0;

  // nominal state
  FilterRotation R_;
  Eigen::Vector3f p_ = Eigen::Vector3f::Zero();
  Eigen::Vector3f v_ = Eigen::Vector3f::Zero();
  Eigen::Vector3f bg_ = Eigen::Vector3f::Zero();
  Eigen::Vector3f ba_ = Eigen::Vector3f::Zero();
  double gravity_magnitude_ = 9.8;
  Eigen::Vector3f g_{0, 0, -(float)gravity_magnitude_};
  Eigen::Vector3f global_acc_ = Eigen::Vector3f::Zero();
  Eigen::Vector3f body_omega_ = Eigen::Vector3f::Zero();

  // Error tangent: body rotation, world position, world velocity, gyro bias, accelerometer bias, gravity.
  // Gravity is renormalized to a fixed magnitude, so only its direction is free.
  Eigen::Matrix<float, 18, 1> dx_ = Eigen::Matrix<float, 18, 1>::Zero();

  // Covariance of dx_, in the same order.
  Eigen::Matrix<float, 18, 18> P_ = Eigen::Matrix<float, 18, 18>::Identity();

  // IMU process noise: gyro, accelerometer, gyro-bias random walk, accelerometer-bias random walk.
  Eigen::Matrix<float, 12, 12> Q_ = Eigen::Matrix<float, 12, 12>::Zero();

  Options options_;

  double forward_time_ = -1;
  FilterImuSample forward_last_imu_;
  FilterRotation fw_R_;
  Eigen::Vector3f fw_p_ = Eigen::Vector3f::Zero();
  Eigen::Vector3f fw_v_ = Eigen::Vector3f::Zero();
};

}  // namespace sapphire
