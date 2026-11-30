#pragma once
// 无 ROS 依赖的 15 状态 ESKF，移植自 rm_drone_estimator/src/eskf_node.cpp。
//
// 时间：所有输入时间戳都是同一单调时钟的秒。回调和定时器不再由 ROS 驱动，
// 且回调没有单独的“当前时间”参数，因此以最近一次 IMU 采样时间（t_）为传播
// 时基：样本落后 t_ 超过超时时间则拒绝；时间戳超前于 t_ 的样本按乱序到达
// 处理（VIO 挂起等待 IMU 追上，其余传感器视为当前样本）。t_ 同时也是
// latestOdometry() 的时间戳。宿主必须使用同一单调时钟并定期送入 IMU。
// 坐标系：map 为 ENU，body 为 FLU；VIO 已经由外部对齐到 map 后传入。
// 线程模型：单线程回调，无锁、无定时器、无阻塞；调度与时间同步由宿主负责。
#include <deque>
#include <functional>
#include <optional>
#include <string>
#include <utility>
#include <vector>

#include <Eigen/Dense>
#include <yaml-cpp/yaml.h>

#include "tools/types.hpp"
#include "tasks/control/field_map.hpp"

namespace rm_drone
{

struct EskfConfig
{
  std::string team{"red"};
  double init_z_offset{0.023};
  double acc_noise_density{0.015}, gyro_noise_density{0.0015};
  double acc_random_walk{6e-4}, gyro_random_walk{3e-5};
  // This airframe only provides mono VIO + IMU. ToF and barometer code paths
  // remain available for a future sensor, but are disabled by default.
  bool use_vio{true}, use_tof{false}, use_barometer{false};
  double tof_timeout{0.25}, tof_sigma{0.02}, tof_gate{0.15}, tof_offset_z{-0.02};
  double vio_update_rate{50.0}, vio_pos_sigma_min{0.02}, vio_att_sigma_min{0.01};
  double vio_chi2_gate{30.0}, vio_timeout{0.3};
  bool use_armor_landmarks{true};
};

// Reads the `estimator:` section; falls back to the document root when absent.
// Invalid or non-finite values are rejected (the ROS node relied on parameter
// declaration defaults and did not validate them itself).
bool loadEskfConfig(const YAML::Node & root, EskfConfig & config);

class Eskf
{
public:
  // `field` may be nullptr when no field map is available: the initial pose is
  // the origin plus init_z_offset/yaw 0, and ToF terrain height is flat zero.
  // A non-null pointer must outlive this estimator (it is not copied).
  Eskf(const EskfConfig & config, const FieldMap * field);

  void onImu(const ImuReading & sample);
  void onVio(const OdometrySample & sample);   // body twist, map pose already aligned
  // OdometrySample carries only the three diagonal pose-variance entries. The
  // ROS node rejected a VIO sample if any of its 36 pose-covariance entries was
  // non-finite; the host must therefore validate the full covariance before
  // filling the plain sample (non-finite off-diagonals are otherwise invisible
  // here, although they are not used numerically).
  void onTof(const RangeReading & sample);
  void onBarometer(const BarometerReading & sample);
  void onLanding(const LandingMeasurement & sample);
  void onArmorLandmarks(const ArmorDetectionArray & sample);

  void setArmed(bool armed) {armed_ = armed;}
  // Replaces the ego/map_reset publisher. Called whenever the map frame was
  // shifted or yaw-rotated enough that downstream path/cloud frames are stale.
  void setMapResetCallback(std::function<void()> callback) {map_reset_ = std::move(callback);}
  // Default no-op. Replaces RCLCPP_* logging; frequent messages are throttled.
  void setLogCallback(std::function<void(const std::string &)> callback) {log_ = std::move(callback);}

  bool initialized() const {return initialized_;}

  // Current estimate in map/body convention. stamp_s is the last IMU sample
  // time. Diagonal P blocks map to the three variance arrays; full cross
  // covariance is not representable in OdometrySample.
  std::optional<OdometrySample> latestOdometry() const;
  EstimatorStatus status(double now_s) const;

private:
  using Mat3 = Eigen::Matrix3d;
  using Mat15 = Eigen::Matrix<double, 15, 15>;

  struct ImuSample
  {
    Vec3 a;
    Vec3 w;
    double stamp{-1.0};
  };

  void initialize(double stamp);
  void propagate(const Vec3 & a_m, const Vec3 & w_m, double dt);
  bool update(const Eigen::MatrixXd & H, const Eigen::VectorXd & residual,
    const Eigen::MatrixXd & noise, double chi2_gate);
  void zeroVelocityUpdate();

  // Every p_ change is also applied to the map<-VIO transform so VIO keeps
  // referring to the same map frame. A large pending shift requests a reset.
  void applyMapTranslation(const Vec3 & step);
  void applyMapYaw(double angle);
  void requestMapReset();

  void emitLog(const char * format, ...) const;

  EskfConfig cfg_;
  const FieldMap * field_{nullptr};
  bool have_map_{false};
  Vec3 init_p_{Vec3::Zero()};
  double init_yaw_{0.0};

  bool initialized_{false};
  bool armed_{false};
  bool left_pad_{false};
  bool vio_aligned_{false};
  bool imu_gap_{false};

  std::vector<ImuSample> init_buf_;
  std::deque<ImuSample> imu_history_;
  std::optional<OdometrySample> pending_vio_;

  Vec3 p_{Vec3::Zero()}, v_{Vec3::Zero()}, ba_{Vec3::Zero()}, bg_{Vec3::Zero()}, last_w_{Vec3::Zero()};
  Quat q_{Quat::Identity()};
  Mat15 P_{Mat15::Identity()};
  double t_{-1.0};  // last IMU sample time; also the module's current time

  int tof_reject_{0};
  double last_tof_ok_{0.0};
  double baro_zero_{0.0};
  int baro_count_{0};

  double vio_yaw_{0.0};
  Mat3 R_mv_{Mat3::Identity()};
  Vec3 t_mv_{Vec3::Zero()};
  int vio_reject_{0};
  double last_vio_used_{0.0};  // rate-limit gate (sample stamp)
  double last_vio_wall_{0.0};  // last accepted VIO sample stamp (health)

  double last_landmark_{0.0};
  double landmark_candidate_stamp_{0.0};
  Vec3 landmark_candidate_{Vec3::Zero()};
  int landmark_count_{0};
  int landmark_yaw_count_{0};
  double last_landmark_yaw_{0.0};
  double last_landmark_yaw_stamp_{0.0};
  Vec3 pending_map_shift_{Vec3::Zero()};
  double pending_map_yaw_{0.0};

  // Throttle bookkeeping, stored as monotonic seconds, replacing *_THROTTLE.
  double last_imu_gap_log_{-1.0};
  double last_vio_reject_log_{-1.0};
  double last_landmark_log_{-1.0};

  std::function<void()> map_reset_;
  std::function<void(const std::string &)> log_;
};

}  // namespace rm_drone
