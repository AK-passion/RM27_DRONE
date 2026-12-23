#pragma once
#include <yaml-cpp/yaml.h>

#include <Eigen/Core>
#include <optional>

namespace planning
{

// 局部规划坐标轴与 NED 一致，位置相对于本次规划原点。单位为 m、s、rad。
struct MotionState
{
  Eigen::Vector3d position = Eigen::Vector3d::Zero();
  Eigen::Vector3d velocity = Eigen::Vector3d::Zero();
  Eigen::Vector3d acceleration = Eigen::Vector3d::Zero();
  double yaw = 0.0;
  double yaw_rate = 0.0;
};

// XY 限制作用于水平向量的模长，Z 和航向限制作用于绝对值。
struct MotionLimits
{
  double max_velocity_xy{};
  double max_velocity_z{};
  double max_acceleration_xy{};
  double max_acceleration_z{};
  double max_jerk_xy{};
  double max_jerk_z{};
  double max_yaw_rate{};
  double max_yaw_acceleration{};
};

MotionLimits loadMotionLimits(const YAML::Node &config);

class Trajectory
{
public:
  // t 为起点以来的秒数，超出区间取端点。航向连续展开，发送前由调用方折回。
  MotionState sample(double t) const;
  double duration() const {return duration_;}

private:
  friend class TrajectoryPlanner;
  Trajectory(const MotionState & start, const MotionState & goal, double duration);

  // 各行依次为 X、Y、Z、yaw，列为归一化时间 u=t/T 的 0~5 次项。
  Eigen::Matrix<double, 4, 6> coefficients_;
  double duration_;
};

class TrajectoryPlanner
{
public:
  // 所有限制必须为正且有限，否则构造时抛出 std::invalid_argument。
  explicit TrajectoryPlanner(const MotionLimits & limits);

  // 输入无效或在限定时长内未找到可行解时返回 std::nullopt。
  std::optional<Trajectory> plan(const MotionState & start, const MotionState & goal) const;

private:
  double estimateDuration(const MotionState & start, const MotionState & goal) const;
  bool checkLimits(const Trajectory & trajectory) const;
  MotionLimits limits_;
};

}  // namespace planning
