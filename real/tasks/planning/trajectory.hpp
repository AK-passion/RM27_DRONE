#pragma once

#include <vector>
#include <Eigen/Dense>

namespace rm_drone
{

// 独立数学轨迹，供离线分析使用。位置、速度和加速度须处于同一参考系。
struct TrajState
{
  Eigen::Vector3d p, v, a;
};

class MinSnapTrajectory
{
public:
  // 只在求解、边界残差和速度/加速度限制都通过后写入本对象。失败时保持原轨迹。
  bool generate(const std::vector<Eigen::Vector3d> & waypoints, const Eigen::Vector3d & v0, const Eigen::Vector3d & a0,
    const Eigen::Vector3d & vf, double v_max, double a_max);
  TrajState sample(double t) const;
  double duration() const {return total_;}
  bool empty() const {return !approved_;}
  bool valid() const {return approved_;}
  double peakSpeed() const {return peak_v_;}
  double peakAcc() const {return peak_a_;}
  const std::vector<Eigen::Vector3d> & waypoints() const {return wps_;}

private:
  struct Solved
  {
    std::vector<double> T;
    std::vector<Eigen::Matrix<double, 8, 3>> coef;
    double total{0};
    double residual{0};
    double peak_v{0};
    double peak_a{0};
  };
  static TrajState sampleSolved(const Solved & sol, double t);
  static bool solve(const std::vector<Eigen::Vector3d> & wps, const Eigen::Vector3d & v0, const Eigen::Vector3d & a0,
    const Eigen::Vector3d & vf, const std::vector<double> & T, Solved & out);
  static bool withinLimits(const Solved & s, double v_max, double a_max);
  std::vector<double> T_;
  std::vector<Eigen::Matrix<double, 8, 3>> coef_;
  std::vector<Eigen::Vector3d> wps_;
  double total_{0.0};
  double peak_v_{0.0};
  double peak_a_{0.0};
  bool approved_{false};
};

}  // namespace rm_drone
