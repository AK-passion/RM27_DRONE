// 中文导读（types）：跨模块交换数据的普通结构体。
// 公共数据结构：模块通过这些普通 C++ 数据交换结果，字段的坐标系和单位以各结构说明为准。
#pragma once
#include <array>
#include <chrono>
#include <optional>
#include <cstdint>
#include <string>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>

// M_PI is not exposed by every libstdc++/UCRT configuration under strict C++17.
#ifndef M_PI
#define M_PI 3.14159265358979323846
#endif

namespace rm_drone
{

using Vec3 = Eigen::Vector3d;
using Quat = Eigen::Quaterniond;

using TimePoint = std::chrono::steady_clock::time_point;

// 引导回路只交换主机单调时间。飞控采样时间单独用于检查顺序和航向差分。
struct FlightState {
  TimePoint received{};
  std::int64_t sample_timestamp_ns{};
  Quat ned_from_frd = Quat::Identity();
  Vec3 velocity = Vec3::Zero();  // NED，m/s
  double z{}, yaw{}, yaw_rate{};  // NED 下坐标 m，航向 rad，航向角速度 rad/s
  bool valid{false};

  bool fresh(TimePoint now) const {
    return valid && now - received <= std::chrono::milliseconds(100);
  }
};

// 标志系以面板中心为原点，正视时 X 向右、Y 向上、Z 沿外法线。无效帧保留采集时间。
struct Observation {
  TimePoint captured{};
  std::optional<Eigen::Isometry3d> body_from_target;
  double distance_m{}, reprojection_error_px{};
  bool valid() const { return body_from_target.has_value(); }
};

// 水平速度、绝对下坐标和航向均在 NED 中，使用 SI 单位。
struct MotionReference {
  double vx, vy, z, yaw;
};

// 历史位姿缓存使用的地图系里程计，独立于当前的 NED 飞控反馈。
struct OdometrySample
{
  double stamp_s{-1.0};
  Vec3 position{Vec3::Zero()};
  Quat orientation{Quat::Identity()};       // map <- body
  Vec3 body_linear_velocity{Vec3::Zero()};  // body frame, m/s
  Vec3 body_angular_velocity{Vec3::Zero()}; // body frame, rad/s
  std::array<double, 3> position_variance{{0.0, 0.0, 0.0}};
  std::array<double, 3> orientation_variance{{0.0, 0.0, 0.0}};
  std::array<double, 3> velocity_variance{{0.0, 0.0, 0.0}};
};

enum class ArmorType : std::uint8_t
{
  Small = 0,
  Large = 1
};

struct ArmorDetection
{
  ArmorType armor_type{ArmorType::Small};
  std::string color;  // red / blue
  std::string kind;   // base / outpost; empty for the traditional light-bar backend
  float confidence{0.0f};
  int class_id{-1};
  Vec3 camera_translation{Vec3::Zero()};  // armour centre in camera optical frame
  Quat camera_rotation{Quat::Identity()}; // camera <- armour
  float distance{0.0f};
  float reprojection_error{0.0f};
  std::array<float, 8> corners{};  // image (x,y) x 4: TL, BL, BR, TR
};

struct ArmorDetectionArray
{
  double stamp_s{-1.0};
  std::vector<ArmorDetection> armors;
};

}  // namespace rm_drone
