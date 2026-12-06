// 中文导读（types）：跨模块交换数据的普通结构体。
// 公共数据结构：模块通过这些普通 C++ 数据交换结果，字段的坐标系和单位以各结构说明为准。
#pragma once
// Plain in-process data types shared by the non-ROS modules under real/.
// ROS messages (std_msgs/Header, geometry_msgs, ...) are intentionally not used:
// timestamps are monotonic seconds and every pose names its frame in comments.
#include <array>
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

// Coordinate conventions copied from the ROS implementation:
//   map  : ENU world frame, origin at field centre, +x towards blue
//   body : FLU body frame
//   camera: optical frame (right, down, forward), OpenCV convention.
// Odometry twist is expressed in the body frame, matching nav_msgs/Odometry.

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

struct EstimatorStatus
{
  double stamp_s{-1.0};
  bool initialized{false};
  bool vio_ok{false};
  bool tof_ok{false};
  // ground_truth / disabled / waiting / degraded / healthy / imu_gap
  std::string source{"waiting"};
  float position_std{0.0f};
  float vio_age{0.0f};
};

struct TrajectorySetpoint
{
  double stamp_s{-1.0};
  Vec3 position{Vec3::Zero()};
  Vec3 velocity{Vec3::Zero()};
  Vec3 acceleration{Vec3::Zero()};
  double yaw{0.0};
  double yaw_rate{0.0};
};

struct AttitudeTarget
{
  static constexpr std::uint8_t MODE_ATTITUDE = 0;
  static constexpr std::uint8_t MODE_RATES = 1;

  double stamp_s{-1.0};
  std::uint8_t mode{MODE_ATTITUDE};
  Quat orientation{Quat::Identity()};       // map <- body
  Vec3 body_rate{Vec3::Zero()};             // rad/s
  float thrust{0.0f};                       // normalised total thrust [0, 1]
  bool armed{false};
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
  Vec3 map_translation{Vec3::Zero()};     // only valid when has_map_pose
  Quat map_rotation{Quat::Identity()};    // map <- armour, +x is the outward normal
  bool has_map_pose{false};
  bool has_depth_normal{false};
  float distance{0.0f};
  float reprojection_error{0.0f};
  std::array<float, 8> corners{};  // image (x,y) x 4: TL, BL, BR, TR
};

struct ArmorDetectionArray
{
  double stamp_s{-1.0};
  std::vector<ArmorDetection> armors;
};

// Landing feedback relative to the body origin, as produced by the down-looking
// RGB-D detector. `error_body` is (pad - body) for x/y and (body.z - pad.z) for z.
struct LandingMeasurement
{
  double stamp_s{-1.0};
  bool has_position{false};
  Vec3 position_map{Vec3::Zero()};  // absolute pad landmark, when the rim is fully visible
  bool has_error{false};
  Vec3 error_body{Vec3::Zero()};
};

struct RefereeStatus
{
  double stamp_s{-1.0};
  double match_time{0.0};
  int red_base_hp{0};
  int blue_base_hp{0};
  int red_outpost_hp{0};
  int blue_outpost_hp{0};
  std::uint32_t valid_impacts{0};
  std::uint32_t invalid_impacts{0};
  bool drone_out_of_field{false};
  std::string last_event;
  std::string phase{"idle"};
  bool flight_permitted{false};
  bool hangar_released{false};
};

struct ImpactEvent
{
  double stamp_s{-1.0};
  std::string armor_name;
  std::string striker_name;
  double duration{0.0};
  double impulse{0.0};
  double peak_force{0.0};
  double approach_speed{0.0};
};

struct PlannerGoal
{
  double stamp_s{-1.0};
  std::uint64_t request_id{0};
  Vec3 position{Vec3::Zero()};
  double tolerance{0.0};
  bool active{false};
};

struct PlannerStatus
{
  double stamp_s{-1.0};
  std::uint64_t request_id{0};
  std::uint64_t map_revision{0};
  bool ready{false};
  bool blocked{false};
  bool motion_safe{false};
  float cloud_age{0.0f};
  float planning_ms{0.0f};
  std::string reason;
};

// B-spline in map ENU. Knot time zero corresponds to `stamp_s`; knots[degree]
// is normalised to zero exactly like the ROS LocalTrajectory message.
struct LocalTrajectory
{
  double stamp_s{-1.0};
  std::uint64_t request_id{0};
  std::uint64_t revision{0};
  std::uint64_t map_revision{0};
  std::uint8_t degree{0};
  std::vector<double> knots;
  std::vector<Vec3> control_points;
};

struct MissionState
{
  double stamp_s{-1.0};
  std::string state;
  std::string target;
  float distance_to_target{0.0f};
  std::string info;
};

// Depth point cloud already resolved into the map frame. Frame handling and
// sensor transport stay in the communication layer; the mapper only consumes
// the sampled points plus the physical sensor origin.
struct PointCloudView
{
  double stamp_s{-1.0};
  Vec3 origin{Vec3::Zero()};
  std::vector<Vec3> points;
};

// Contact permission volume used by the EGO planner during the terminal
// manoeuvre: centre of the armour patch and its outward surface normal.
struct ContactGoal
{
  double stamp_s{-1.0};
  bool valid{false};
  Vec3 center{Vec3::Zero()};
  Vec3 axis{Vec3::UnitX()};
};

struct ImuReading
{
  double stamp_s{-1.0};
  Vec3 angular_velocity{Vec3::Zero()};
  Vec3 specific_force{Vec3::Zero()};
};

struct RangeReading
{
  double stamp_s{-1.0};
  double range{0.0};
  double min_range{0.0};
  double max_range{0.0};
};

struct BarometerReading
{
  double stamp_s{-1.0};
  double pressure_pa{0.0};
};

struct UnicycleCommand
{
  double stamp_s{-1.0};
  double forward_speed{0.0};
  double yaw_rate{0.0};
};

}  // namespace rm_drone
