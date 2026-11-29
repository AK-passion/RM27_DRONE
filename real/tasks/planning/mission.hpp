#pragma once
// 任务状态机（实机、无 ROS）：
//   IDLE -> ARMING -> TAKEOFF -> PLAN -> CRUISE -> SEARCH -> (OUTPOST_WAIT) -> ATTACK -> EGRESS -> ... -> LAND -> DONE
//   规划失败且仍有速度时进入 BRAKE，不把失败轨迹交给 CRUISE。
// 起飞需要比赛阶段和机库放行（R47：准备阶段不得转桨）。
// 硬围栏对应 R48；飞镖发射站禁区含上空（R64）。急停锁存对应 S79，arm=true 不能解除。
//
// 与 ROS 节点的差异只限通信层：所有输入/输出都是 tools/types.hpp 的普通结构，
// 时间统一为同一单调时钟的秒，日志经 setLogCallback 输出，不发任何标记/话题。
#include <cstdint>
#include <functional>
#include <string>
#include <unordered_map>
#include <vector>

#include <yaml-cpp/yaml.h>

#include "tools/types.hpp"
#include "tasks/control/field_map.hpp"
#include "tasks/planning/planning.hpp"
#include "tasks/planning/spline_trajectory.hpp"

namespace rm_drone
{

struct MissionConfig
{
  std::string team{"red"}, target{"auto"}, planner_backend{"ego"};
  bool use_static_prior{true}, auto_start{false}, require_vio{true}, match_mode{true};
  bool allow_blind_attack{false}, require_landing_vision{true};
  double start_delay{3.0}, takeoff_height{0.6}, cruise_speed{3.0}, cruise_acc{3.0};
  double standoff_distance{3.0}, base_standoff_distance{1.5}, base_observation_height{0.8};
  double attack_speed{1.7}, attack_acceleration{2.0}, body_half_height{0.0225};
  double attack_height_tolerance{0.008}, attack_vertical_speed_tolerance{0.03};
  int max_attacks{0}, max_attempts{3};
  double match_duration{420.0}, return_reserve{60.0}, mission_timeout{300.0}, return_timeout{150.0};
  double search_timeout{4.0}, impact_acc_threshold{30.0}, soft_fence_margin{0.25}, hard_fence_margin{0.05};
  double ceiling{1.55}, body_radius{0.07}, brake_acc{3.0}, odom_timeout{0.3};
  std::string drone_entity_name{"rm_drone"};
  double outpost_phase_tolerance{0.12}, guidance_latency{0.12};
  double grid_resolution{0.1}, obstacle_margin{0.30}, wall_margin{0.45}, floor_margin{0.30}, plan_ceiling{1.55};
};

// Reads the `mission:` section; falls back to the document root when absent.
// Returns false for the same invalid backends/teams/budgets that the node rejects.
bool loadMissionConfig(const YAML::Node & root, MissionConfig & config);

enum class State
{
  IDLE,
  ARMING,
  TAKEOFF,
  PLAN,
  BRAKE,
  RECOVER,
  CRUISE,
  SEARCH,
  OUTPOST_WAIT,
  ATTACK,
  EGRESS,
  LAND_ALIGN,
  LAND,
  DONE,
  ESTOP
};

struct MissionOutputs
{
  TrajectorySetpoint setpoint;
  bool arm{false};
  bool estop{false};
  MissionState state;
  PlannerGoal ego_goal;
  ContactGoal contact_goal;
};

class Mission
{
public:
  Mission(const MissionConfig & config, FieldMap field);
  void setLogCallback(std::function<void(const std::string &)> callback);

  // Same signatures as the node callbacks; each receive path gets monotonic now.
  // Callbacks without a now_s argument use the latest monotonic time observed by
  // the mission (step()/onOdometry()/onGrounded()), falling back to the sample stamp.
  void onOdometry(double now_s, const OdometrySample & sample);
  void onEstimatorStatus(const EstimatorStatus & status);
  void onReferee(const RefereeStatus & status);
  void onArmors(const ArmorDetectionArray & armors);
  void onImpact(const ImpactEvent & impact);
  void onImu(const ImuReading & imu);
  void onLanding(const LandingMeasurement & landing);
  void onGrounded(double now_s, bool grounded);
  void onEgoStatus(const PlannerStatus & status);
  void onEgoTrajectory(const LocalTrajectory & trajectory);

  void requestStart();
  void requestReturn();
  void triggerEstop();
  void requestEstopReset();

  // 20 ms tick equivalent. Returns setpoint/arm/estop/state/EGO goal/contact goal.
  MissionOutputs step(double now_s);

  // Optional introspection for tests/logging.
  const std::string & stateName() const;

private:
  using Vec3 = Eigen::Vector3d;

  bool EgoReady(double now) const;
  void FillEgoGoal(double now, MissionOutputs & outputs) const;
  void ReportStartupWait(const std::string & reason, double now);
  Vec3 BodyAim() const;
  bool SelectTarget();
  void UpdateOutpostPhase(double t, double psi);
  bool OutpostReady(double t) const;
  bool LocOk() const;
  std::string AllowPrefix() const;
  bool CommandCollision(const Vec3 & position) const;
  bool BeginBufferRecovery(double t);
  bool LandingFresh(double t) const;
  bool QuotaReached() const;
  void BeginReturn(double t, const std::string & outcome);
  void BeginAttack(double t);
  double YawToward(const Vec3 & target, double t);
  void Estop();
  double CurrentTime(double fallback) const;
  void Log(const std::string & message);
  void Logf(const char * format, ...);
  void LogThrottled(double now, const char * key, double period, const char * format, ...);

  MissionConfig cfg_;
  FieldMap field_;
  OccupancyGrid grid_;
  MinSnapTrajectory traj_;
  std::vector<Vec3> path_;
  Target target_;
  Vec3 aim_{Vec3::Zero()};
  Vec3 aim_filtered_{Vec3::Zero()};
  Vec3 normal_{Vec3::UnitX()};
  Vec3 standoff_pt_{Vec3::Zero()};

  State state_{State::IDLE};
  State prev_state_{State::IDLE};
  State resume_after_brake_{State::PLAN};
  double state_t0_{0.0};
  double traj_t0_{0.0};
  double ready_since_{-1.0};
  double last_match_{-1e9};
  double last_yaw_t_{-1.0};
  double yaw_sp_{0.0};
  double phase_{0.0};
  double phase_t_{-1.0};
  double omega_{0.0};
  double ceiling_{0.0};

  int match_count_{0};
  int attacks_{0};
  int attempts_{0};
  int vio_bad_{0};
  int plan_fail_{0};
  int consecutive_misses_{0};

  bool ego_navigation_{false};
  bool have_ego_trajectory_{false};
  bool have_ego_status_{false};
  bool brake_hold_set_{false};
  std::uint64_t ego_request_{0};
  std::uint64_t ego_revision_{0};
  double ego_start_{-1.0};
  SplineTrajectory ego_spline_;
  PlannerStatus ego_status_;

  bool have_odom_{false};
  bool odom_valid_{false};
  bool have_est_{false};
  bool have_ref_{false};
  bool start_requested_{false};
  bool impact_flag_{false};
  bool contact_guess_{false};
  bool estop_latched_{false};
  bool estop_reset_{false};
  bool approach_ready_{false};
  bool had_speed_{false};
  bool attack_counted_{false};
  bool attempt_resolved_{false};
  double peak_closing_{0.0};

  Vec3 p_{Vec3::Zero()};
  Vec3 v_{Vec3::Zero()};
  Vec3 hold_{Vec3::Zero()};
  Vec3 home_{Vec3::Zero()};
  Vec3 land_xy_{Vec3::Zero()};
  Quat q_{Quat::Identity()};

  EstimatorStatus est_;
  RefereeStatus ref_;
  double last_odom_stamp_{-1.0};
  double odom_rx_{-1.0};
  double last_now_{-1.0};
  double now_{-1.0};
  bool have_now_{false};

  bool returning_{false};
  bool return_requested_{false};
  bool landing_aligned_{false};
  bool grounded_{false};
  bool have_landing_{false};
  bool have_landing_velocity_{false};
  bool landing_imu_still_{false};
  Vec3 landing_velocity_{Vec3::Zero()};
  Vec3 landing_velocity_bias_{Vec3::Zero()};
  Vec3 landing_error_{Vec3::Zero()};
  double landing_imu_stamp_{-1.0};
  double landing_stamp_{-1.0};
  double ground_stamp_{-1.0};
  double touchdown_since_{-1.0};
  double mission_started_{0.0};
  double return_started_{0.0};
  double home_yaw_{0.0};
  double attack_started_at_{0.0};
  std::string outcome_{"idle"};
  std::string startup_info_;
  double startup_log_{-1e9};

  std::function<void(const std::string &)> log_cb_;
  bool has_log_cb_{false};
  std::vector<std::string> pending_logs_;
  std::unordered_map<std::string, double> last_logs_;
};

}  // namespace rm_drone
