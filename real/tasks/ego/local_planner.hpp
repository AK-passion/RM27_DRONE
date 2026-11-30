#pragma once
// ROS-free EGO local planner (plain C++17 port of rm_ego_planner).
//
// The class below is the in-process replacement for
// ws/src/rm_ego_planner/src/ego_local_planner_node.cpp. It owns the online
// occupancy map, the EGO manager and the trajectory validation, and it talks
// only in rm_drone types:
//   * timestamps are monotonic seconds from the caller's clock,
//   * depth points and the sensor origin are already in the map frame,
//   * odometry twist is the body-frame twist and is rotated here,
//   * no TF, ROS message, publisher or subscriber is used anywhere.
// Frame conversion, depth acquisition, goal transport and setpoint ownership
// belong to the communication/mission layer; this planner never publishes
// setpoints.
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include <yaml-cpp/yaml.h>

#include "tools/types.hpp"
#include "tasks/control/field_map.hpp"
#include "tasks/ego/local_map.hpp"
#include "tasks/planning/planning.hpp"
#include "tasks/planning/spline_trajectory.hpp"

namespace ego_planner
{
class EGOPlannerManager;
}  // namespace ego_planner

namespace rm_drone
{

struct EgoConfig
{
  // grid/local map
  double resolution{0.1}, obstacle_margin{0.14}, wall_margin{0.45}, floor_margin{0.3}, ceiling{2.2};
  bool use_static_prior{true}, unknown_is_occupied{false};
  // motion / timing
  double max_speed{1.2}, max_acceleration{2.0}, braking_acceleration{2.0};
  double local_horizon{2.2}, replan_period{0.25}, planning_budget{0.20};
  double sensor_timeout{0.5}, odom_timeout{0.3}, goal_timeout{0.6}, max_goal_tolerance{0.40};
  double cloud_max_range{6.0}, cloud_min_range{0.15};
  int pixel_stride{3}, max_rays{6000};
  // manager/optimization parameters (from ego.yaml)
  double manager_max_vel{0.692820323}, manager_max_acc{1.154700538}, manager_max_jerk{4.0};
  double manager_feasibility_tolerance{0.05}, manager_control_points_distance{0.3}, manager_planning_horizon{2.2};
  bool manager_use_distinctive_trajs{false}; int manager_drone_id{0};
  double lambda_smooth{1.0}, lambda_collision{1.0}, lambda_feasibility{0.2}, lambda_fitness{1.0};
  double dist0{0.20}, swarm_clearance{0.5};
  double optimization_max_vel{0.692820323}, optimization_max_acc{1.154700538}; int optimization_order{3};
};

// Reads the `ego:` section (falling back to the document root), validates the
// same limits the ROS node enforced at startup, and returns false on an invalid
// configuration. Field names match rm_ego_planner/config/ego.yaml.
bool loadEgoConfig(const YAML::Node & root, EgoConfig & config);

class LocalPlanner
{
public:
  struct Output
  {
    PlannerStatus status;
    std::optional<LocalTrajectory> trajectory; // set only when a new validated plan is made
  };

  // Throws std::invalid_argument when the configuration is invalid, mirroring
  // the ROS node which refused to start in that case.
  LocalPlanner(const EgoConfig & config, const FieldMap & field);
  ~LocalPlanner();

  LocalPlanner(const LocalPlanner &) = delete;
  LocalPlanner & operator=(const LocalPlanner &) = delete;

  // Optional sink for planner messages; vendor diagnostics keep going to stderr.
  void setLogCallback(std::function<void(const std::string &)> callback);

  // World reset: clears the observed occupancy, planner state and the active
  // request, matching the node's `ego/map_reset` side effects plus the
  // world-clock rollback branch of tick().
  void reset();

  // All `now_s` values are monotonic seconds on the same clock as sample stamps.
  void onOdometry(double now_s, const OdometrySample & sample);
  void onDepthCloud(double now_s, const PointCloudView & cloud); // points & origin already in map frame
  void onGoal(const PlannerGoal & goal);                          // caller guarantees goal stamp on same clock
  void onContactGoal(const ContactGoal & contact);

  // 50 ms tick equivalent: fuses the pending cloud, applies pending goals,
  // evaluates readiness/braking and runs at most one optimization.
  Output update(double now_s);

  // Observed (not CAD) obstacle voxel centres in the map frame, for optional
  // visualisation by the caller. Valid until the next successful fusion.
  const std::vector<Vec3> & observedObstacles() const;

private:
  void log(const std::string & message) const;

  bool healthy(double now_s) const;
  bool motionSafe(double now_s) const;
  double firstCollision(double from) const;

  void fuseCloud(double now_s);
  void applyPendingGoal(double now_s);
  void applyPendingContact(double now_s);
  bool makePlan(double now_s);

  void fillStatus(PlannerStatus & status, bool ready, double now_s) const;

  EgoConfig cfg_;
  LocalMap map_;
  std::unique_ptr<ego_planner::EGOPlannerManager> planner_;
  std::function<void(const std::string &)> log_callback_;

  Vec3 p_{Vec3::Zero()}, v_{Vec3::Zero()};
  unsigned plan_failures_{0};

  Vec3 contact_center_{Vec3::Zero()}, contact_axis_{Vec3::UnitX()};
  bool contact_valid_{false};
  double contact_stamp_{-1.0};

  bool have_odom_{false}, have_cloud_{false}, active_{false}, blocked_{false};
  double last_tick_{-1.0}, last_plan_t_{-1.0}, planning_ms_{0.0};
  uint64_t trajectory_revision_{0};

  double cloud_stamp_{-1.0}, odom_stamp_{-1.0};
  std::string reason_, cloud_error_;

  SplineTrajectory active_spline_;
  PlannerGoal request_;
  LocalTrajectory active_message_;

  std::optional<PointCloudView> pending_cloud_;
  std::optional<PlannerGoal> pending_goal_;
  std::optional<ContactGoal> pending_contact_;
  std::optional<LocalTrajectory> new_plan_;
};

}  // namespace rm_drone
