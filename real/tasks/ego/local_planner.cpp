#include "tasks/ego/local_planner.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <limits>
#include <stdexcept>
#include <string>
#include <utility>

#include <ego_planner/planner_manager.h>

#include "tools/config.hpp"
#include "tasks/ego/ego_log.hpp"

namespace rm_drone
{

namespace
{

std::string validateEgoConfig(const EgoConfig & c)
{
  const double values[] = {
    c.resolution, c.obstacle_margin, c.wall_margin, c.floor_margin, c.ceiling,
    c.max_speed, c.max_acceleration, c.braking_acceleration, c.local_horizon, c.replan_period,
    c.planning_budget, c.sensor_timeout, c.odom_timeout, c.goal_timeout, c.max_goal_tolerance,
    c.cloud_max_range, c.cloud_min_range, c.manager_max_vel, c.manager_max_acc, c.manager_max_jerk,
    c.manager_feasibility_tolerance, c.manager_control_points_distance, c.manager_planning_horizon,
    c.lambda_smooth, c.lambda_collision, c.lambda_feasibility, c.lambda_fitness, c.dist0,
    c.swarm_clearance, c.optimization_max_vel, c.optimization_max_acc};
  for (double value : values) {
    if (!std::isfinite(value)) {return "non-finite EGO parameter";}
  }
  // Same ranges the ROS node enforced before it created the local map.
  if (c.resolution < .05 || c.resolution > .3 || c.obstacle_margin < .1 || c.ceiling <= .5) {
    return "invalid local grid resolution/inflation/ceiling";
  }
  if (c.max_speed <= 0 || c.max_acceleration <= 0 || c.braking_acceleration <= 0 ||
    c.local_horizon <= .3 || c.replan_period < .05 || c.planning_budget <= 0 ||
    c.sensor_timeout <= 0 || c.odom_timeout <= 0 || c.goal_timeout <= 0 ||
    c.max_goal_tolerance < 0 || c.max_goal_tolerance > .40 ||
    c.cloud_min_range < 0 || c.cloud_max_range <= c.cloud_min_range ||
    c.pixel_stride < 1 || c.max_rays < 100 || c.max_rays > 100000) {
    return "invalid local planner limits";
  }
  if (c.manager_max_vel <= 0 || c.manager_max_acc <= 0 ||
    c.manager_control_points_distance <= 0 || c.manager_planning_horizon <= 0 ||
    c.manager_feasibility_tolerance < 0 || c.manager_drone_id < 0) {
    return "invalid EGO manager parameters";
  }
  // The ported manager, the spline validation and the local B-spline code are
  // all written for cubic uniform B-splines.
  if (c.optimization_max_vel <= 0 || c.optimization_max_acc <= 0 || c.optimization_order != 3) {
    return "invalid EGO optimizer parameters";
  }
  return {};
}

EgoConfig checkedEgoConfig(const EgoConfig & config)
{
  const std::string error = validateEgoConfig(config);
  if (!error.empty()) {throw std::invalid_argument("LocalPlanner: " + error);}
  return config;
}

GridConfig gridConfigOf(const EgoConfig & c)
{
  GridConfig grid;
  grid.resolution = c.resolution;
  grid.obstacle_margin = c.obstacle_margin;
  grid.wall_margin = c.wall_margin;
  grid.floor_margin = c.floor_margin;
  grid.ceiling = c.ceiling;
  return grid;
}

}  // namespace

bool loadEgoConfig(const YAML::Node & root, EgoConfig & config)
{
  const auto node = configSection(root, "ego");

  config.resolution = get(node, "resolution", config.resolution);
  config.use_static_prior = get(node, "use_static_prior", config.use_static_prior);
  // The node defaulted unknown_is_occupied to !use_static_prior.
  config.unknown_is_occupied = get(node, "unknown_is_occupied", !config.use_static_prior);
  config.obstacle_margin = get(node, "obstacle_margin", config.obstacle_margin);
  config.wall_margin = get(node, "wall_margin", config.wall_margin);
  config.floor_margin = get(node, "floor_margin", config.floor_margin);
  config.ceiling = get(node, "ceiling", config.ceiling);

  config.max_speed = get(node, "max_speed", config.max_speed);
  config.max_acceleration = get(node, "max_acceleration", config.max_acceleration);
  config.braking_acceleration = get(node, "braking_acceleration", config.braking_acceleration);
  config.local_horizon = get(node, "local_horizon", config.local_horizon);
  config.replan_period = get(node, "replan_period", config.replan_period);
  config.planning_budget = get(node, "planning_budget", config.planning_budget);
  config.sensor_timeout = get(node, "sensor_timeout", config.sensor_timeout);
  config.odom_timeout = get(node, "odom_timeout", config.odom_timeout);
  config.goal_timeout = get(node, "goal_timeout", config.goal_timeout);
  config.max_goal_tolerance = get(node, "max_goal_tolerance", config.max_goal_tolerance);
  config.cloud_max_range = get(node, "cloud_max_range", config.cloud_max_range);
  config.cloud_min_range = get(node, "cloud_min_range", config.cloud_min_range);
  config.pixel_stride = get(node, "pixel_stride", config.pixel_stride);
  config.max_rays = get(node, "max_rays", config.max_rays);

  config.manager_max_vel = get(node, "manager_max_vel", config.manager_max_vel);
  config.manager_max_acc = get(node, "manager_max_acc", config.manager_max_acc);
  config.manager_max_jerk = get(node, "manager_max_jerk", config.manager_max_jerk);
  config.manager_feasibility_tolerance = get(node, "manager_feasibility_tolerance", config.manager_feasibility_tolerance);
  config.manager_control_points_distance = get(node, "manager_control_points_distance", config.manager_control_points_distance);
  config.manager_planning_horizon = get(node, "manager_planning_horizon", config.manager_planning_horizon);
  config.manager_use_distinctive_trajs = get(node, "manager_use_distinctive_trajs", config.manager_use_distinctive_trajs);
  config.manager_drone_id = get(node, "manager_drone_id", config.manager_drone_id);

  config.lambda_smooth = get(node, "lambda_smooth", config.lambda_smooth);
  config.lambda_collision = get(node, "lambda_collision", config.lambda_collision);
  config.lambda_feasibility = get(node, "lambda_feasibility", config.lambda_feasibility);
  config.lambda_fitness = get(node, "lambda_fitness", config.lambda_fitness);
  config.dist0 = get(node, "dist0", config.dist0);
  config.swarm_clearance = get(node, "swarm_clearance", config.swarm_clearance);
  config.optimization_max_vel = get(node, "optimization_max_vel", config.optimization_max_vel);
  config.optimization_max_acc = get(node, "optimization_max_acc", config.optimization_max_acc);
  config.optimization_order = get(node, "optimization_order", config.optimization_order);

  const std::string error = validateEgoConfig(config);
  if (!error.empty()) {
    EGO_LOG_ERROR("loadEgoConfig: %s", error.c_str());
    return false;
  }
  return true;
}

LocalPlanner::LocalPlanner(const EgoConfig & config, const FieldMap & field)
: cfg_(checkedEgoConfig(config)),
  map_(field, gridConfigOf(cfg_), cfg_.use_static_prior, cfg_.unknown_is_occupied, cfg_.obstacle_margin)
{
  ego_planner::PlanParameters params;
  params.max_vel_ = cfg_.manager_max_vel;
  params.max_acc_ = cfg_.manager_max_acc;
  params.max_jerk_ = cfg_.manager_max_jerk;
  params.feasibility_tolerance_ = cfg_.manager_feasibility_tolerance;
  params.ctrl_pt_dist = cfg_.manager_control_points_distance;
  params.planning_horizen_ = cfg_.manager_planning_horizon;
  params.use_distinctive_trajs = cfg_.manager_use_distinctive_trajs;
  params.drone_id = cfg_.manager_drone_id;

  ego_planner::BsplineOptimizerConfig optimizer;
  optimizer.lambda_smooth = cfg_.lambda_smooth;
  optimizer.lambda_collision = cfg_.lambda_collision;
  optimizer.lambda_feasibility = cfg_.lambda_feasibility;
  optimizer.lambda_fitness = cfg_.lambda_fitness;
  optimizer.dist0 = cfg_.dist0;
  optimizer.swarm_clearance = cfg_.swarm_clearance;
  optimizer.max_vel = cfg_.optimization_max_vel;
  optimizer.max_acc = cfg_.optimization_max_acc;
  optimizer.order = cfg_.optimization_order;

  planner_.reset(new ego_planner::EGOPlannerManager);
  planner_->initPlanModules(params, optimizer, cfg_.resolution);
  planner_->deliverTrajToOptimizer();
  planner_->setDroneIdtoOpt();
  planner_->grid_map_->setQuery([this](const Vec3 & point) {return map_.occupied(point);});

  char line[160];
  std::snprintf(line, sizeof(line), "EGO local planner: plain point-cloud fusion, %.2f m grid, single setpoint owner=mission",
    map_.resolution());
  log(line);
}

LocalPlanner::~LocalPlanner() = default;

void LocalPlanner::setLogCallback(std::function<void(const std::string &)> callback)
{
  log_callback_ = std::move(callback);
}

void LocalPlanner::log(const std::string & message) const
{
  if (log_callback_) {
    log_callback_(message);
    return;
  }
  std::fprintf(stderr, "[ego] %s\n", message.c_str());
}

void LocalPlanner::reset()
{
  map_.clear();
  have_cloud_ = have_odom_ = active_ = blocked_ = contact_valid_ = false;
  plan_failures_ = 0;
  pending_cloud_.reset();
  pending_goal_.reset();
  pending_contact_.reset();
  new_plan_.reset();
  request_ = PlannerGoal{};
  last_plan_t_ = -1;
  reason_ = "visual landmark frame correction; rebuilding observed occupancy";
}

void LocalPlanner::onOdometry(double now_s, const OdometrySample & sample)
{
  const Vec3 position = sample.position;
  const Vec3 velocity = sample.body_linear_velocity;
  const Quat orientation = sample.orientation;
  const double age = now_s - sample.stamp_s;
  // Frame conversion is the communication layer's job; this sample is map<-body.
  if (!std::isfinite(now_s) || !std::isfinite(sample.stamp_s) || sample.stamp_s <= 0 ||
    !std::isfinite(age) || age < -.05 || age > cfg_.odom_timeout ||
    !position.allFinite() || !velocity.allFinite() || !orientation.coeffs().allFinite() ||
    orientation.norm() < 1e-6 || (have_odom_ && sample.stamp_s < odom_stamp_)) {
    have_odom_ = false;
    return;
  }
  p_ = position;
  map_.setBodyPosition(p_);
  v_ = orientation.normalized() * velocity; // Odometry twist is in the child frame.
  odom_stamp_ = sample.stamp_s;
  have_odom_ = true;
}

void LocalPlanner::onDepthCloud(double now_s, const PointCloudView & cloud)
{
  (void)now_s; // fusion is stamped by the cloud and aged at the next update()
  pending_cloud_ = cloud; // latest cloud wins, exactly like the ROS subscription slot
}

void LocalPlanner::onGoal(const PlannerGoal & goal)
{
  // Validated at the next update() so the caller's clock age check uses the
  // same "now" the tick would have used in the ROS callback.
  pending_goal_ = goal;
}

void LocalPlanner::onContactGoal(const ContactGoal & contact)
{
  pending_contact_ = contact;
}

void LocalPlanner::applyPendingGoal(double now_s)
{
  if (!pending_goal_) {return;}
  const PlannerGoal goal = *pending_goal_;
  pending_goal_.reset();

  const double age = now_s - goal.stamp_s;
  if (!goal.position.allFinite() || !std::isfinite(goal.tolerance) ||
    !std::isfinite(goal.stamp_s) || !std::isfinite(age) || age < -.05 ||
    age > cfg_.goal_timeout || goal.tolerance < 0 || goal.tolerance > cfg_.max_goal_tolerance) {
    return;
  }
  if (goal.request_id != request_.request_id) {plan_failures_ = 0;}
  if (!goal.active || goal.request_id != request_.request_id) {
    active_ = false;
    last_plan_t_ = -1;
  }
  request_ = goal;
}

void LocalPlanner::applyPendingContact(double now_s)
{
  if (!pending_contact_) {return;}
  const ContactGoal contact = *pending_contact_;
  pending_contact_.reset();

  const double age = now_s - contact.stamp_s;
  contact_center_ = contact.center;
  contact_valid_ = contact.valid && std::isfinite(contact.stamp_s) && contact.stamp_s > 0 &&
    std::isfinite(age) && age >= -.05 && age < .3 &&
    contact.center.allFinite() && contact.axis.allFinite() && contact.axis.norm() > 1e-6;
  if (contact_valid_) {
    contact_axis_ = contact.axis.normalized();
    contact_stamp_ = contact.stamp_s;
  }
}

void LocalPlanner::fuseCloud(double now_s)
{
  if (!pending_cloud_) {return;}
  const PointCloudView cloud = std::move(*pending_cloud_);
  pending_cloud_.reset();

  const double age = now_s - cloud.stamp_s;
  if (!std::isfinite(cloud.stamp_s) || cloud.stamp_s <= 0 || !std::isfinite(age) ||
    age < -.05 || age > cfg_.sensor_timeout || (have_cloud_ && cloud.stamp_s <= cloud_stamp_)) {
    cloud_error_ = "depth timestamp rejected";
    return;
  }
  // PointCloudView carries no layout metadata, so the malformed checks cover
  // the plain equivalent: a usable count, a finite origin and an upper bound.
  if (cloud.points.empty() || !cloud.origin.allFinite() ||
    cloud.points.size() > 4000000) {
    cloud_error_ = "malformed depth cloud";
    return;
  }

  std::vector<DepthRay> rays;
  const size_t total = cloud.points.size();
  const size_t budget = static_cast<size_t>(cfg_.max_rays);
  const size_t stride = static_cast<size_t>(std::max(1, cfg_.pixel_stride));
  // Keep the configured pixel stride but never exceed the per-frame ray budget.
  const size_t step = std::max(stride, (total + budget - 1) / budget);
  rays.reserve(std::min(total / step + 1, budget));
  for (size_t i = 0; i < total && rays.size() < budget; i += step) {
    const Vec3 & point = cloud.points[i];
    if (!point.allFinite()) {continue;}
    const Vec3 delta = point - cloud.origin;
    const double distance = delta.norm();
    if (distance < cfg_.cloud_min_range) {continue;}
    const bool hit = distance < cfg_.cloud_max_range;
    // Beyond the range limit the ray only proves free space up to the limit.
    const Vec3 end = hit ? point : cloud.origin + delta * (cfg_.cloud_max_range / distance);
    rays.push_back({end, hit});
  }
  if (map_.fuse(cloud.origin, rays)) {
    cloud_stamp_ = cloud.stamp_s;
    have_cloud_ = true;
    cloud_error_.clear();
  } else {
    cloud_error_ = "no usable depth rays";
  }
}

bool LocalPlanner::healthy(double now_s) const
{
  return have_odom_ && have_cloud_ &&
    (now_s - odom_stamp_) <= cfg_.odom_timeout &&
    (now_s - cloud_stamp_) <= cfg_.sensor_timeout;
}

bool LocalPlanner::motionSafe(double now_s) const
{
  const double speed = v_.norm();
  const double delay = have_cloud_ ? std::max(0.0, now_s - cloud_stamp_) : cfg_.sensor_timeout;
  double time = std::min(2.0, speed / cfg_.braking_acceleration + delay + .15);
  const bool contact = contact_valid_ && (now_s - contact_stamp_) < .3;
  if (contact && v_.dot(contact_axis_) < -.1) {
    // The authorized terminal maneuver stops at the contacted armor, not
    // through the whole base. Check every observed obstacle up to that plane.
    time = std::min(time, std::max(0.0,
      (p_ - contact_center_).dot(contact_axis_) / -v_.dot(contact_axis_)));
  }
  const int samples = std::max(1,
    static_cast<int>(std::ceil(speed * time / (map_.resolution() * .5))));
  for (int i = 0; i <= samples; ++i) {
    const Vec3 query = p_ + v_ * (time * i / samples);
    const Vec3 delta = query - contact_center_;
    const double along = delta.dot(contact_axis_);
    const bool armor_patch = contact && std::abs(along) < .3 &&
      (delta - contact_axis_ * along).norm() < .24;
    if (map_.dynamicOccupied(query) && !armor_patch) {return false;}
  }
  return true;
}

double LocalPlanner::firstCollision(double from) const
{
  if (!active_) {return 0.0;}
  const double start = std::max(0.0, from), end = active_spline_.duration();
  if (start > end) {return std::numeric_limits<double>::infinity();}
  const int samples = std::max(1, static_cast<int>(std::ceil((end - start) / .02)));
  for (int i = 0; i <= samples; ++i) {
    const double t = start + (end - start) * i / samples;
    if (map_.occupied(active_spline_.position(t))) {return t - from;}
  }
  return std::numeric_limits<double>::infinity();
}

bool LocalPlanner::makePlan(double now_s)
{
  const auto start_wall = std::chrono::steady_clock::now();
  const auto reject = [this](const std::string & why) {
      reason_ = why;
      ++plan_failures_;
      return false;
    };

  auto grid = map_.routeGrid();
  const Vec3 final_goal = request_.position;
  Vec3 approach_goal = final_goal;
  if (grid.occupied(final_goal)) {
    // Mission supplies a bounded arrival region before visual alignment.
    // Route to a genuinely free endpoint inside that region, never append an
    // occupied exact goal or erase observations to make it reachable.
    const auto center = grid.toIdx(final_goal);
    const int reach = static_cast<int>(std::ceil(request_.tolerance / map_.resolution()));
    double best = request_.tolerance * request_.tolerance + 1e-12;
    bool found = false;
    for (int x = -reach; x <= reach; ++x) {
      for (int y = -reach; y <= reach; ++y) {
        for (int z = -reach; z <= reach; ++z) {
          const Vec3 candidate = grid.toPos(center + Eigen::Vector3i(x, y, z));
          const double distance = (candidate - final_goal).squaredNorm();
          if (distance > best || grid.occupied(candidate) || map_.occupied(candidate)) {continue;}
          approach_goal = candidate;
          best = distance;
          found = true;
        }
      }
    }
    if (!found) {return reject("no free endpoint inside goal tolerance");}
  }

  std::vector<Vec3> route;
  if (!astar(grid, p_, approach_goal, route)) {
    return reject(std::string("no free route to mission goal; start=") +
      (grid.occupied(p_) ? "occupied" : "free") + ", goal=" +
      (grid.occupied(final_goal) ? "occupied" : "free"));
  }

  Vec3 target = p_;
  double arc = 0;
  for (size_t i = 1; i < route.size(); ++i) {
    if (map_.occupied(route[i])) {break;}
    arc += (route[i] - route[i - 1]).norm();
    target = route[i];
    if (arc >= cfg_.local_horizon) {break;}
  }
  if ((target - p_).norm() < .25) {return reject("waiting for an observed free corridor");}

  const double elapsed = active_ ? (now_s - active_message_.stamp_s) : -1.0;
  const bool warm = active_ && elapsed >= 0 && elapsed < active_spline_.duration() - .2 &&
    (active_spline_.position(elapsed) - p_).norm() < .15 &&
    (active_spline_.velocity(elapsed) - v_).norm() < .2;
  // Reuse a valid trajectory close to the measured state. After failure,
  // vary the polynomial seed instead of retrying an identical local minimum.
  // One optimization per tick keeps the existing wall-time budget bounded.
  const bool ok = planner_->reboundReplan(p_, v_, Vec3::Zero(), target, Vec3::Zero(),
    !warm || plan_failures_ > 0, plan_failures_ > 0, now_s);
  if (!ok) {return reject("EGO rebound optimization failed");}

  auto & trajectory = planner_->local_data_;
  LocalTrajectory message;
  message.stamp_s = now_s;
  message.request_id = request_.request_id;
  message.revision = ++trajectory_revision_;
  message.map_revision = map_.revision();
  message.degree = 3;
  const auto knots = trajectory.position_traj_.getKnot();
  for (Eigen::Index i = 0; i < knots.size(); ++i) {
    message.knots.push_back(knots[i] - knots[3]);
  }
  const auto points = trajectory.position_traj_.getControlPoint();
  for (Eigen::Index i = 0; i < points.cols(); ++i) {
    message.control_points.emplace_back(points(0, i), points(1, i), points(2, i));
  }

  SplineTrajectory candidate;
  if (!candidate.assign(message)) {return reject("invalid EGO spline");}
  const int samples = std::max(1, static_cast<int>(std::ceil(candidate.duration() / .02)));
  for (int i = 0; i <= samples; ++i) {
    const double t = candidate.duration() * i / samples;
    const Vec3 p = candidate.position(t), v = candidate.velocity(t), a = candidate.acceleration(t);
    if (!p.allFinite() || !v.allFinite() || !a.allFinite()) {
      return reject("EGO spline contains nonfinite states");
    }
    if (map_.occupied(p)) {return reject("EGO spline collision at t=" + std::to_string(t));}
    if (v.norm() > cfg_.max_speed * 1.1) {
      return reject("EGO velocity norm exceeds limit: " + std::to_string(v.norm()));
    }
    if (a.norm() > cfg_.max_acceleration * 1.1) {
      return reject("EGO acceleration norm exceeds limit: " + std::to_string(a.norm()));
    }
  }

  planning_ms_ = std::chrono::duration<double, std::milli>(
    std::chrono::steady_clock::now() - start_wall).count();
  if (planning_ms_ > 1000.0 * cfg_.planning_budget || !healthy(now_s)) {
    return reject("planning budget or sensor freshness exceeded");
  }

  active_spline_ = std::move(candidate);
  active_message_ = message;
  active_ = true;
  blocked_ = false;
  plan_failures_ = 0;
  reason_ = "EGO trajectory validated";
  new_plan_ = std::move(message);

  char line[192];
  std::snprintf(line, sizeof(line), "EGO plan #%llu map=%llu %.1fms horizon=(%.2f %.2f %.2f)",
    static_cast<unsigned long long>(new_plan_->revision),
    static_cast<unsigned long long>(new_plan_->map_revision),
    planning_ms_, target.x(), target.y(), target.z());
  log(line);
  return true;
}

void LocalPlanner::fillStatus(PlannerStatus & status, bool ready, double now_s) const
{
  status.stamp_s = now_s;
  status.request_id = request_.request_id;
  status.map_revision = map_.revision();
  status.ready = ready;
  status.blocked = blocked_;
  status.motion_safe = ready && motionSafe(now_s);
  status.cloud_age = have_cloud_ ? static_cast<float>(std::max(0.0, now_s - cloud_stamp_)) : 999.0f;
  status.planning_ms = static_cast<float>(planning_ms_);
  status.reason = !ready
    ? (cloud_error_.empty() ? "waiting for fresh depth/odometry" : cloud_error_)
    : reason_;
}

LocalPlanner::Output LocalPlanner::update(double now_s)
{
  Output output;
  new_plan_.reset();

  if (!std::isfinite(now_s)) {
    output.status.stamp_s = now_s;
    output.status.reason = "invalid planner timestamp";
    return output;
  }

  if (last_tick_ > now_s + .001) {
    // World reset: the caller's clock went backwards. Clear the observed map,
    // the planner state and the active request, like the node's world-reset
    // branch; queued samples from before the reset are dropped.
    map_.clear();
    have_cloud_ = have_odom_ = active_ = blocked_ = contact_valid_ = false;
    pending_cloud_.reset();
    pending_goal_.reset();
    pending_contact_.reset();
    request_.active = false;
    last_plan_t_ = -1;
    plan_failures_ = 0;
  }

  const bool paused = last_tick_ == now_s;
  last_tick_ = now_s;

  applyPendingGoal(now_s);
  applyPendingContact(now_s);
  fuseCloud(now_s);

  const bool ready = healthy(now_s);
  if (paused) {
    // The node returned before publishing on a paused tick; the process-based
    // API still returns a status, with the current health fields.
    fillStatus(output.status, ready, now_s);
    return output;
  }

  if (!request_.active || now_s - request_.stamp_s > cfg_.goal_timeout) {
    active_ = false;
    blocked_ = false;
    reason_ = "navigation inactive";
  } else if (!ready) {
    active_ = false;
    blocked_ = true;
  } else {
    const Vec3 goal = request_.position;
    const double elapsed = active_ ? (now_s - active_message_.stamp_s) : 0.0;
    const double collision = firstCollision(elapsed);
    if (!motionSafe(now_s) || (active_ && collision < .6)) {
      // The node published a status here so the mission could brake without
      // waiting for the solver; a single-return tick carries the same flags in
      // the Output filled below.
      blocked_ = true;
      reason_ = "obstacle inside braking horizon";
    }
    const bool reached = (p_ - goal).norm() < .2 && v_.norm() < .2;
    const bool need = (!active_ || collision < 1.5 || now_s - last_plan_t_ > cfg_.replan_period) &&
      (plan_failures_ == 0 || now_s - last_plan_t_ >= cfg_.replan_period);
    if (!reached && need) {
      last_plan_t_ = now_s;
      if (!makePlan(now_s) && (!active_ || collision < .8 || elapsed >= active_spline_.duration())) {
        blocked_ = true;
      }
    }
  }

  fillStatus(output.status, ready, now_s);
  if (new_plan_) {output.trajectory = std::move(new_plan_);}
  return output;
}

const std::vector<Vec3> & LocalPlanner::observedObstacles() const
{
  return map_.observedObstacles();
}

}  // namespace rm_drone
