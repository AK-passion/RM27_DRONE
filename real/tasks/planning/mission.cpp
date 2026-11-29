#include "tasks/planning/mission.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdarg>
#include <cstddef>
#include <cstdio>
#include <initializer_list>
#include <stdexcept>
#include <utility>

#include "tools/config.hpp"
#include "tools/math_utils.hpp"
#include "tasks/control/fault_policy.hpp"

namespace rm_drone
{
namespace
{

const std::string & stateNameOf(State s)
{
  static const std::string names[] = {
    "IDLE", "ARMING", "TAKEOFF", "PLAN", "BRAKE", "RECOVER", "CRUISE", "SEARCH",
    "OUTPOST_WAIT", "ATTACK", "EGRESS", "LAND_ALIGN", "LAND", "DONE", "ESTOP"};
  return names[static_cast<std::size_t>(s)];
}

}  // namespace

// ------------------------------------------------------------ 配置
bool loadMissionConfig(const YAML::Node & root, MissionConfig & config)
{
  try {
    const YAML::Node node = configSection(root, "mission");
    MissionConfig parsed = config;
    parsed.team = get(node, "team", parsed.team);
    parsed.target = get(node, "target", parsed.target);
    parsed.planner_backend = get(node, "planner_backend", parsed.planner_backend);
    parsed.use_static_prior = get(node, "use_static_prior", parsed.use_static_prior);
    parsed.auto_start = get(node, "auto_start", parsed.auto_start);
    parsed.require_vio = get(node, "require_vio", parsed.require_vio);
    parsed.match_mode = get(node, "match_mode", parsed.match_mode);
    parsed.allow_blind_attack = get(node, "allow_blind_attack", parsed.allow_blind_attack);
    parsed.require_landing_vision = get(node, "require_landing_vision", parsed.require_landing_vision);
    parsed.start_delay = get(node, "start_delay", parsed.start_delay);
    parsed.takeoff_height = get(node, "takeoff_height", parsed.takeoff_height);
    parsed.cruise_speed = get(node, "cruise_speed", parsed.cruise_speed);
    parsed.cruise_acc = get(node, "cruise_acc", parsed.cruise_acc);
    parsed.standoff_distance = get(node, "standoff_distance", parsed.standoff_distance);
    parsed.base_standoff_distance = get(node, "base_standoff_distance", parsed.base_standoff_distance);
    parsed.base_observation_height = get(node, "base_observation_height", parsed.base_observation_height);
    parsed.attack_speed = get(node, "attack_speed", parsed.attack_speed);
    parsed.attack_acceleration = get(node, "attack_acceleration", parsed.attack_acceleration);
    parsed.body_half_height = get(node, "body_half_height", parsed.body_half_height);
    parsed.attack_height_tolerance = get(node, "attack_height_tolerance", parsed.attack_height_tolerance);
    parsed.attack_vertical_speed_tolerance =
      get(node, "attack_vertical_speed_tolerance", parsed.attack_vertical_speed_tolerance);
    parsed.max_attacks = get(node, "max_attacks", parsed.max_attacks);
    parsed.max_attempts = get(node, "max_attempts", parsed.max_attempts);
    parsed.match_duration = get(node, "match_duration", parsed.match_duration);
    parsed.return_reserve = get(node, "return_reserve", parsed.return_reserve);
    parsed.mission_timeout = get(node, "mission_timeout", parsed.mission_timeout);
    parsed.return_timeout = get(node, "return_timeout", parsed.return_timeout);
    parsed.search_timeout = get(node, "search_timeout", parsed.search_timeout);
    parsed.impact_acc_threshold = get(node, "impact_acc_threshold", parsed.impact_acc_threshold);
    parsed.soft_fence_margin = get(node, "soft_fence_margin", parsed.soft_fence_margin);
    parsed.hard_fence_margin = get(node, "hard_fence_margin", parsed.hard_fence_margin);
    parsed.ceiling = get(node, "ceiling", parsed.ceiling);
    parsed.body_radius = get(node, "body_radius", parsed.body_radius);
    parsed.brake_acc = get(node, "brake_acc", parsed.brake_acc);
    parsed.odom_timeout = get(node, "odom_timeout", parsed.odom_timeout);
    parsed.drone_entity_name = get(node, "drone_entity_name", parsed.drone_entity_name);
    parsed.outpost_phase_tolerance = get(node, "outpost_phase_tolerance", parsed.outpost_phase_tolerance);
    parsed.guidance_latency = get(node, "guidance_latency", parsed.guidance_latency);
    parsed.grid_resolution = get(node, "grid_resolution", parsed.grid_resolution);
    parsed.obstacle_margin = get(node, "obstacle_margin", parsed.obstacle_margin);
    parsed.wall_margin = get(node, "wall_margin", parsed.wall_margin);
    parsed.floor_margin = get(node, "floor_margin", parsed.floor_margin);
    // The node defaults plan_ceiling to the parsed ceiling, then keeps the lower one.
    parsed.plan_ceiling = get(node, "plan_ceiling", parsed.ceiling);

    if (parsed.planner_backend != "ego" && parsed.planner_backend != "astar") {return false;}
    if (parsed.team != "red" && parsed.team != "blue") {return false;}
    if (parsed.max_attacks < 0 || parsed.max_attempts < 1 ||
      !std::isfinite(parsed.mission_timeout) || !std::isfinite(parsed.return_timeout) ||
      parsed.mission_timeout <= 0 || parsed.return_timeout <= 0 ||
      !std::isfinite(parsed.match_duration) || !std::isfinite(parsed.return_reserve) ||
      parsed.return_reserve <= 0 || parsed.match_duration <= parsed.return_reserve) {
      return false;
    }
    config = parsed;
    return true;
  } catch (const std::exception &) {
    return false;
  }
}

// ------------------------------------------------------------ 构造/日志
Mission::Mission(const MissionConfig & config, FieldMap field)
: cfg_(config), field_(std::move(field))
{
  if (cfg_.planner_backend != "ego" && cfg_.planner_backend != "astar") {
    throw std::invalid_argument("planner_backend must be ego or astar");
  }
  if (cfg_.team != "red" && cfg_.team != "blue") {
    throw std::invalid_argument("team must be red or blue");
  }
  if (cfg_.max_attacks < 0 || cfg_.max_attempts < 1 ||
    !std::isfinite(cfg_.mission_timeout) || !std::isfinite(cfg_.return_timeout) ||
    cfg_.mission_timeout <= 0 || cfg_.return_timeout <= 0 ||
    !std::isfinite(cfg_.match_duration) || !std::isfinite(cfg_.return_reserve) ||
    cfg_.return_reserve <= 0 || cfg_.match_duration <= cfg_.return_reserve) {
    throw std::invalid_argument("Mission requires finite positive attack/attempt/time budgets");
  }

  if (std::abs(cfg_.plan_ceiling - cfg_.ceiling) > 1e-3) {
    Logf("plan_ceiling %.2f 与 ceiling %.2f 不一致，统一为较低的那个，避免先验证再裁剪",
      cfg_.plan_ceiling, cfg_.ceiling);
  }
  ceiling_ = std::min(cfg_.ceiling, cfg_.plan_ceiling);

  if (cfg_.target != "auto") {
    const Target * selected = field_.findTarget(cfg_.target);
    if (!selected || selected->team == cfg_.team ||
      (selected->kind != "base" && selected->kind != "outpost")) {
      throw std::invalid_argument(
        "target must be an enemy base/outpost ordinary armor: " + cfg_.target);
    }
  }

  GridConfig gc;
  gc.resolution = cfg_.grid_resolution;
  gc.obstacle_margin = cfg_.obstacle_margin;
  gc.wall_margin = cfg_.wall_margin;
  gc.floor_margin = cfg_.floor_margin;
  gc.ceiling = ceiling_;

  const auto t0 = std::chrono::steady_clock::now();
  FieldMap planning_field = field_;
  if (cfg_.planner_backend == "ego" && !cfg_.use_static_prior) {
    planning_field.obstacles.erase(
      std::remove_if(planning_field.obstacles.begin(), planning_field.obstacles.end(),
        [this](const Box & b) {return !field_.launchObstacle(b);}),
      planning_field.obstacles.end());
  }
  grid_.build(planning_field, gc);
  Logf("栅格地图 %dx%dx%d 构建耗时 %.2fs", grid_.size().x(), grid_.size().y(), grid_.size().z(),
    std::chrono::duration<double>(std::chrono::steady_clock::now() - t0).count());
}

void Mission::setLogCallback(std::function<void(const std::string &)> callback)
{
  log_cb_ = std::move(callback);
  has_log_cb_ = true;
  for (const auto & message : pending_logs_) {
    if (log_cb_) {log_cb_(message);}
  }
  pending_logs_.clear();
}

void Mission::Log(const std::string & message)
{
  if (has_log_cb_) {
    if (log_cb_) {log_cb_(message);}
    return;
  }
  pending_logs_.push_back(message);
}

void Mission::Logf(const char * format, ...)
{
  char buffer[1024];
  va_list args;
  va_start(args, format);
  std::vsnprintf(buffer, sizeof(buffer), format, args);
  va_end(args);
  Log(std::string(buffer));
}

void Mission::LogThrottled(double now, const char * key, double period, const char * format, ...)
{
  const auto it = last_logs_.find(key);
  if (it == last_logs_.end() || now - it->second >= period || now < it->second) {
    last_logs_[key] = now;
    char buffer[1024];
    va_list args;
    va_start(args, format);
    std::vsnprintf(buffer, sizeof(buffer), format, args);
    va_end(args);
    Log(std::string(buffer));
  }
}

// ------------------------------------------------------------ 接收回调
void Mission::onOdometry(double now_s, const OdometrySample & sample)
{
  now_ = now_s;
  have_now_ = true;
  odom_rx_ = now_s;
  const Vec3 p = sample.position;
  const Quat q = sample.orientation;
  const Vec3 vb = sample.body_linear_velocity;
  const double prev = last_odom_stamp_;
  if (!stampUsable(sample.stamp_s, now_s, prev, finiteVec(p) && finiteVec(vb), finiteQuat(q))) {
    odom_valid_ = false;
    return;
  }
  p_ = p;
  q_ = q.normalized();
  v_ = q_ * vb;
  last_odom_stamp_ = sample.stamp_s;
  have_odom_ = true;
  odom_valid_ = true;
}

void Mission::onEstimatorStatus(const EstimatorStatus & status)
{
  est_ = status;
  have_est_ = std::isfinite(status.position_std);
}

void Mission::onReferee(const RefereeStatus & status)
{
  ref_ = status;
  have_ref_ = true;
}

void Mission::onArmors(const ArmorDetectionArray & armors)
{
  const double t = armors.stamp_s;
  if (t <= 0.0) {return;}
  const double now = CurrentTime(t);
  const double age = now - t;
  if (age < -.05 || age > .3 || t <= last_match_) {return;}
  if (t - last_match_ > .3) {match_count_ = 0;}
  for (const auto & a : armors.armors) {
    if (!a.has_map_pose) {continue;}
    // 场景中的飞镖模块有同色灯条，但不属于无人机冲击目标。
    // 基地大装甲不能关联成小灯条板；颜色与已知类别也必须匹配目标。
    if (a.color != target_.team || (!a.kind.empty() && a.kind != target_.kind) ||
      a.armor_type != (target_.armor_type == "large" ? ArmorType::Large : ArmorType::Small)) {
      continue;
    }
    const Vec3 p = a.map_translation;
    if (!p.allFinite()) {continue;}
    const Quat orientation = a.map_rotation;
    if (state_ == State::SEARCH && finiteQuat(orientation)) {
      LogThrottled(t, "armor_assoc", 2.0,
        "装甲关联：地图残差 %.3fm，法向点积 %.2f，置信度 %.2f",
        (p - target_.position).norm(),
        (orientation.normalized() * Vec3::UnitX()).dot(target_.normal), a.confidence);
    }
    if (!finiteQuat(orientation) ||
      (orientation.normalized() * Vec3::UnitX()).dot(target_.normal) < .8) {
      continue;
    }
    if (target_.kind == "outpost" && std::abs(target_.spin_speed) > 1e-3) {
      Vec3 r = p - target_.position;
      r.z() = 0.0;
      if (std::abs(r.norm() - target_.radius) > 0.25 ||
        std::abs(p.z() - target_.position.z()) > 0.3) {
        continue;
      }
      UpdateOutpostPhase(t, std::atan2(r.y(), r.x()));
      last_match_ = t;
      ++match_count_;
      break;  // confirmation counts distinct image timestamps, not boxes
    } else if ((p - target_.position).norm() < .25) {
      // 固定前哨站与基地都使用实际板中心；SEARCH 会把该滤波值设为 aim_。
      // 仅增加 match_count 而不更新 aim_filtered_ 会在确认后把目标错误地改为原点。
      const double alpha = match_count_ == 0 ? 1.0 : 0.3;
      aim_filtered_ = alpha * p + (1 - alpha) * aim_filtered_;
      last_match_ = t;
      ++match_count_;
      break;
    }
  }
}

void Mission::onImpact(const ImpactEvent & impact)
{
  if (impact.striker_name == cfg_.drone_entity_name && impact.armor_name == target_.name &&
    impact.stamp_s >= attack_started_at_) {
    impact_flag_ = true;
  }
}

void Mission::onImu(const ImuReading & imu)
{
  const Vec3 a = imu.specific_force;
  const Vec3 w = imu.angular_velocity;
  landing_imu_still_ = a.allFinite() && w.allFinite() && w.norm() < .2 &&
    (a - q_.conjugate() * Vec3(0, 0, 9.81)).norm() < 1.5;
  landing_imu_stamp_ = imu.stamp_s;
  // 只用于判断已经接触并撤离，不作为裁判有效得分。
  if (state_ == State::ATTACK && a.allFinite() &&
    (a - q_.conjugate() * Vec3(0, 0, 9.81)).norm() > cfg_.impact_acc_threshold) {
    contact_guess_ = true;
  }
}

void Mission::onLanding(const LandingMeasurement & landing)
{
  if (!landing.has_error) {return;}
  const double now = CurrentTime(landing.stamp_s);
  const double age = now - landing.stamp_s;
  if (age < -.05 || age >= .3) {return;}
  const Vec3 observed = landing.error_body;
  if (!observed.allFinite() || std::hypot(observed.x(), observed.y()) >= .25 ||
    observed.z() <= .05 || observed.z() >= 1.0) {
    return;
  }
  const double dt = landing.stamp_s - landing_stamp_;
  if (have_landing_ && dt > 0 && dt < .3) {
    const Vec3 change = observed - landing_error_;
    const Vec3 velocity(-change.x() / dt, -change.y() / dt, change.z() / dt);
    if (velocity.norm() < 2.) {
      const double alpha = dt / (.15 + dt);
      landing_velocity_ = have_landing_velocity_ ?
        (1 - alpha) * landing_velocity_ + alpha * velocity : velocity;
      have_landing_velocity_ = true;
      const double bias_alpha = dt / (1. + dt);
      landing_velocity_bias_ =
        (1 - bias_alpha) * landing_velocity_bias_ + bias_alpha * (v_ - landing_velocity_);
    }
  } else {
    have_landing_velocity_ = false;
  }
  landing_error_ = observed;
  landing_stamp_ = landing.stamp_s;
  have_landing_ = true;
}

void Mission::onGrounded(double now_s, bool grounded)
{
  now_ = now_s;
  have_now_ = true;
  grounded_ = grounded;
  ground_stamp_ = now_s;
}

void Mission::onEgoStatus(const PlannerStatus & status)
{
  const double now = CurrentTime(status.stamp_s);
  const double age = now - status.stamp_s;
  if (age >= -.05 && age < .35) {
    ego_status_ = status;
    have_ego_status_ = true;
  }
}

void Mission::onEgoTrajectory(const LocalTrajectory & trajectory)
{
  if (cfg_.planner_backend != "ego" || !ego_navigation_ ||
    trajectory.request_id != ego_request_ || trajectory.revision <= ego_revision_) {
    return;
  }
  const double now = CurrentTime(trajectory.stamp_s);
  const double age = now - trajectory.stamp_s;
  if (age < -.05 || age > .3) {return;}
  SplineTrajectory candidate;
  if (!candidate.assign(trajectory)) {return;}
  Vec3 previous = candidate.position(0);
  if ((previous - p_).norm() > .5) {return;}
  const int samples = std::max(1, static_cast<int>(std::ceil(candidate.duration() / .02)));
  for (int i = 0; i <= samples; ++i) {
    const double t = candidate.duration() * i / samples;
    const Vec3 p = candidate.position(t), v = candidate.velocity(t), a = candidate.acceleration(t);
    if (!p.allFinite() || !v.allFinite() || !a.allFinite() ||
      v.norm() > cfg_.cruise_speed * 1.15 || a.norm() > cfg_.cruise_acc * 1.15 ||
      !grid_.lineFree(previous, p, .025)) {
      LogThrottled(now, "ego_traj_check", 1.0, "EGO 轨迹未通过任务层静态碰撞/运动约束校验");
      return;
    }
    previous = p;
  }
  ego_spline_ = std::move(candidate);
  ego_start_ = trajectory.stamp_s;
  ego_revision_ = trajectory.revision;
  have_ego_trajectory_ = true;
}

// ------------------------------------------------------------ 外部请求
void Mission::requestStart() {start_requested_ = true;}

void Mission::requestReturn() {return_requested_ = true;}

void Mission::triggerEstop() {estop_latched_ = true;}

void Mission::requestEstopReset() {estop_reset_ = true;}

// ------------------------------------------------------------ 辅助
double Mission::CurrentTime(double fallback) const
{
  return have_now_ ? now_ : fallback;
}

bool Mission::EgoReady(double now) const
{
  if (!have_ego_status_) {return false;}
  const double age = now - ego_status_.stamp_s;
  return ego_status_.ready && age >= -.05 && age < .35;
}

void Mission::FillEgoGoal(double now, MissionOutputs & outputs) const
{
  if (cfg_.planner_backend != "ego") {return;}
  outputs.ego_goal.stamp_s = now;
  outputs.ego_goal.request_id = ego_request_;
  outputs.ego_goal.active = ego_navigation_ &&
    (state_ == State::PLAN || state_ == State::CRUISE);
  outputs.ego_goal.position = standoff_pt_;
  outputs.ego_goal.tolerance = returning_ ? .40 : .20;
  // A brake during egress must not turn the authorized contact surface back
  // into an inescapable dynamic obstacle. Keep the same spatially bounded
  // permission while waiting to resume egress; all other obstacles still gate.
  if (state_ == State::ATTACK || state_ == State::EGRESS ||
    (state_ == State::BRAKE && resume_after_brake_ == State::EGRESS)) {
    const Vec3 center = BodyAim();
    const Vec3 axis = (standoff_pt_ - center).normalized();
    outputs.contact_goal.stamp_s = now;
    outputs.contact_goal.valid = true;
    outputs.contact_goal.center = center;
    outputs.contact_goal.axis = axis;
  }
}

void Mission::ReportStartupWait(const std::string & reason, double now)
{
  startup_info_ = reason;
  if (now - startup_log_ >= 5.0 || now < startup_log_) {
    Logf("等待起飞：%s（单调时间 %.2fs）", reason.c_str(), now);
    startup_log_ = now;
  }
}

// ------------------------------------------------------------ 目标
Vec3 Mission::BodyAim() const
{
  // 地图/PnP给的是板面中心，控制器跟踪的是机身中心。用桨保盒在末端
  // 近水平姿态下的支撑点补偿。不能跟随加速时的实时pitch抬高目标：
  // 位置环会追着抬高，姿态恢复后高度来不及下降，先碰到上方飞镖模块。
  const Eigen::Quaterniond impact_q(Eigen::AngleAxisd(
    std::atan2(-normal_.y(), -normal_.x()), Vec3::UnitZ()));
  const Vec3 n = impact_q.conjugate() * target_.normal;
  const Vec3 half(cfg_.body_radius, cfg_.body_radius, cfg_.body_half_height);
  Vec3 support = Vec3::Zero();
  for (int i = 0; i < 3; ++i) {
    if (std::abs(n[i]) > 0.10) {support[i] = std::copysign(half[i], n[i]);}
  }
  return aim_ + impact_q * support;
}

bool Mission::SelectTarget()
{
  const std::string enemy = cfg_.team == "red" ? "blue" : "red";
  const Target * best = nullptr;
  if (cfg_.target != "auto") {
    best = field_.findTarget(cfg_.target);
  } else {
    double best_score = -1e9;
    for (const auto & t : field_.targets) {
      if (t.team != enemy || t.kind != "base") {continue;}
      const Vec3 n(std::cos(t.normal_yaw), std::sin(t.normal_yaw), 0.0);
      const Vec3 s = t.position + n * cfg_.base_standoff_distance +
        Vec3(0, 0, cfg_.base_observation_height);
      if (grid_.occupied(s)) {continue;}
      const double score = n.dot((p_ - t.position).normalized()) - 0.02 * (p_ - s).norm();
      if (score > best_score) {
        best_score = score;
        best = &t;
      }
    }
  }
  if (!best) {return false;}
  target_ = *best;
  if (target_.kind == "outpost" && std::abs(target_.spin_speed) > 1e-3) {
    Vec3 d = p_ - target_.position;
    d.z() = 0.0;
    if (d.norm() < 1e-3) {d = Vec3::UnitX();}
    d.normalize();
    normal_ = d;
    aim_ = target_.position + d * target_.radius;
  } else {
    // 固定装甲，包括停转的前哨站：瞄准这块板自己的中心和法向，不从塔心外推。
    normal_ = Vec3(std::cos(target_.normal_yaw), std::sin(target_.normal_yaw), 0.0);
    aim_ = target_.position;
  }
  standoff_pt_ = BodyAim() +
    normal_ * (target_.kind == "base" ? cfg_.base_standoff_distance : cfg_.standoff_distance);
  if (target_.kind == "base") {standoff_pt_.z() += cfg_.base_observation_height;}
  // Observe upward-facing base armor from an elevated standoff. The terminal
  // axis connects that viewpoint to the compensated contact point in 3-D.
  Vec3 free_pt;
  if (grid_.nearestFree(standoff_pt_, free_pt, 0.6)) {standoff_pt_ = free_pt;}
  Logf("目标 %s：瞄准点 (%.2f %.2f %.2f)，待机点 (%.2f %.2f %.2f)", target_.name.c_str(),
    aim_.x(), aim_.y(), aim_.z(), standoff_pt_.x(), standoff_pt_.y(), standoff_pt_.z());
  return true;
}

// 前哨站相位估计：三块装甲 120° 均布，用装甲中心绕前哨站中心的方位角估计相位与角速度
void Mission::UpdateOutpostPhase(double t, double psi)
{
  const double sector = 2.0 * M_PI / 3.0;
  auto wrapSector = [&](double a) {
      a = std::fmod(a + sector / 2, sector);
      if (a < 0) {a += sector;}
      return a - sector / 2;
    };
  if (phase_t_ > 0 && t - phase_t_ < 0.3) {
    const double pred = phase_ + omega_ * (t - phase_t_);
    const double dpsi = wrapSector(psi - pred);
    const double dt = t - phase_t_;
    const double w_meas = omega_ + dpsi / std::max(dt, 1e-3);
    omega_ = 0.85 * omega_ + 0.15 * w_meas;
    phase_ = pred + 0.5 * dpsi;
  } else {
    phase_ = psi;
  }
  phase_t_ = t;
}

bool Mission::OutpostReady(double t) const
{
  if (t - phase_t_ > 0.3) {return false;}
  const double d_yaw = std::atan2(normal_.y(), normal_.x());
  if (std::abs(omega_) < 0.15) {
    return std::abs(std::remainder(d_yaw - phase_, 2 * M_PI / 3)) < 0.3;  // 已停转
  }
  const double t_go = (p_ - aim_).norm() / cfg_.attack_speed + cfg_.guidance_latency;
  const double pred = phase_ + omega_ * (t + t_go - phase_t_);
  return std::abs(std::remainder(d_yaw - pred, 2.0 * M_PI / 3.0)) < cfg_.outpost_phase_tolerance;
}

bool Mission::LocOk() const
{
  if (!cfg_.require_vio) {return have_est_ && est_.initialized;}
  return have_est_ && est_.initialized && est_.vio_ok && est_.source == "healthy";
}

std::string Mission::AllowPrefix() const
{
  if (state_ != State::ATTACK && state_ != State::EGRESS) {return "";}
  if (target_.kind == "outpost") {return target_.team + "_outpost";}
  if (target_.kind == "base") {return target_.team + "_base";}
  return "";
}

bool Mission::CommandCollision(const Vec3 & position) const
{
  const double floor = home_.z() - cfg_.body_half_height;
  const bool docking = state_ == State::LAND && returning_ && landing_aligned_ &&
    (position.head<2>() - home_.head<2>()).norm() < .12 &&
    position.z() >= floor + cfg_.body_half_height - .016;
  if (!docking) {return field_.inCollision(position, 0.0, AllowPrefix());}
  if (field_.inNoFly(position)) {return true;}
  const std::string support = cfg_.team + "_hangar";
  for (const auto & box : field_.obstacles) {
    // The 15 cm CAD occupancy voxels overestimate the deck top by 5 cm.
    // Permit only this robot's certified landing support, within the small
    // landing cylinder; energy structures and all other obstacles stay solid.
    if (box.name.rfind(support, 0) == 0 && box.max().z() <= floor + .1) {continue;}
    if (box.contains(position, 0.0)) {return true;}
  }
  return false;
}

// Leave only a static safety buffer at low speed, with physical geometry
// clearance increasing along the entire segment. Online obstacles still gate.
bool Mission::BeginBufferRecovery(double t)
{
  if (!grid_.occupied(p_) || v_.norm() > .15 || !EgoReady(t) || !ego_status_.motion_safe ||
    (q_ * Vec3::UnitZ()).z() < .995) {
    return false;
  }
  // Use the yawed box footprint, including corners and a centimetre of
  // extra clearance. Low-speed acceleration keeps recovery tilt below 3deg.
  const Vec3 half = Eigen::AngleAxisd(yawOf(q_), Vec3::UnitZ()).toRotationMatrix().cwiseAbs() *
    Vec3(cfg_.body_radius, cfg_.body_radius, cfg_.body_half_height) + Vec3::Constant(.01);
  auto clearance = [&](const Vec3 & p) {
      if (!field_.insideField(p, .45, ceiling_) ||
        field_.inNoFly(p, half.head<2>().maxCoeff())) {
        return -1.;
      }
      double distance = 1e3;
      for (const auto & box : field_.obstacles) {
        const Vec3 delta =
          (box.min() - half - p).cwiseMax(p - box.max() - half).cwiseMax(Vec3::Zero());
        distance = std::min(distance, delta.norm());
      }
      return distance;
    };
  const double initial = clearance(p_);
  if (initial < .001) {return false;}
  Vec3 best;
  double score = 1e3;
  for (int x = -4; x <= 4; ++x) {
    for (int y = -4; y <= 4; ++y) {
      for (int z = -2; z <= 2; ++z) {
        const Vec3 end = p_ + Vec3(x, y, z) * .1;
        const double length = (end - p_).norm();
        if (length < .1 || length > .45 || length >= score || grid_.occupied(end)) {continue;}
        bool safe = true, left_buffer = false;
        for (double u = 0; u <= 1.001; u += .04) {
          const Vec3 at = p_ + (end - p_) * u;
          const double space = clearance(at);
          if (space < initial - .0001 || space < .001 || (left_buffer && grid_.occupied(at))) {
            safe = false;
            break;
          }
          if (!grid_.occupied(at)) {left_buffer = true;}
        }
        if (safe) {
          best = end;
          score = length;
        }
      }
    }
  }
  if (score > .45) {return false;}
  MinSnapTrajectory recovery;
  if (!recovery.generate({p_, best}, Vec3::Zero(), Vec3::Zero(), Vec3::Zero(), .2, .5)) {
    return false;
  }
  traj_ = std::move(recovery);
  traj_t0_ = t;
  hold_ = best;
  ego_navigation_ = have_ego_trajectory_ = false;
  state_ = State::RECOVER;
  Logf("静态缓冲区恢复：%.2fm，速度上限0.2m/s，实体净空%.2fm", score, initial);
  return true;
}

bool Mission::LandingFresh(double t) const
{
  const double age = t - landing_stamp_;
  return have_landing_ && age >= -.05 && age < .3;
}

bool Mission::QuotaReached() const
{
  return cfg_.max_attacks > 0 && attacks_ >= cfg_.max_attacks;
}

void Mission::BeginReturn(double t, const std::string & outcome)
{
  if (returning_) {return;}
  outcome_ = outcome;
  returning_ = true;
  return_started_ = t;
  landing_aligned_ = false;
  touchdown_since_ = -1;
  aim_ = home_;
  standoff_pt_ = home_ + Vec3(0, 0, cfg_.takeoff_height);
  hold_ = p_;
  ego_navigation_ = have_ego_trajectory_ = false;
  resume_after_brake_ = State::PLAN;
  state_ = v_.norm() > .15 ? State::BRAKE : State::PLAN;
  Logf("返航：%s，使用同一局部规划器回机库", outcome.c_str());
}

void Mission::BeginAttack(double t)
{
  ++attempts_;
  impact_flag_ = false;
  contact_guess_ = false;
  approach_ready_ = false;
  had_speed_ = false;
  peak_closing_ = 0.0;
  attack_started_at_ = t;
  attack_counted_ = false;
  attempt_resolved_ = false;
  state_ = State::ATTACK;
}

double Mission::YawToward(const Vec3 & target, double t)
{
  const double desired = std::atan2(target.y() - p_.y(), target.x() - p_.x());
  const double dt = last_yaw_t_ > 0 ? std::clamp(t - last_yaw_t_, 0.0, 0.1) : 0.02;
  last_yaw_t_ = t;
  const double err = wrapPi(desired - yaw_sp_);
  yaw_sp_ = wrapPi(yaw_sp_ + std::clamp(err, -1.5 * dt, 1.5 * dt));
  return yaw_sp_;
}

void Mission::Estop()
{
  estop_latched_ = true;
  start_requested_ = false;
  state_ = State::ESTOP;
}

const std::string & Mission::stateName() const
{
  return stateNameOf(state_);
}

// ------------------------------------------------------------ 主循环
MissionOutputs Mission::step(double now_s)
{
  MissionOutputs out;
  out.setpoint.stamp_s = now_s;
  out.setpoint.position = p_;
  out.setpoint.yaw = yaw_sp_;

  now_ = now_s;
  have_now_ = true;

  // 世界重置/时间回退：丢弃 EGO 异步状态和所有任务进度，先停桨。
  if (last_now_ >= 0.0 && now_s - last_now_ < -1e-3) {
    last_now_ = now_s;
    last_odom_stamp_ = -1.0;
    if (cfg_.planner_backend == "ego") {
      ego_navigation_ = have_ego_trajectory_ = have_ego_status_ = false;
      ++ego_request_;
      state_ = State::IDLE;
      returning_ = return_requested_ = landing_aligned_ = have_landing_ = have_landing_velocity_ = false;
      landing_velocity_bias_.setZero();
      attempts_ = attacks_ = consecutive_misses_ = 0;
      touchdown_since_ = -1;
      outcome_ = "world_reset";
      ready_since_ = -1;
      out.arm = false;
      FillEgoGoal(now_s, out);
    }
    out.estop = estop_latched_;
    out.state.stamp_s = now_s;
    out.state.state = stateNameOf(state_);
    out.state.target = target_.name;
    out.state.distance_to_target = static_cast<float>((p_ - aim_).norm());
    out.state.info = startup_info_;
    return out;
  }
  last_now_ = now_s;

  if (estop_latched_ && state_ != State::ESTOP) {Estop();}
  if (!have_odom_) {
    out.arm = false;
    ReportStartupWait("等待有效里程计", now_s);
    out.estop = estop_latched_;
    out.state.stamp_s = now_s;
    out.state.state = stateNameOf(state_);
    out.state.target = target_.name;
    out.state.distance_to_target = static_cast<float>((p_ - aim_).norm());
    out.state.info = startup_info_;
    return out;
  }

  const double t = now_s;
  const double odom_age = t - last_odom_stamp_;
  const double odom_receive_age = t - odom_rx_;
  const bool odom_ok = odom_valid_ &&
    (odom_age < cfg_.odom_timeout && odom_receive_age < cfg_.odom_timeout);

  if (state_ != prev_state_) {
    Logf("状态 %s -> %s", stateNameOf(prev_state_).c_str(), stateNameOf(state_).c_str());
    prev_state_ = state_;
    state_t0_ = t;
    if (state_ == State::PLAN || state_ == State::BRAKE || state_ == State::IDLE ||
      state_ == State::LAND_ALIGN) {
      ego_navigation_ = have_ego_trajectory_ = false;
      brake_hold_set_ = false;
    }
  }
  const double ts = t - state_t0_;
  const bool flying = state_ != State::IDLE && state_ != State::DONE && state_ != State::ESTOP;

  if (estop_latched_) {
    if (estopRelease(true, estop_reset_, false) && state_ == State::ESTOP) {
      estop_latched_ = false;
      estop_reset_ = false;
      state_ = State::IDLE;
    } else if (state_ != State::ESTOP) {
      Estop();
    }
  } else {
    estop_reset_ = false;
  }

  // 安全监控。odom 断流时不能直接 return，否则保护逻辑也不再跑。
  if (flying && state_ != State::ARMING && state_ != State::ESTOP) {
    const double hard_xy = std::max(
      cfg_.hard_fence_margin,
      cfg_.body_radius + (have_est_ ? static_cast<double>(est_.position_std) : 0.05));
    if (!field_.insideField(p_, hard_xy, ceiling_ + 0.15) || field_.inNoFly(p_)) {
      Logf("越过硬围栏或禁区 (%.2f %.2f %.2f)，紧急停桨", p_.x(), p_.y(), p_.z());
      Estop();
    } else if (!odom_ok) {
      LogThrottled(t, "odom_break", 1.0, "里程计断流，按最后位置受控降落");
      outcome_ = "odometry_timeout";
      land_xy_ = p_;
      state_ = State::LAND;
    } else if (cfg_.require_vio && !LocOk() && state_ != State::LAND &&
      state_ != State::TAKEOFF) {
      if (++vio_bad_ > 50) {
        Logf("VIO 失效超过 1s，原地降落，不回退真值");
        outcome_ = "localization_lost";
        land_xy_ = p_;
        state_ = State::LAND;
      }
    } else {
      vio_bad_ = 0;
    }
  }

  if (cfg_.planner_backend == "ego" && flying && odom_ok && state_ != State::ARMING &&
    state_ != State::LAND && state_ != State::LAND_ALIGN && state_ != State::ESTOP &&
    state_ != State::BRAKE) {
    const bool blocked = state_ == State::CRUISE &&
      ego_status_.request_id == ego_request_ && ego_status_.blocked;
    if (!EgoReady(t) || !ego_status_.motion_safe || blocked) {
      LogThrottled(t, "nav_guard", 1.0, "局部导航保护，刹停：%s", ego_status_.reason.c_str());
      resume_after_brake_ = state_ == State::TAKEOFF ? State::TAKEOFF :
        (state_ == State::ATTACK || state_ == State::EGRESS) ? State::EGRESS : State::PLAN;
      hold_ = p_;
      state_ = State::BRAKE;
      ego_navigation_ = have_ego_trajectory_ = false;
      brake_hold_set_ = false;
    }
  }

  if (flying && state_ != State::ARMING && state_ != State::TAKEOFF &&
    state_ != State::LAND && state_ != State::LAND_ALIGN && state_ != State::ESTOP) {
    if (cfg_.match_mode && !returning_ && !return_requested_) {
      const double ref_age = have_ref_ ? t - ref_.stamp_s : 1e3;
      if (ref_age < -.05 || ref_age > .5) {
        return_requested_ = true;
        outcome_ = "referee_timeout";
      } else if (ref_.phase != "match" || !ref_.flight_permitted) {
        return_requested_ = true;
        outcome_ = "match_stopped";
      } else if (ref_.match_time >= cfg_.match_duration - cfg_.return_reserve) {
        return_requested_ = true;
        outcome_ = "match_return_reserve";
      } else if ((target_.kind == "base" &&
        (target_.team == "red" ? ref_.red_base_hp : ref_.blue_base_hp) <= 0) ||
        (target_.kind == "outpost" &&
        (target_.team == "red" ? ref_.red_outpost_hp : ref_.blue_outpost_hp) <= 0)) {
        return_requested_ = true;
        outcome_ = "target_destroyed";
      }
    }
    if (!returning_ && (return_requested_ || t - mission_started_ > cfg_.mission_timeout)) {
      if (!return_requested_) {
        outcome_ = "mission_timeout";
      } else if (outcome_ == "running") {
        outcome_ = "operator_return";
      }
      return_requested_ = true;
      if (state_ == State::ATTACK || state_ == State::EGRESS) {
        state_ = State::EGRESS;
      } else {
        BeginReturn(t, outcome_);
      }
    }
    if (returning_ && t - return_started_ > cfg_.return_timeout) {
      outcome_ = "return_timeout";
      land_xy_ = p_;
      state_ = State::LAND;
    }
  }

  Vec3 pos = hold_, vel = Vec3::Zero(), acc = Vec3::Zero();
  double yaw = yaw_sp_;

  switch (state_) {
    case State::IDLE: {
        hold_ = p_;
        pos = p_;
        yaw_sp_ = yaw = yawOf(q_);
        const bool phase_ok = have_ref_ && ref_.flight_permitted && ref_.hangar_released;
        const bool local_ready = cfg_.planner_backend != "ego" ||
          (EgoReady(t) && ego_status_.motion_safe);
        const bool ready = phase_ok && LocOk() && odom_ok && local_ready;
        if (ready && ready_since_ < 0) {ready_since_ = t;}
        if (!ready) {ready_since_ = -1;}
        if (ready && (start_requested_ || (cfg_.auto_start && t - ready_since_ > cfg_.start_delay))) {
          home_ = p_;
          home_yaw_ = yawOf(q_);
          mission_started_ = t;
          attacks_ = attempts_ = consecutive_misses_ = 0;
          returning_ = false;
          return_requested_ = false;
          outcome_ = "running";
          state_ = State::ARMING;
        }
        if (state_ == State::IDLE) {
          if (!have_ref_) {
            ReportStartupWait("等待裁判状态", t);
          } else if (!phase_ok) {
            ReportStartupWait("等待裁判飞行许可和机库放行", t);
          } else if (!LocOk()) {
            ReportStartupWait("等待定位初始化/健康估计", t);
          } else if (!odom_ok) {
            ReportStartupWait("等待新鲜有效的里程计", t);
          } else if (!local_ready) {
            ReportStartupWait("等待 EGO 新鲜深度地图与采样时刻 TF", t);
          } else if (!cfg_.auto_start && !start_requested_) {
            ReportStartupWait("自动起飞关闭，等待 mission/start", t);
          } else {
            ReportStartupWait("条件已满足，倒计时 " +
              std::to_string(std::max(0.0, cfg_.start_delay - (t - ready_since_))) + " 仿真秒", t);
          }
        }
        break;
      }
    case State::ARMING:
      pos = home_;
      if (cfg_.planner_backend == "ego" && !EgoReady(t)) {
        state_ = State::IDLE;
        break;
      }
      if (ts > 1.0) {
        MinSnapTrajectory cand;
        if (!cand.generate({home_, home_ + Vec3(0, 0, cfg_.takeoff_height)}, Vec3::Zero(),
          Vec3::Zero(), Vec3::Zero(), 1.0, 2.0)) {
          Logf("起飞轨迹生成失败，保持锁定");
          state_ = State::IDLE;
        } else {
          traj_ = std::move(cand);
          traj_t0_ = t;
          state_ = State::TAKEOFF;
        }
      }
      break;
    case State::TAKEOFF: {
        if (!traj_.valid()) {
          state_ = State::IDLE;
          break;
        }
        const auto st = traj_.sample(t - traj_t0_);
        pos = st.p;
        vel = st.v;
        acc = st.a;
        // 起飞位置误差15cm时仍可能处在机库的膨胀避障区；锁步下不能
        // 按轨迹时间到期就提前规划，否则几次快速失败会直接触发降落。
        if (t - traj_t0_ > traj_.duration() && (p_ - st.p).norm() < 0.05 &&
          v_.norm() < 0.05 && !grid_.occupied(p_)) {
          hold_ = st.p;
          state_ = State::PLAN;
        }
        break;
      }
    case State::PLAN: {
        pos = hold_;
        vel.setZero();
        acc.setZero();
        if (ts < 0.2) {break;}
        if (cfg_.planner_backend == "ego" && BeginBufferRecovery(t)) {break;}
        if (!returning_ && QuotaReached()) {
          BeginReturn(t, "contact_completed");
          break;
        }
        // A return command can arrive while still above the departure pad.
        // EGO correctly refuses to generate a zero-length spline; recognize
        // an already reached goal here rather than waiting for that spline.
        if (returning_ && (p_ - standoff_pt_).norm() < .45 && v_.norm() < .2 &&
          (cfg_.planner_backend != "ego" || (EgoReady(t) && ego_status_.motion_safe))) {
          hold_ = standoff_pt_;
          state_ = State::LAND_ALIGN;
          break;
        }
        if (cfg_.planner_backend == "ego") {
          if (!ego_navigation_) {
            if (!returning_ && !SelectTarget()) {break;}
            ego_navigation_ = true;
            have_ego_trajectory_ = false;
            ego_revision_ = 0;
            ++ego_request_;
          }
          if ((p_ - standoff_pt_).norm() < (returning_ ? .45 : .25) && v_.norm() < .2 &&
            grid_.lineFree(p_, standoff_pt_, .025) && EgoReady(t) && ego_status_.motion_safe) {
            hold_ = standoff_pt_;
            if (returning_) {
              state_ = State::LAND_ALIGN;
            } else {
              match_count_ = 0;
              state_ = (target_.kind == "outpost" && std::abs(target_.spin_speed) > 1e-3) ?
                State::OUTPOST_WAIT : State::SEARCH;
            }
            break;
          }
          if (have_ego_trajectory_ && EgoReady(t) &&
            ego_status_.request_id == ego_request_ && !ego_status_.blocked) {
            state_ = State::CRUISE;
            Logf("EGO 轨迹通过校验，进入巡航；在线地图版本 %llu",
              static_cast<unsigned long long>(ego_status_.map_revision));
          }
          break;
        }
        if (!returning_ && !SelectTarget()) {
          LogThrottled(t, "plan_target", 2.0, "没有可用目标");
          break;
        }
        std::vector<Vec3> raw;
        MinSnapTrajectory cand;
        const bool path_ok = astar(grid_, p_, standoff_pt_, raw);
        bool ok = path_ok;
        if (ok) {
          path_ = simplifyPath(grid_, raw);
          const Vec3 v0 = v_;
          const Vec3 a0 = Vec3::Zero();
          ok = cand.generateSafe(grid_, path_, v0, a0, Vec3::Zero(),
            cfg_.cruise_speed, cfg_.cruise_acc);
          if (!ok) {
            ok = cand.generateSafe(grid_, path_, v0, a0, Vec3::Zero(),
              0.6 * cfg_.cruise_speed, cfg_.cruise_acc);
          }
        }
        if (!ok || !cand.valid()) {
          ++plan_fail_;
          Logf("规划失败（第 %d 次，%s），位置 (%.2f %.2f %.2f)，速度 %.2f m/s，不进入巡航",
            plan_fail_, path_ok ? "轨迹校验未通过" : "无可用路径",
            p_.x(), p_.y(), p_.z(), v_.norm());
          if (v_.norm() > 0.2) {
            state_ = State::BRAKE;
          } else if (plan_fail_ > 8) {
            land_xy_ = p_;
            state_ = State::LAND;
          }
          break;
        }
        standoff_pt_ = cand.waypoints().back();
        traj_ = std::move(cand);
        plan_fail_ = 0;
        Logf("规划完成：轨迹 %.2fs，峰值速度 %.2f", traj_.duration(), traj_.peakSpeed());
        traj_t0_ = t;
        state_ = State::CRUISE;
        break;
      }
    case State::BRAKE: {
        const double sp = v_.norm();
        // Hold one spatial anchor throughout braking. A setpoint recomputed
        // from p+v*dt each tick follows vertical drift indefinitely, especially
        // after repeated contacts. Keep position feedback and taper inertial
        // deceleration near zero speed rather than applying a constant step.
        if (!brake_hold_set_) {
          hold_ = p_;
          brake_hold_set_ = true;
        }
        pos = hold_;
        vel.setZero();
        acc.setZero();
        if (sp < 0.15) {
          if (cfg_.planner_backend != "ego" || (EgoReady(t) && ego_status_.motion_safe)) {
            if (resume_after_brake_ == State::TAKEOFF) {
              const Vec3 goal = home_ + Vec3(0, 0, cfg_.takeoff_height);
              if ((p_ - goal).norm() < .05 && traj_.valid()) {
                traj_t0_ = t - traj_.duration();
                state_ = State::TAKEOFF;
              } else {
                MinSnapTrajectory resumed;
                if (resumed.generate({p_, goal}, v_, Vec3::Zero(), Vec3::Zero(), 1., 2.)) {
                  traj_ = std::move(resumed);
                  traj_t0_ = t;
                  state_ = State::TAKEOFF;
                } else {
                  outcome_ = "takeoff_recovery_failed";
                  land_xy_ = p_;
                  state_ = State::LAND;
                }
              }
            } else {
              state_ = resume_after_brake_;
            }
            resume_after_brake_ = State::PLAN;
          }
        } else {
          acc = -v_ * std::min(2., cfg_.brake_acc / sp);
        }
        break;
      }
    case State::RECOVER: {
        const auto sample = traj_.sample(t - traj_t0_);
        pos = sample.p;
        vel = sample.v;
        acc = sample.a;
        if (t - traj_t0_ > traj_.duration() && (p_ - hold_).norm() < .05 && v_.norm() < .1) {
          state_ = State::PLAN;
        } else if (ts > 8) {
          hold_ = p_;
          state_ = State::BRAKE;
        }
        break;
      }
    case State::CRUISE: {
        if (cfg_.planner_backend == "ego") {
          const double elapsed = t - ego_start_;
          if (!have_ego_trajectory_ || !ego_spline_.valid() ||
            elapsed < -.05 || elapsed > ego_spline_.duration() + .25) {
            hold_ = p_;
            state_ = State::BRAKE;
            break;
          }
          pos = ego_spline_.position(elapsed);
          vel = ego_spline_.velocity(elapsed);
          acc = ego_spline_.acceleration(elapsed);
          // Face the travel direction so the forward depth camera observes the corridor.
          const Vec3 direction(vel.x(), vel.y(), 0);
          yaw = YawToward(direction.norm() > .15 ? p_ + direction : aim_, t);
          if ((p_ - standoff_pt_).norm() < (returning_ ? .45 : .25) && v_.norm() < .2) {
            hold_ = standoff_pt_;
            match_count_ = 0;
            state_ = returning_ ? State::LAND_ALIGN :
              (target_.kind == "outpost" && std::abs(target_.spin_speed) > 1e-3) ?
              State::OUTPOST_WAIT : State::SEARCH;
          }
          break;
        }
        if (!traj_.valid()) {
          state_ = State::BRAKE;
          break;
        }
        const auto st = traj_.sample(t - traj_t0_);
        pos = st.p;
        vel = st.v;
        acc = st.a;
        yaw = YawToward(aim_, t);
        if (t - traj_t0_ > traj_.duration() && (p_ - standoff_pt_).norm() < 0.3) {
          hold_ = standoff_pt_;
          match_count_ = 0;
          state_ = returning_ ? State::LAND_ALIGN :
            (target_.kind == "outpost" && std::abs(target_.spin_speed) > 1e-3) ?
            State::OUTPOST_WAIT : State::SEARCH;
        }
        break;
      }
    case State::SEARCH: {
        pos = standoff_pt_;
        yaw = YawToward(aim_, t);
        const bool fresh = match_count_ >= 5 && t - last_match_ < 0.3;
        const bool aligned = (p_ - standoff_pt_).norm() < 0.12 && v_.norm() < 0.25 &&
          std::abs(p_.z() - standoff_pt_.z()) < cfg_.attack_height_tolerance &&
          std::abs(v_.z()) < cfg_.attack_vertical_speed_tolerance;
        LogThrottled(t, "search_wait", 1.0,
          "等待接近：视觉=%d/5 新鲜=%d 对中=%d 位置误差=%.3fm 高度误差=%.3fm 垂速=%.3fm/s",
          match_count_, fresh ? 1 : 0, aligned ? 1 : 0, (p_ - standoff_pt_).norm(),
          std::abs(p_.z() - standoff_pt_.z()), v_.z());
        if (fresh && LocOk() && aligned && ts > 0.5) {
          aim_ = aim_filtered_;
          BeginAttack(t);
        } else if (ts > cfg_.search_timeout) {
          if (cfg_.allow_blind_attack && LocOk() && aligned) {
            Logf("未识别到装甲，按场地地图先验位置盲打");
            BeginAttack(t);
          } else if (!cfg_.allow_blind_attack) {
            BeginReturn(t, "target_not_confirmed");
          }
        }
        break;
      }
    case State::OUTPOST_WAIT:
      pos = hold_;
      yaw = YawToward(target_.position, t);
      if (match_count_ >= 5 && LocOk() && OutpostReady(t) && t - last_match_ < 0.3) {
        Logf("前哨站相位就绪 omega=%.2f rad/s，出击", omega_);
        BeginAttack(t);
      } else if (ts > 15.0) {
        Logf("前哨站相位等待超时，不出击");
        BeginReturn(t, "outpost_phase_timeout");
      }
      break;
    case State::ATTACK: {
        // 末端导引：沿装甲法向直线逼近，侧向误差由位置环消除，速度前馈 = -n * v_attack
        if ((target_.kind != "outpost" || std::abs(target_.spin_speed) < 1e-3) &&
          t - last_match_ < 0.2 && (p_ - aim_).norm() > 0.6) {
          aim_ = 0.7 * aim_ + 0.3 * aim_filtered_;
        }
        const Vec3 center = BodyAim();
        const Vec3 axis = (standoff_pt_ - center).normalized();
        const double s = (p_ - center).dot(axis);
        const double closing = -v_.dot(axis);
        // 先退到 1.2 m 外，并且本次接近速度超过 1 m/s，才承认撞击。
        // 否则贴在装甲上的残余接触会被记成下一次攻击，三次后就降落。
        if (s > 1.2) {approach_ready_ = true;}
        if (approach_ready_ && closing > peak_closing_) {peak_closing_ = closing;}
        if (approach_ready_ && closing > 1.0) {had_speed_ = true;}
        const double run = std::max(0.0, (p_ - center).dot(axis));
        const double speed = std::min(cfg_.attack_speed,
          cfg_.attack_acceleration * std::max(0.0, ts));
        // 沿接近方向只使用速度环；位置环只消除横向/高度误差。
        // 前移carrot再叠加同速前馈会额外加速，随后猛抬头并掉高。
        pos = center + axis * run;
        vel = -axis * speed;
        if (speed < cfg_.attack_speed) {acc = -axis * cfg_.attack_acceleration;}
        yaw = std::atan2(-normal_.y(), -normal_.x());
        yaw_sp_ = yaw;
        const bool hit = had_speed_ && impact_flag_;
        const bool obstructed = had_speed_ && contact_guess_;
        if (hit || obstructed || s < -0.12 || ts > 6.0) {
          if (hit) {
            ++attacks_;
            consecutive_misses_ = 0;
            attack_counted_ = true;
            Logf("第 %d 次目标装甲接触 %s（非裁判得分）：法向距离 %.2f m，接近速度 %.2f m/s",
              attacks_, target_.name.c_str(), s, peak_closing_);
          } else {
            Logf("结束本次接近（法向 %.2f m，接近速度 %.2f m/s），撤离并等待目标装甲接触事件",
              s, closing);
          }
          contact_guess_ = false;
          state_ = State::EGRESS;
        }
        break;
      }
    case State::EGRESS: {
        // 接触传感器在接触结束时才发事件；IMU先触发撤离时，仍接收本次匹配装甲的迟到事件。
        if (had_speed_ && impact_flag_ && !attack_counted_) {
          ++attacks_;
          consecutive_misses_ = 0;
          attack_counted_ = true;
          Logf("第 %d 次目标装甲接触 %s（撤离后收到接触事件，非裁判得分）",
            attacks_, target_.name.c_str());
        }
        // 撤离也沿线做速度导引，避免把数米的位置阶跃交给位置环而猛倾斜掉高。
        const Vec3 axis = (standoff_pt_ - BodyAim()).normalized();
        const double retreat = std::max(0.0, (standoff_pt_ - p_).dot(axis));
        pos = standoff_pt_ - axis * retreat;
        const double retreat_speed = std::min({1.2,
          cfg_.attack_acceleration * std::max(0.0, ts),
          std::sqrt(2.0 * cfg_.attack_acceleration * retreat)});
        vel = axis * retreat_speed;
        if (retreat < 0.15) {
          pos = standoff_pt_;
          vel.setZero();
        }
        yaw = std::atan2(-normal_.y(), -normal_.x());
        if ((p_ - standoff_pt_).norm() < 0.15 && v_.norm() < 0.3) {
          if (!attempt_resolved_) {
            if (!attack_counted_) {++consecutive_misses_;}
            attempt_resolved_ = true;
          }
          if (QuotaReached() || consecutive_misses_ >= cfg_.max_attempts || return_requested_) {
            BeginReturn(t, QuotaReached() ? "contact_completed" :
              (return_requested_ ? outcome_ : "attempts_exhausted"));
          } else {
            hold_ = standoff_pt_;
            match_count_ = 0;
            last_match_ = -1e9;
            state_ = State::SEARCH;
          }
        }
        break;
      }
    case State::LAND_ALIGN: {
        pos = standoff_pt_;
        yaw = YawToward(p_ + Vec3(std::cos(home_yaw_), std::sin(home_yaw_), 0), t);
        const bool visual = LandingFresh(t);
        if (visual) {
          pos.x() = p_.x() + std::clamp(landing_error_.x(), -.12, .12);
          pos.y() = p_.y() + std::clamp(landing_error_.y(), -.12, .12);
          pos.z() = p_.z() +
            std::clamp(cfg_.takeoff_height + cfg_.body_half_height - landing_error_.z(), -.12, .12);
          if (have_landing_velocity_) {vel = landing_velocity_bias_;}
          land_xy_ = Vec3(p_.x() + landing_error_.x(), p_.y() + landing_error_.y(), home_.z());
        }
        const double align_speed = visual && have_landing_velocity_ ?
          (v_ - landing_velocity_bias_).norm() : v_.norm();
        if ((visual || (!cfg_.require_landing_vision &&
          (p_.head<2>() - home_.head<2>()).norm() < .12)) &&
          align_speed < .1 &&
          (!visual || (have_landing_velocity_ && landing_error_.head<2>().norm() < .025))) {
          land_xy_ = visual ? land_xy_ : home_;
          landing_aligned_ = true;
          state_ = State::LAND;
        } else if (ts > 15) {
          // Loss of a landing target is not permission to descend blindly onto
          // the small hangar. Hold above it and report the failed alignment.
          outcome_ = "landing_target_unavailable";
        }
        break;
      }
    case State::LAND: {
        const bool home_landing = returning_ && landing_aligned_;
        const bool visual = LandingFresh(t);
        pos = land_xy_;
        pos.z() = p_.z();
        const double terrain = home_landing ? home_.z() - cfg_.body_half_height :
          field_.terrainHeight(land_xy_.x(), land_xy_.y(), p_.z() - .05);
        const double height = home_landing && visual ?
          landing_error_.z() - cfg_.body_half_height :
          p_.z() - terrain - cfg_.body_half_height;
        // Keep relative visual centering whenever visible, including after
        // map-frame corrections. Only the final 8 cm may use the held point.
        const double observation_age = t - landing_stamp_;
        const bool relative_velocity =
          have_landing_velocity_ && observation_age >= 0 && observation_age < 1.;
        const double lateral_speed = relative_velocity ?
          (v_ - landing_velocity_bias_).head<2>().norm() : v_.head<2>().norm();
        const bool centered = landing_error_.head<2>().norm() < .02 && lateral_speed < .06;
        const bool descend = !home_landing || !cfg_.require_landing_vision ||
          (centered && (visual || (height < .08 && relative_velocity)));
        if (home_landing && relative_velocity) {
          // Cancel global VIO velocity bias in the image-servo loop. Pad
          // relative motion supplies damping; fresh odom is still required.
          vel = landing_velocity_bias_;
          if (!visual) {
            pos.x() = p_.x() + landing_error_.x();
            pos.y() = p_.y() + landing_error_.y();
          }
        }
        if (home_landing && visual) {
          land_xy_.x() = p_.x() + std::clamp(landing_error_.x(), -.08, .08);
          land_xy_.y() = p_.y() + std::clamp(landing_error_.y(), -.08, .08);
          pos.x() = land_xy_.x();
          pos.y() = land_xy_.y();
        }
        if (descend) {
          const double speed = height > .18 ? .15 : .08;
          // With a pad in view, control relative height; a biased global
          // height must not command a climb during the last descent.
          // A moving relative setpoint may overshoot below the deck before
          // the body reaches it. Bound it to the same 15 mm contact allowance
          // used by CommandCollision; otherwise that guard substitutes the
          // old hover point and repeatedly commands a climb during landing.
          const double descent_z = home_landing && visual ?
            p_.z() - std::clamp(height + .015, .015, .12) : p_.z() - .12;
          pos.z() = std::max(terrain + cfg_.body_half_height - .015, descent_z);
          vel.z() = home_landing && relative_velocity ?
            landing_velocity_bias_.z() - speed : -speed;
        }
        const double imu_age = t - landing_imu_stamp_;
        const bool pad_settled = home_landing && have_landing_velocity_ &&
          observation_age >= 0 && observation_age < 2 &&
          (v_ - landing_velocity_bias_).head<2>().norm() < .08 &&
          landing_imu_still_ && imu_age >= 0 && imu_age < .1;
        const bool supported = grounded_ && (t - ground_stamp_) < .3 &&
          (pad_settled || (std::abs(v_.z()) < .08 && v_.head<2>().norm() < .08));
        if (supported) {
          if (touchdown_since_ < 0) {touchdown_since_ = t;}
        } else {
          touchdown_since_ = -1;
        }
        if (touchdown_since_ >= 0 && t - touchdown_since_ > .4) {
          Logf("物理接地确认，停桨；任务结果：%s", outcome_.c_str());
          state_ = State::DONE;
        }
        break;
      }
    case State::DONE:
    case State::ESTOP:
      pos = p_;
      vel.setZero();
      acc.setZero();
      break;
  }

  const double pos_std = have_est_ ? static_cast<double>(est_.position_std) : 0.1;
  const double predict = cfg_.body_radius + pos_std + v_.norm() * cfg_.guidance_latency +
    v_.squaredNorm() / (2.0 * std::max(cfg_.brake_acc, 0.5));
  const double lx = field_.length / 2 - std::max(cfg_.soft_fence_margin, predict);
  const double ly = field_.width / 2 - std::max(cfg_.soft_fence_margin, predict);
  if (flying) {
    if (pos.x() > lx) {
      pos.x() = lx;
      vel.x() = std::min(vel.x(), 0.0);
      acc.x() = std::min(acc.x(), 0.0);
    }
    if (pos.x() < -lx) {
      pos.x() = -lx;
      vel.x() = std::max(vel.x(), 0.0);
      acc.x() = std::max(acc.x(), 0.0);
    }
    if (pos.y() > ly) {
      pos.y() = ly;
      vel.y() = std::min(vel.y(), 0.0);
      acc.y() = std::min(acc.y(), 0.0);
    }
    if (pos.y() < -ly) {
      pos.y() = -ly;
      vel.y() = std::max(vel.y(), 0.0);
      acc.y() = std::max(acc.y(), 0.0);
    }
    if (pos.z() > ceiling_) {
      pos.z() = ceiling_;
      vel.z() = std::min(vel.z(), 0.0);
      acc.z() = std::min(acc.z(), 0.0);
    }
    const bool prior_collision = cfg_.planner_backend != "ego" || cfg_.use_static_prior;
    if (prior_collision ? CommandCollision(pos) : field_.inNoFly(pos)) {
      pos = hold_;
      vel.setZero();
      acc.setZero();
    }
  }

  out.arm = !estop_latched_ && state_ != State::IDLE && state_ != State::DONE &&
    state_ != State::ESTOP;
  out.estop = estop_latched_;
  out.setpoint.stamp_s = now_s;
  out.setpoint.position = pos;
  out.setpoint.velocity = vel;
  out.setpoint.acceleration = acc;
  out.setpoint.yaw = yaw;
  out.setpoint.yaw_rate = 0.0;
  FillEgoGoal(now_s, out);

  out.state.stamp_s = now_s;
  out.state.state = stateNameOf(state_);
  out.state.target = target_.name;
  out.state.distance_to_target = static_cast<float>((p_ - aim_).norm());
  out.state.info = state_ == State::IDLE ? startup_info_ :
    "attacks=" + std::to_string(attacks_) +
    " attempts=" + std::to_string(attempts_) +
    " misses=" + std::to_string(consecutive_misses_) +
    " mode=" + (cfg_.match_mode ? "match" : "single") +
    " returning=" + (returning_ ? "true" : "false") +
    " result=" + outcome_;
  if (cfg_.planner_backend == "ego" && (state_ == State::BRAKE || state_ == State::PLAN)) {
    out.state.info += " | " + ego_status_.reason;
  }
  return out;
}

}  // namespace rm_drone
