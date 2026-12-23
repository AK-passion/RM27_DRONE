#include "tools/visual_debug.hpp"
#include "tools/config.hpp"

#include <algorithm>
#include <cmath>
#include <limits>
#include <utility>

namespace tools {
namespace {
using Clock = std::chrono::steady_clock;
using namespace std::chrono_literals;
using io::CameraCalibration;

// 只在预览线程维护显示缓存，不将过期位姿传回规划线程。
struct ScenePreview
{
  Clock::time_point next{}, last_seen{};
  std::optional<Eigen::Isometry3d> marker;
  bool detected = false;
  double width{}, height{};
  std::optional<Eigen::Isometry3d> pending_frd;

  Telemetry::ScenePath trail;
  unsigned last_gaps{};
  std::optional<VisualDebug::TrackPoint> track;

  void publish(Telemetry &telemetry, const CameraCalibration &cal,
               const std::optional<Eigen::Quaterniond> &attitude,
               const std::optional<planning::Trajectory> &plan, double standoff)
  {
    const auto now = Clock::now();
    next = std::max(next + 66667us, now);
    if (!attitude) {
      marker.reset();
      pending_frd.reset();
      telemetry.publish_scene({}, "enu");
      return;
    }

    // 仅转换显示的世界坐标轴：东、北、上 = 东、北、负下。机体轴保持 FRD。
    Eigen::Isometry3d enu_from_ned = Eigen::Isometry3d::Identity();
    enu_from_ned.linear() << 0, 1, 0, 1, 0, 0, 0, 0, -1;
    Telemetry::ScenePath home;
    if (track) {
      const double east = track->ne.y(), north = track->ne.x();
      enu_from_ned.translation() = Eigen::Vector3d(east, north, 0);
      // 断流后另起一段，避免画出不存在的航迹。只限制显示长度，不重置积分。
      if (track->gaps != last_gaps) trail.clear();
      last_gaps = track->gaps;
      if (trail.empty() || std::hypot(east - trail.back()[0], north - trail.back()[1]) >= 0.005) {
        if (trail.size() >= 2000) trail.erase(trail.begin());
        trail.push_back({east, north, 0});
      }
      // 橙色箭头由飞机指回原点，箭头大小随距离缩小。
      const double distance = track->ne.norm();
      if (distance > 1e-6) {
        const double k = std::min(0.25, 0.18 / distance);
        home = {{east, north, 0}, {0, 0, 0},
                {k*(east - 0.45*north), k*(north + 0.45*east), 0}, {0, 0, 0},
                {k*(east + 0.45*north), k*(north - 0.45*east), 0}};
      }
    }
    const Eigen::Isometry3d enu_from_body = enu_from_ned * *attitude;
    // 只在新观测到达后转换一次，丢码后不让旧模型随飞机转动。
    if (pending_frd) {
      marker = enu_from_body * *pending_frd;
      pending_frd.reset();
    }
    auto scene = body_scene(cal, enu_from_body);
    if (track) scene.push_back(scene_box(Eigen::Isometry3d::Identity(),
      {0.06, 0.06, 0.02}, {1, 0.5, 0, 1}, false));
    const bool fresh = marker && detected && now - last_seen <= 200ms;
    if (marker && now - last_seen <= 500ms) {
      auto box = scene_box(*marker, {width, height, 0.002}, {0.95, 0.95, 0.95, 1});
      if (!fresh) {
        box.color_rgba = {0.5, 0.5, 0.5, 0.6};
        box.axes = false;
      }
      scene.push_back(box);
      if (fresh) {
        auto goal = *marker;
        goal.translate(Eigen::Vector3d(0, 0, standoff));
        scene.push_back(scene_box(goal, {0.035, 0.035, 0.035}, {0, 1, 0.3, 1}, false));
      }
    }
    // 只画仍有效的计划。轨迹已经是 NED 位移，不再乘一次机体姿态。
    Telemetry::ScenePath path;
    if (fresh && plan) {
      path.reserve(41);
      for (int i = 0; i <= 40; ++i) {
        const Eigen::Vector3d point = enu_from_ned * plan->sample(plan->duration() * i / 40.0).position;
        path.push_back({point.x(), point.y(), point.z()});
      }
    }
    telemetry.publish_scene(scene, "enu", {{path, {0, 0.85, 1, 1}},
      {trail, {0.75, 0.4, 1, 1}}, {home, {1, 0.5, 0, 1}}});
  }
};
}  // namespace

VisualDebug::VisualDebug(const YAML::Node &config, const std::string &name,
                         const CameraCalibration &calibration, double standoff)
  : telemetry_(rm_drone::get(config["traj_test"], "preview", rm_drone::get(config, "debug", false)), name),
    cal_(calibration), standoff_(standoff)
{
  if (!telemetry_.enabled()) return;
  worker_ = std::thread([this] {
    try {
      run();
    } catch (...) {
      failure_ = std::current_exception();
      stop_ = true;  // 控制线程在下一次发布时接收异常并执行正常收尾
    }
  });
}

VisualDebug::~VisualDebug()
{
  stop_ = true;
  frames_.close();
  if (worker_.joinable()) worker_.join();
}

void VisualDebug::publish(cv::Mat image, vision::Detection detection, double detect_ms)
{
  if (worker_.joinable()) frames_.push({std::move(image), std::move(detection), detect_ms});
}

void VisualDebug::publish(const io::FlightState &state,
                          const std::optional<planning::Trajectory> &plan,
                          const std::optional<tracking::Target> &target,
                          std::optional<TrackPoint> track)
{
  if (!worker_.joinable()) return;
  if (stop_ && failure_) std::rethrow_exception(failure_);
  Scene scene;
  if (state.sample_timestamp_ns && state.fresh(Clock::now())) {
    scene.attitude = state.ned_from_frd;
    scene.trajectory = plan;
    scene.track = track;
    scene.target = target;
  }
  scenes_.push(std::move(scene));
}

void VisualDebug::publish_frame(Frame &frame, const Scene &snapshot)
{
  const auto &track = snapshot.track;
  const auto &kf = snapshot.target;
  auto &image = frame.image;
  const auto &d = frame.detection;
  const auto &obs = d.observation;
  if (image.channels() == 1) cv::cvtColor(image, image, cv::COLOR_GRAY2BGR);
  for (const auto &corners : d.rejected) draw_corners(image, corners, {0,255,255});

  const double age_ms = std::chrono::duration<double, std::milli>(Clock::now() - obs.captured).count();
  std::optional<Telemetry::Pose> pose;
  std::string quality = "side -- px   reproj -- px";
  const bool detected = d.corners.size() == 4;
  if (detected) {
    quality = cv::format("side %.1f px   reproj %.2f px",
      cv::arcLength(d.corners, true) / 4, obs.reprojection_error_px);
    const auto color = obs.valid() ? cv::Scalar(0,255,0) : cv::Scalar(0,255,255);
    draw_corners(image, d.corners, color);
    cv::putText(image, d.label, d.corners.front(), cv::FONT_HERSHEY_SIMPLEX, 0.6, color, 2);
  }
  if (obs.valid()) {
    // 用同一份 FRD 位姿绘制光学坐标轴，识别线程无需构造任何显示对象。
    const auto &body = *obs.body_from_target;
    const Eigen::Isometry3d camera = cal_.body_from_camera.inverse() * body;
    const Eigen::AngleAxisd aa(camera.linear());
    const Eigen::Vector3d r = aa.angle() * aa.axis();
    const auto t = camera.translation();
    cv::drawFrameAxes(image, cal_.intrinsics, cal_.distortion, cv::Vec3d(r.x(), r.y(), r.z()),
      cv::Vec3d(t.x(), t.y(), t.z()), static_cast<float>(d.height_m / 2));
    const auto p = body.translation();
    const Eigen::Quaterniond q(body.linear());
    const double time = std::chrono::duration<double>(obs.captured.time_since_epoch()).count();
    pose = Telemetry::Pose{time, {p.x(), p.y(), p.z()}, {}, {q.w(), q.x(), q.y(), q.z()}, false};
    cv::putText(image, cv::format("FRD (m) %.2f  %.2f  %.2f", p.x(), p.y(), p.z()),
      {8, image.rows - 12}, cv::FONT_HERSHEY_SIMPLEX, 0.55, cv::Scalar(0,255,0), 2);
  }
  const auto color = obs.valid() ? cv::Scalar(0,255,0) : cv::Scalar(0,190,255);
  const auto label = [&](int y, const std::string &text) {
    cv::putText(image, text, {8, y}, cv::FONT_HERSHEY_SIMPLEX, 0.55, cv::Scalar::all(0), 3);
    cv::putText(image, text, {8, y}, cv::FONT_HERSHEY_SIMPLEX, 0.55, color, 1, cv::LINE_AA);
  };
  label(22, d.id < 0 ? "Hangar   " + d.status : cv::format("%s   target ID %d", d.status.c_str(), d.id));
  label(44, quality);
  label(66, cv::format("detect %.1f ms   age %.1f ms", frame.detect_ms, age_ms));
  if (track) {
    const auto &ne = track->ne;
    label(88, cv::format("Home %.3f m   N %+.3f E %+.3f   gaps %u",
                         ne.norm(), -ne.x(), -ne.y(), track->gaps));
  }
  // 首帧声明完整的曲线字段。没有新鲜反馈时 Telemetry 会略过非有限值，避免误报归零。
  const double missing = std::numeric_limits<double>::quiet_NaN();
  telemetry_.publish(image, {{"target_id", double(d.id)}, {"detected", detected ? 1.0 : 0.0},
    {"kf_valid", kf ? 1.0 : 0.0}, {"kf_gain", kf ? kf->gain : missing},
    {"kf_age_ms", kf ? kf->age_ms : missing},
    {"raw_n_m", kf ? kf->raw.x() : missing}, {"kf_n_m", kf ? kf->filtered.x() : missing},
    {"raw_e_m", kf ? kf->raw.y() : missing}, {"kf_e_m", kf ? kf->filtered.y() : missing},
    {"raw_d_m", kf ? kf->raw.z() : missing}, {"kf_d_m", kf ? kf->filtered.z() : missing},
    {"home_n_m", track ? -track->ne.x() : missing},
    {"home_e_m", track ? -track->ne.y() : missing},
    {"home_distance_m", track ? track->ne.norm() : missing},
    {"integration_gaps", track ? double(track->gaps) : missing}}, pose, true);
}

void VisualDebug::run()
{
  ScenePreview scene;
  Scene snapshot;
  auto next_preview = Clock::now();
  while (!stop_) {
    auto frame = frames_.pop_for(10ms);
    if (frame) {
      const auto &d = frame->detection;
      scene.detected = d.observation.valid();
      if (scene.detected) {
        scene.pending_frd = d.observation.body_from_target;
        scene.width = d.width_m;
        scene.height = d.height_m;
        scene.last_seen = d.observation.captured;
      }
    }
    if (auto state = scenes_.pop_for(0ms)) {
      snapshot = std::move(*state);
      if (Clock::now() >= scene.next) {
        scene.track = snapshot.track;
        scene.publish(telemetry_, cal_, snapshot.attitude, snapshot.trajectory, standoff_);
      }
    }
    if (frame && Clock::now() >= next_preview) {
      next_preview = std::max(next_preview + 50ms, Clock::now());
      publish_frame(*frame, snapshot);
    }
  }
}
}  // namespace tools
