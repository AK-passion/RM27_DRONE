#include "tools/visual_debug.hpp"

#include <algorithm>

namespace tools {
namespace {
using Clock = std::chrono::steady_clock;
using namespace std::chrono_literals;
using rm_drone::CameraCalibration;

// 复用跟踪已经验收的位姿。坐标轴从码中心出发，红 X、绿 Y、蓝 Z。
void publishMarker(Telemetry &telemetry, const CameraCalibration &cal,
                   VisualDebug::Frame &frame, int id, float side)
{
  auto &image = frame.image;
  const auto &obs = frame.marker;
  // 仅预览帧转成三通道，以便在灰度背景上绘制彩色坐标轴和诊断信息。
  if (image.channels() == 1) cv::cvtColor(image, image, cv::COLOR_GRAY2BGR);
  std::optional<Telemetry::Pose> pose;
  const double age_ms = std::chrono::duration<double, std::milli>(Clock::now() - frame.captured).count();
  std::string quality = "side -- px   reproj -- px";
  if (obs && obs->corners.size() == 4) {
    // 取四条边的平均像素长度，使用原始采集分辨率。
    quality = cv::format("side %.1f px   reproj %.2f px",
      obs->side_px, obs->reprojection_error);
    // 绿色表示位姿通过筛选，黄色表示识别到指定 ID 但位姿未通过筛选。
    const bool valid = frame.frd_from_marker.has_value();
    const cv::Scalar color = valid ? cv::Scalar(0, 255, 0) : cv::Scalar(0, 255, 255);
    draw_corners(image, obs->corners, color);
    cv::putText(image, "ID " + std::to_string(id), obs->corners.front(),
      cv::FONT_HERSHEY_SIMPLEX, 0.6, color, 2);
    if (valid) {
      cv::drawFrameAxes(image, cal.intrinsics, cal.distortion, obs->r_vec, obs->t_vec, side / 2);
      const auto marker = scene_box(*frame.frd_from_marker, {side, side, 0.002}, {0.9,0.9,0.9,1});
      const auto time = std::chrono::duration<double>(frame.captured.time_since_epoch()).count();
      // 发布码中心在 FRD 中的位置、码系到 FRD 的四元数。末尾 false 表示没有速度观测。
      pose = Telemetry::Pose{time, marker.position_m, {}, marker.orientation_wxyz, false};
      const auto &p = marker.position_m;
      cv::putText(image, cv::format("FRD (m) %.2f  %.2f  %.2f", p[0], p[1], p[2]),
        {8, image.rows - 12}, cv::FONT_HERSHEY_SIMPLEX, 0.6, color, 2);
    }
  }
  const cv::Scalar text_color = frame.frd_from_marker ? cv::Scalar(0,255,0) : cv::Scalar(0,190,255);
  const auto label = [&](int y, const std::string &text) {
    cv::putText(image, text, {8, y}, cv::FONT_HERSHEY_SIMPLEX, 0.55, cv::Scalar::all(0), 3);
    cv::putText(image, text, {8, y}, cv::FONT_HERSHEY_SIMPLEX, 0.55, text_color, 1, cv::LINE_AA);
  };
  label(22, cv::format("%s   target ID %d", frame.status.c_str(), id));
  label(44, quality);
  label(66, cv::format("detect %.1f ms   age %.1f ms", frame.detect_ms, age_ms));
  // detected 只表示取得检测结果。位姿是否可用看 /metrics 的 pose_valid。
  telemetry.publish(image, {{"target_id", double(id)}, {"detected", obs ? 1.0 : 0.0}}, pose, true);
}

// 只在预览线程维护显示缓存，不将过期位姿传回规划线程。
struct ScenePreview
{
  Clock::time_point next{}, last_seen{};
  std::optional<Eigen::Isometry3d> marker;
  bool detected = false;
  std::optional<Eigen::Isometry3d> pending_frd;

  void publish(Telemetry &telemetry, const CameraCalibration &cal,
               const VisualDebug::Scene &state, double side, double standoff)
  {
    const auto now = Clock::now();
    next = std::max(next + 66667us, now);
    if (!state.attitude) {
      marker.reset();
      pending_frd.reset();
      telemetry.publish_scene({}, "enu");
      return;
    }

    // 仅转换显示的世界坐标轴：东、北、上 = 东、北、负下。机体轴保持 FRD。
    Eigen::Isometry3d enu_from_ned = Eigen::Isometry3d::Identity();
    enu_from_ned.linear() << 0, 1, 0, 1, 0, 0, 0, 0, -1;
    const Eigen::Isometry3d enu_from_body = enu_from_ned * *state.attitude;
    // 只在新观测到达后转换一次，丢码后不让旧模型随飞机转动。
    if (pending_frd) {
      marker = enu_from_body * *pending_frd;
      pending_frd.reset();
    }
    auto scene = body_scene(cal, enu_from_body);
    const bool fresh = marker && detected && now - last_seen <= 200ms;
    if (marker && now - last_seen <= 500ms) {
      auto box = scene_box(*marker, {side, side, 0.002}, {0.95, 0.95, 0.95, 1});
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
    if (fresh && state.path_ned) {
      const auto points = state.path_ned();
      path.reserve(points.size());
      for (const auto &p : points) {
        const Eigen::Vector3d point = enu_from_ned * p;
        path.push_back({point.x(), point.y(), point.z()});
      }
    }
    telemetry.publish_scene(scene, "enu", path);
  }
};
}  // namespace

void VisualDebug::run(Telemetry &telemetry, const CameraCalibration &cal,
                          int id, float side, double standoff, const std::atomic<bool> &stop)
{
  ScenePreview scene;
  auto next_preview = Clock::now();
  while (!stop) {
    auto frame = frames.pop_for(10ms);
    if (frame) {
      scene.detected = frame->frd_from_marker.has_value();
      if (scene.detected) {
        scene.pending_frd = frame->frd_from_marker;
        scene.last_seen = frame->captured;
      }
    }
    if (Clock::now() >= scene.next) {
      if (auto state = scenes.pop_for(0ms)) {
        scene.publish(telemetry, cal, *state, side, standoff);
      }
    }
    if (frame && Clock::now() >= next_preview) {
      next_preview = std::max(next_preview + 50ms, Clock::now());
      publishMarker(telemetry, cal, *frame, id, side);
    }
  }
}

}  // namespace tools
