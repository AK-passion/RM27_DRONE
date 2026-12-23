#pragma once

#include "io/camera/calibration.hpp"
#include "io/serial/flight_state.hpp"
#include "tools/telemetry.hpp"
#include "tools/thread_safe_queue.hpp"
#include <atomic>
#include <chrono>
#include <exception>
#include <thread>
#include "tasks/planning/trajectory.hpp"
#include "tasks/tracking/tracker.hpp"
#include "tools/vision_types.hpp"
#include <optional>
#include <string>
#include <vector>
#include <opencv2/imgproc.hpp>
#include <opencv2/calib3d.hpp>

namespace tools {

// 标定外参必须明确表示相机光学系到 FRD 机体系的变换。
inline Telemetry::SceneBox scene_box(const Eigen::Isometry3d &pose,
  const Eigen::Vector3d &size, std::array<double, 4> color, bool axes = true)
{
  const Eigen::Quaterniond q(pose.linear());
  const auto p = pose.translation();
  return {{p.x(), p.y(), p.z()}, {q.w(), q.x(), q.y(), q.z()},
    {size.x(), size.y(), size.z()}, color, axes};
}

inline void draw_corners(cv::Mat &image, const std::vector<cv::Point2f> &corners,
  const cv::Scalar &color)
{
  if (corners.size() != 4) return;
  for (std::size_t i = 0; i < 4; ++i) {
    cv::line(image, corners[i], corners[(i + 1) % 4], color, 2);
    cv::circle(image, corners[i], 3, color, -1);
  }
}


// 机身尺寸仅为示意，不代表实测机架尺寸；相机外参使用实际标定。
inline std::vector<Telemetry::SceneBox> body_scene(const io::CameraCalibration &cal,
  const Eigen::Isometry3d &world_from_body = Eigen::Isometry3d::Identity())
{
  Eigen::Isometry3d pose = Eigen::Isometry3d::Identity();
  std::vector<Telemetry::SceneBox> scene;
  scene.push_back(scene_box(world_from_body * pose, {0.12, 0.08, 0.035}, {0.3, 0.35, 0.4, 1}));
  for (double x : {-0.09, 0.09})
    for (double y : {-0.09, 0.09}) {
      pose.translation() = Eigen::Vector3d(x, y, 0);
      scene.push_back(scene_box(world_from_body * pose, {0.055, 0.055, 0.012}, {0.45, 0.5, 0.55, 1}, false));
    }
  scene.push_back(scene_box(world_from_body * cal.body_from_camera, {0.025, 0.025, 0.035},
    {0.9, 0.7, 0.1, 1}));
  return scene;
}

// 视觉和控制线程分别发布快照。预览线程独占 Foxglove，慢帧只保留最新一份。
class VisualDebug {
 public:
  VisualDebug(const YAML::Node &config, const std::string &name,
              const io::CameraCalibration &calibration, double standoff);
  ~VisualDebug();
  void publish(cv::Mat image, vision::Detection detection, double detect_ms);
  struct TrackPoint {
    Eigen::Vector2d ne = Eigen::Vector2d::Zero();  // 相对启动点的北、东位移，单位 m
    unsigned gaps{};
  };
  void publish(const io::FlightState &state, const std::optional<planning::Trajectory> &plan,
               const std::optional<tracking::Target> &target,
               std::optional<TrackPoint> track = std::nullopt);

 private:
  struct Frame {
    cv::Mat image;
    vision::Detection detection;
    double detect_ms;
  };
  struct Scene {
    std::optional<Eigen::Quaterniond> attitude;
    std::optional<planning::Trajectory> trajectory;
    std::optional<TrackPoint> track;
    std::optional<tracking::Target> target;
  };

  void run();
  void publish_frame(Frame &frame, const Scene &snapshot);
  Telemetry telemetry_;
  io::CameraCalibration cal_;
  double standoff_;
  ThreadSafeQueue<Frame> frames_{1};
  ThreadSafeQueue<Scene> scenes_{1};
  std::atomic<bool> stop_{false};
  std::exception_ptr failure_;
  std::thread worker_;
};

}  // namespace tools
