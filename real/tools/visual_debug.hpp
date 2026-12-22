#pragma once

#include "tools/camera_calibration.hpp"
#include "tools/telemetry.hpp"
#include "tools/thread_safe_queue.hpp"
#include <atomic>
#include <chrono>
#include <functional>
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
inline std::vector<Telemetry::SceneBox> body_scene(const rm_drone::CameraCalibration &cal,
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

// 检测和控制线程各自投递最新快照。只有预览线程调用 run 和发布 Foxglove 数据。
struct VisualDebug {
  struct Marker {
    std::vector<cv::Point2f> corners;
    cv::Vec3d r_vec, t_vec;  // 相机光学系，供坐标轴投影
    double reprojection_error;
    double side_px;
  };

  struct Frame {
    cv::Mat image;
    std::optional<Marker> marker;
    std::chrono::steady_clock::time_point captured;
    std::optional<Eigen::Isometry3d> frd_from_marker;
    std::string status;
    double detect_ms;
  };

  struct Scene {
    std::optional<Eigen::Quaterniond> attitude;  // FRD → NED，缺失时清空场景
    // 由预览线程按需获取 NED 位移点，回调应持有自己的数据副本。
    std::function<std::vector<Eigen::Vector3d>()> path_ned;
  };

  ThreadSafeQueue<Frame> frames{1};
  ThreadSafeQueue<Scene> scenes{1};

  void run(Telemetry &telemetry, const rm_drone::CameraCalibration &cal,
           int id, float side, double standoff, const std::atomic<bool> &stop);
};

}  // namespace tools
