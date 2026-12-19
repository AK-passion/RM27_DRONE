// ArUco 跟随：视觉线程更新目标，主循环读取飞控状态、规划和发送。
#include "io/camera/camera.hpp"
#include "io/serial/serial.hpp"
#include "tasks/localization/marker.hpp"
#include "tasks/planning/trajectory.hpp"
#include "tools/config.hpp"
#include "tools/thread_safe_queue.hpp"
#include "tools/visual_debug.hpp"

#include <algorithm>
#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <exception>
#include <filesystem>
#include <iostream>
#include <optional>
#include <thread>

namespace {
using Clock = std::chrono::steady_clock;
using namespace std::chrono_literals;
using namespace rm_drone;
constexpr double two_pi = 6.283185307179586;
volatile std::sig_atomic_t interrupted = 0;
void interrupt(int) {interrupted = 1;}

struct Observation
{
  Clock::time_point captured;
  // 码系原点在黑色外框中心。正对正向码时，+X 向右、+Y 向上、+Z 垂直码面朝外。
  // 码系随实物旋转。frd_from_marker 将码系中的点变换到机体系（前、右、下）。
  std::optional<Eigen::Isometry3d> frd_from_marker;
};

// 复用跟踪已经验收的位姿。坐标轴从码中心出发，红 X、绿 Y、蓝 Z。
void publishMarker(tools::Telemetry &telemetry, cv::Mat &image, const CameraCalibration &cal,
                   const std::optional<landing::MarkerObservation> &obs,
                   const Observation &result, int id, float side)
{
  auto scene = tools::body_scene(cal);
  std::optional<tools::Telemetry::Pose> pose;
  if (obs) {
    const bool valid = result.frd_from_marker.has_value();
    const cv::Scalar color = valid ? cv::Scalar(0, 255, 0) : cv::Scalar(0, 255, 255);
    tools::draw_corners(image, obs->corners, color);
    cv::putText(image, "ID " + std::to_string(id), obs->corners.front(),
      cv::FONT_HERSHEY_SIMPLEX, 0.6, color, 2);
    if (valid) {
      cv::drawFrameAxes(image, cal.intrinsics, cal.distortion, obs->r_vec, obs->t_vec, side / 2);
      const auto marker = tools::scene_box(*result.frd_from_marker, {side, side, 0.002}, {0.9,0.9,0.9,1});
      scene.push_back(marker);
      const auto time = std::chrono::duration<double>(result.captured.time_since_epoch()).count();
      pose = tools::Telemetry::Pose{time, marker.position_m, {}, marker.orientation_wxyz, false};
      const auto &p = marker.position_m;
      cv::putText(image, cv::format("FRD (m) %.2f  %.2f  %.2f", p[0], p[1], p[2]),
        {8, 24}, cv::FONT_HERSHEY_SIMPLEX, 0.6, color, 2);
    }
  }
  telemetry.publish(image, {{"target_id", double(id)}, {"detected", obs ? 1.0 : 0.0}}, pose, true);
  telemetry.publish_scene(scene);
}

struct Feedback
{
  Eigen::Quaterniond ned_from_frd = Eigen::Quaterniond::Identity();
  rm_drone::MotionState start;
  double z = 0;
  std::int64_t stamp = 0;

  bool update(const io::RxPacket &packet)
  {
    const auto &q = packet.ned_from_body_wxyz;
    Eigen::Quaterniond attitude(q[0], q[1], q[2], q[3]);
    if (!attitude.coeffs().allFinite() || std::abs(attitude.squaredNorm() - 1) > 0.02 ||
        packet.sample_timestamp_ns <= stamp) return false;
    ned_from_frd = attitude.normalized();
    const auto forward = ned_from_frd * Eigen::Vector3d::UnitX();
    if (forward.head<2>().norm() < 1e-6) return false;
    const double yaw = std::atan2(forward.y(), forward.x());
    const double dt = (packet.sample_timestamp_ns - stamp) * 1e-9;
    start.yaw_rate = stamp && dt <= 0.1 ? std::remainder(yaw - start.yaw, two_pi) / dt : 0;
    start.yaw = yaw;
    stamp = packet.sample_timestamp_ns;
    z = packet.position_z_ned_m;
    for (int i = 0; i < 3; ++i) start.velocity[i] = packet.velocity_ned_m_s[i];
    return true;
  }
};

MotionState makeGoal(const Eigen::Isometry3d &pose, const Feedback &feedback, double standoff)
{
  // pose.translation() 是从机体原点指向码中心的向量，旋转到 NED（北、东、下）。
  const Eigen::Vector3d marker = feedback.ned_from_frd * pose.translation();
  MotionState goal;
  // 旋转矩阵第 3 列是码的 +Z 单位向量。期望机体原点在码系 (0, 0, standoff)，单位 m。
  // goal.position 是本次规划的相对位移，原点为当前机体位置，轴向与 NED 一致。
  goal.position = marker + standoff * (feedback.ned_from_frd * pose.linear().col(2));
  // 航向指向码中心的水平投影。投影过短时保持当前航向。
  goal.yaw = marker.head<2>().norm() > 1e-4 ?
    std::atan2(marker.y(), marker.x()) : feedback.start.yaw;
  return goal;
}
}  // namespace

int main(int argc, char **argv)
try {
  namespace fs = std::filesystem;
  if (argc > 2 || (argc == 2 && argv[1][0] == '-'))
    throw std::invalid_argument("Usage: traj_test [MAIN_YAML]");
  const auto path = argc == 2 ? fs::path(argv[1]) :
    fs::canonical(argv[0]).parent_path().parent_path() / "configs/main.yaml";
  const auto config = tools::load(path.string());
  const auto cam = config["camera"], vision = config["vision"], test = config["traj_test"];
  CameraCalibration cal;
  std::string error;
  if (!loadCameraCalibration(path.string(), cal, &error)) throw std::invalid_argument(error);

  const int dictionary = tools::read<int>(vision, "landing_dictionary_id");
  const int id = tools::read<int>(vision, "landing_marker_id");
  const float side = tools::read<float>(vision, "landing_marker_side_m");
  const double near_m = tools::read<double>(vision, "landing_min_distance");
  const double far_m = tools::read<double>(vision, "landing_max_distance");
  const double max_px = tools::read<double>(vision, "landing_max_reprojection_error");
  const double standoff = tools::read<double>(test, "standoff_m");
  if (!(side > 0 && near_m > 0 && far_m > near_m && max_px > 0 && standoff > 0) ||
      !std::isfinite(side) || !std::isfinite(far_m) || !std::isfinite(max_px) || !std::isfinite(standoff))
    throw std::invalid_argument("Invalid marker or tracking limits");

  const auto limit = [&](const char *key) {return tools::read<double>(config["planning"], key);};
  TrajectoryPlanner planner({limit("max_velocity_xy"), limit("max_velocity_z"),
    limit("max_acceleration_xy"), limit("max_acceleration_z"), limit("max_jerk_xy"),
    limit("max_jerk_z"), limit("max_yaw_rate"), limit("max_yaw_acceleration")});
  io::Camera camera(tools::read<std::string>(cam, "device"), cal.width, cal.height,
    tools::read<int>(cam, "rotation_deg"),
      rm_drone::get(cam, "mjpg_fps", 0));
#ifdef RM_DRONE_LINUX_UART
  const auto uart = config["serial"];
  io::Serial serial(tools::read<std::string>(uart, "device"), tools::read<int>(uart, "baud"));
  const bool calibrated = get(test, "intrinsics_calibrated", false);
  std::cerr << (calibrated ? "UART: automatic tracking enabled\n" : "UART: Alive only\n");
#endif
  tools::Telemetry telemetry(get(test, "preview", get(config, "debug", false)), "traj_test");
  std::signal(SIGINT, interrupt);
  std::signal(SIGTERM, interrupt);

  // 相机和串口已有采集线程，单独运行检测，避免 PnP 阻塞 50 Hz 发送。
  tools::ThreadSafeQueue<Observation> observations(8);
  std::atomic<bool> stop{false};
  std::thread vision_thread([&] {
    try {
      auto next_preview = Clock::now();
      while (!stop) {
        auto frame = camera.try_read_frame();
        if (!frame) {std::this_thread::sleep_for(2ms); continue;}
        const auto obs = landing::detect_marker(frame->image, cal.intrinsics, cal.distortion,
          dictionary, id, side, cv::SOLVEPNP_ITERATIVE);
        Observation result{frame->received_at, std::nullopt};
        const double range = obs ? cv::norm(obs->t_vec) : 0;
        if (obs && range >= near_m && range <= far_m && obs->reprojection_error <= max_px) {
          // PnP 得到码系到相机光学系（右、下、前）的变换，图像已由相机模块转正。
          const auto pose = tools::camera_pose(obs->r_vec, obs->t_vec);
          // 外法线与光心指向码中心的向量夹角应大于 90°。只接受正面，再乘相机外参。
          if (pose.linear().col(2).dot(pose.translation()) < 0)
            result.frd_from_marker = cal.body_from_camera * pose;
        }
        // 先交给规划线程，再按目标 20 FPS 绘制，丢码时也刷新场景。
        observations.push(result);
        if (telemetry.enabled() && Clock::now() >= next_preview) {
          next_preview = std::max(next_preview + 50ms, Clock::now());
          publishMarker(telemetry, frame->image, cal, obs, result, id, side);
        }
      }
    } catch (...) {observations.close(std::current_exception());}
  });

  Feedback feedback;
  Observation target{};
  std::optional<Trajectory> trajectory;
  Clock::time_point received{}, started{}, next_plan{};
  double origin_z = 0;
  std::exception_ptr failure;
  auto tick = Clock::now();
  try {
    while (!interrupted) {
      bool lost = false;
      while (auto obs = observations.pop_for(0ms)) {
        lost |= !obs->frd_from_marker;
        target = std::move(*obs);
      }
#ifdef RM_DRONE_LINUX_UART
      while (const auto batch = serial.try_read_state()) {
        for (const auto &packet : batch->packets) {
          const bool valid = feedback.update(packet);
          lost |= !valid;
          received = valid ? Clock::time_point(std::chrono::nanoseconds(batch->received_at_ns)) :
                             Clock::time_point{};
        }
      }
#else
      received = target.captured;  // 无串口平台仅作静止预览。
#endif
      const auto now = Clock::now();
      double t = std::chrono::duration<double>(now - started).count();
      if (lost || !target.frd_from_marker || now - target.captured > 150ms ||
          now - received > 100ms || std::chrono::abs(target.captured - received) > 100ms) {
        trajectory.reset();
      } else if (!trajectory || tick >= next_plan) {
        auto start = feedback.start;
        if (trajectory) start.acceleration = trajectory->sample(t).acceleration;
        const auto goal = makeGoal(*target.frd_from_marker, feedback, standoff);
        trajectory = planner.plan(start, goal);
        started = now;
        t = 0;
        next_plan = tick + 100ms;
        origin_z = feedback.z;
        std::cout << "goal NED (m): " << goal.position.transpose() << " plan=" << bool(trajectory) << '\n';
      }

      io::TxPacket packet;
      if (trajectory) {
        const auto state = trajectory->sample(t);
        // 轨迹给出相对下移量，串口发送 PX4 本地 NED 的绝对 z 目标。
        const double z = origin_z + state.position.z();
        if (z >= -32.768 && z <= 32.767) {
          packet.vx = state.velocity.x();
          packet.vy = state.velocity.y();
          packet.z = z;
          packet.yaw = std::remainder(state.yaw, two_pi);
          packet.orgpi_flags |= io::kControl;
        } else trajectory.reset();
      }
#ifdef RM_DRONE_LINUX_UART
      serial.send(calibrated ? packet : io::TxPacket{});
#endif
      tick += 20ms;
      if (tick < Clock::now()) tick = Clock::now() + 20ms;
      std::this_thread::sleep_until(tick);
    }
  } catch (...) {failure = std::current_exception();}
  stop = true;
  vision_thread.join();
#ifdef RM_DRONE_LINUX_UART
  try {serial.send({0, 0, 0, 0, 0});}
  catch (...) {if (!failure) throw;}
#endif
  if (failure) std::rethrow_exception(failure);
  return 0;
} catch (const std::exception &e) {
  std::cerr << "traj_test: " << e.what() << '\n';
  return 1;
}
