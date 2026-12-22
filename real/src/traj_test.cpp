// ArUco 跟随：视觉线程更新目标，主循环读取飞控状态、规划和发送。
#include "tools/log_timestamp.hpp"
#include "io/camera/camera.hpp"
#include "io/serial/serial.hpp"
#include "tasks/localization/marker.hpp"
#include "tasks/planning/trajectory.hpp"
#include "tools/config.hpp"
#include "tools/thread_safe_queue.hpp"
#include "tools/visual_debug.hpp"

#include <atomic>
#include <chrono>
#include <cmath>
#include <csignal>
#include <exception>
#include <filesystem>
#include <iostream>
#include <optional>
#include <thread>
#include <vector>

namespace {
using Clock = std::chrono::steady_clock;
using namespace std::chrono_literals;
using namespace rm_drone;
// 一整圈的弧度，用于航向差分和发送前的角度归一化。
constexpr double two_pi = 6.283185307179586;
// Ctrl+C 或 SIGTERM 只置位。主循环退出后再通知视觉线程停止并发送结束包。
volatile std::sig_atomic_t interrupted = 0;
void interrupt(int) {interrupted = 1;}

// TX 为交给串口的量化前目标，REF 为无串口时仅供检查的轨迹采样值。
void logCommand(const io::TxPacket &reference, const io::TxPacket *sent)
{
  std::ostringstream line;
  line << tools::log_timestamp() << std::fixed << std::setprecision(4);
  const auto targets = [&](const io::TxPacket &p) {
    line << " vx=" << p.vx << " vy=" << p.vy << " m/s z=" << p.z << " m yaw=" << p.yaw << " rad";
  };
  if (sent) {
    line << "[TX] Alive=" << bool(sent->orgpi_flags & io::kAlive)
         << " Control=" << bool(sent->orgpi_flags & io::kControl);
    targets(*sent);
  } else {
    line << "[REF only]";
    targets(reference);
  }
  std::cout << line.str() + '\n';
}

struct Observation
{
  // 图像的主机单调时间戳，沿用相机帧时间，不含后续识别耗时。
  Clock::time_point captured;
  // 码系原点在黑色外框中心。正对正向码时，+X 向右、+Y 向上、+Z 垂直码面朝外。
  // 码系随实物旋转。frd_from_marker 将码系中的点变换到机体系（前、右、下）。
  std::optional<Eigen::Isometry3d> frd_from_marker;
};

// 主循环持有的飞控反馈。start.position 始终为零，单独用 z 保存本地 NED 垂直位置。
struct Feedback
{
  Eigen::Quaterniond ned_from_frd = Eigen::Quaterniond::Identity();
  rm_drone::MotionState start;
  double z = 0;
  std::int64_t stamp = 0;

  bool update(const io::RxPacket &packet)
  {
    // 四元数按 w,x,y,z 排列。先检查模长平方，再归一化。时间戳必须严格递增。
    const auto &q = packet.ned_from_body_wxyz;
    Eigen::Quaterniond attitude(q[0], q[1], q[2], q[3]);
    if (!attitude.coeffs().allFinite() || std::abs(attitude.squaredNorm() - 1) > 0.02 ||
        packet.sample_timestamp_ns <= stamp) return false;
    ned_from_frd = attitude.normalized();
    // 将机头方向投影到北、东平面。机头近乎竖直时无法可靠确定航向。
    const auto forward = ned_from_frd * Eigen::Vector3d::UnitX();
    if (forward.head<2>().norm() < 1e-6) return false;
    const double yaw = std::atan2(forward.y(), forward.x());
    // 用飞控采样时间差估算航向角速度（rad/s）。跨过 ±π 时取最短角差。
    // 首包或采样间隔超过 100 ms 时，角速度初值取零。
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
  // 目标速度、加速度和航向角速度沿用零初值，不预测码的运动。
  MotionState goal;
  // 旋转矩阵第 3 列是码的 +Z 单位向量。期望机体原点在码系 (0, 0, standoff)，单位 m。
  // goal.position 是本次规划的相对位移，原点为当前机体位置，轴向与 NED 一致。
  goal.position = marker + standoff * (feedback.ned_from_frd * pose.linear().col(2));
  // 航向指向码中心的水平投影。投影过短时保持当前航向。
  // 这里使用当前机体原点到码中心的方向，侧向接近时可能与终点朝向不同。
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
  // 1. 初始化。默认从 real/build 上一级的 configs 读取，也可传入 YAML 路径。
  const auto path = argc == 2 ? fs::path(argv[1]) :
    fs::canonical(argv[0]).parent_path().parent_path() / "configs/main.yaml";
  const auto config = tools::load(path.string());
  const auto cam = config["camera"], test = config["traj_test"];
  CameraCalibration cal;
  std::string error;
  if (!loadCameraCalibration(path.string(), cal, &error)) throw std::invalid_argument(error);

  const auto marker = landing::loadMarkerConfig(config);
  const double standoff = tools::read<double>(test, "standoff_m");
  if (!std::isfinite(standoff) || standoff <= 0)
    throw std::invalid_argument("Invalid standoff_m");
  TrajectoryPlanner planner(loadMotionLimits(config));
  // 板端 800×600 跟随测试使用两个 OpenCV 线程，启动采集前设置。
  cv::setNumThreads(2);
  io::Camera camera(tools::read<std::string>(cam, "device"), cal.width, cal.height,
    tools::read<int>(cam, "rotation_deg"),
    rm_drone::get(cam, "mjpg_fps", 0), io::Camera::Output::Gray);
#ifdef RM_DRONE_LINUX_UART
  const auto uart = config["serial"];
  io::Serial serial(tools::read<std::string>(uart, "device"), tools::read<int>(uart, "baud"));
  std::cerr << tools::log_timestamp() << "UART: automatic tracking enabled\n";
#endif
  tools::Telemetry telemetry(get(test, "preview", get(config, "debug", false)), "traj_test");
  std::signal(SIGINT, interrupt);
  std::signal(SIGTERM, interrupt);

  // 相机和串口已有采集线程，单独运行检测，避免 PnP 阻塞 50 Hz 发送。
  // 2. 规划只接收位姿和时间戳。预览独立消费最新图像，慢帧直接覆盖。
  std::thread preview_thread;
  tools::ThreadSafeQueue<Observation> observations(8);
  const bool show_scene = telemetry.enabled();
  tools::VisualDebug debug;
  std::atomic<bool> stop{false};
  std::thread vision_thread([&] {
    try {
      while (!stop) {
        auto frame = camera.try_read_frame();
        if (!frame) {std::this_thread::sleep_for(2ms); continue;}
        const char *status = "NO_MARKER";
        const auto detect_start = Clock::now();
        auto obs = landing::detect_marker(frame->image, cal.intrinsics, cal.distortion,
          marker.dictionary, marker.id, marker.side_m, cv::SOLVEPNP_ITERATIVE, &status);
        const double detect_ms = std::chrono::duration<double, std::milli>(Clock::now() - detect_start).count();
        // 每帧先置空。未识别或筛选失败也入队，让主循环能及时撤销旧轨迹。
        Observation result{frame->received_at, std::nullopt};
        if (obs && obs->valid(marker.limits, &status))
          result.frd_from_marker = obs->body_from_marker(cal.body_from_camera);
        observations.push(result);
        if (show_scene) {
          tools::VisualDebug::Frame view{std::move(frame->image), std::nullopt, result.captured,
                                         result.frd_from_marker, status, detect_ms};
          if (obs) view.marker = tools::VisualDebug::Marker{
            std::move(obs->corners), obs->r_vec, obs->t_vec, obs->reprojection_error, obs->side_px};
          debug.frames.push(std::move(view));
        }
      }
    } catch (...) {observations.close(std::current_exception());}
  });

  // 3. 以下状态只由主循环修改。received 是串口批次接收时间，started 是轨迹起点时间。
  Feedback feedback;
  Observation target{};
  std::optional<Trajectory> trajectory;
  Clock::time_point received{}, started{}, next_plan{};
  double origin_z = 0;
  std::exception_ptr failure;
  auto tick = Clock::now();
  try {
    // Foxglove 绘图和 JPEG 编码不阻塞下一帧检测。所有场景和图像发布由同一线程完成。
    if (show_scene) {
      preview_thread = std::thread([&] {
        try {
          debug.run(telemetry, cal, marker.id, marker.side_m, standoff, stop);
        } catch (...) {observations.close(std::current_exception());}
      });
    }
    while (!interrupted) {
      // 非阻塞地取完积压数据。保留最新值，但本轮任一观测或反馈无效都会令 lost 为真。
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
          // 同批反馈共用主机接收时间。飞控采样时间只在 Feedback 内部使用。
          received = valid ? Clock::time_point(std::chrono::nanoseconds(batch->received_at_ns)) :
                             Clock::time_point{};
        }
      }
#else
      received = target.captured;  // 无串口平台仅作静止预览。
#endif
      const auto now = Clock::now();
      double t = std::chrono::duration<double>(now - started).count();
      // 4. 图像最多保留 150 ms，反馈最多保留 100 ms，二者时间差最多 100 ms。
      // 这里只检查时间窗口，没有把姿态插值到图像曝光时刻。
      const bool invalid = lost || !target.frd_from_marker || now - target.captured > 150ms ||
          now - received > 100ms || std::chrono::abs(target.captured - received) > 100ms;
      if (invalid) {
        trajectory.reset();
      } else if (!trajectory || tick >= next_plan) {
        // 连续跟踪时衔接旧轨迹此刻的速度、加速度、航向和航向角速度。
        // 首次或上位机撤销 Control 后从反馈起步（加速度为零）。PX4 暂未回传接管状态。
        const bool resume_reference = trajectory.has_value();
        auto start = resume_reference ? trajectory->sample(t) : feedback.start;
        start.position.setZero();  // 每段都以当前机体位置为原点，目标仍用最新视觉相对位移。
        const auto goal = makeGoal(*target.frd_from_marker, feedback, standoff);
        // 规划失败返回空值，立即替换旧轨迹。本轮成功则从新轨迹 t=0 开始采样。
        const auto plan_begin = Clock::now();
        trajectory = planner.plan(start, goal);
        const double plan_ms = std::chrono::duration<double, std::milli>(Clock::now() - plan_begin).count();
        started = now;
        t = 0;
        next_plan = tick + 100ms;
        // 固定本段轨迹的高度基准，避免每次发送都把相对位移叠加到最新反馈上。
        origin_z = feedback.z;
        std::cout << tools::log_timestamp() << "[PLAN] ok=" << bool(trajectory)
                  << " plan_ms=" << std::fixed << std::setprecision(3) << plan_ms
                  << " goal_NED_m=(" << goal.position.transpose() << ")"
                  << " start=" << (resume_reference ? "reference" : "feedback") << '\n';
      }

      // 5. 每轮从全零目标、Alive=1、Control=0 开始，避免沿用上次的有效指令。
      io::TxPacket packet;
      if (trajectory) {
        // sample 内部将时间限制在轨迹区间内，超出时返回终点状态。
        const auto state = trajectory->sample(t);
        // 轨迹给出相对下移量，串口发送 PX4 本地 NED 的绝对 z 目标。
        const double z = origin_z + state.position.z();
        // z 在线路上以 int16 毫米传输。越界时清空轨迹，本轮只发 Alive。
        if (z >= -32.768 && z <= 32.767) {
          // XY 发 NED 速度（m/s），Z 发位置（m，向下为正），航向发弧度。
          packet.vx = state.velocity.x();
          packet.vy = state.velocity.y();
          packet.z = z;
          packet.yaw = std::remainder(state.yaw, two_pi);
          packet.orgpi_flags |= io::kControl;
        } else trajectory.reset();
      }
#ifdef RM_DRONE_LINUX_UART
      serial.send(packet);
      logCommand(packet, &packet);
#else
      logCommand(packet, nullptr);
#endif
      if (show_scene) {
        tools::VisualDebug::Scene state;
        if (feedback.stamp && now - received <= 100ms) {
          state.attitude = feedback.ned_from_frd;
          // 按值捕获当前轨迹，预览线程采样时不访问主循环的可变状态。
          if (trajectory) {
            state.path_ned = [plan = *trajectory] {
              std::vector<Eigen::Vector3d> points;
              points.reserve(41);
              for (int i = 0; i <= 40; ++i)
                points.push_back(plan.sample(plan.duration() * i / 40.0).position);
              return points;
            };
          }
        }
        debug.scenes.push(std::move(state));
      }
      // 目标周期 20 ms（50 Hz）。若本轮超时，从当前时间重新计时，不连续补发。
      tick += 20ms;
      if (tick < Clock::now()) tick = Clock::now() + 20ms;
      std::this_thread::sleep_until(tick);
    }
  } catch (...) {failure = std::current_exception();}
  // 6. 正常退出和循环异常共用收尾路径。先等视觉线程退出，再尝试清零两个标志位。
  stop = true;
  debug.frames.close();
  vision_thread.join();
#ifdef RM_DRONE_LINUX_UART
  try {
    const io::TxPacket end{0, 0, 0, 0, 0};
    serial.send(end);
    logCommand(end, &end);
  }
  catch (...) {if (!failure) failure = std::current_exception();}
#endif
  if (preview_thread.joinable()) preview_thread.join();
  if (failure) std::rethrow_exception(failure);
  return 0;
} catch (const std::exception &e) {
  std::cerr << tools::log_timestamp() << "traj_test: " << e.what() << '\n';
  return 1;
}
