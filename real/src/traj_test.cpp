// ArUco 跟随。Linux 下启动后自动连接串口。
#include "io/camera/camera.hpp"
#include "io/serial/serial.hpp"
#include "tasks/aruco/marker.hpp"
#include "tasks/planning/planner.hpp"
#include "tasks/tracking/tracker.hpp"
#include "tools/config.hpp"
#include "tools/exiter.hpp"
#include "tools/logger.hpp"
#include "tools/vision_types.hpp"
#include "tools/visual_debug.hpp"

#include <atomic>
#include <chrono>
#include <cmath>
#include <exception>
#include <iostream>
#include <stdexcept>
#include <thread>
#include <utility>

using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;

int main(int argc, char **argv)
try {
  const auto config = tools::load(tools::config_path(argc, argv));
  tools::Exiter exiter;
  cv::setNumThreads(2);
  aruco::Detector detector(config);
  tracking::Tracker tracker(config);
  const double standoff = tools::read<double>(config["traj_test"], "standoff_m");
  if (!std::isfinite(standoff) || standoff <= 0)
    throw std::invalid_argument("Invalid standoff_m");
  planning::Planner planner(config);
  io::Camera camera(config["camera"], io::Camera::Output::Gray);
#ifdef RM_DRONE_LINUX_UART
  io::Serial serial(config["serial"]);
  // 仅用于漂移观测。首个有效反馈定义原点，丢码或撤销 Control 不重置积分。
  tools::VisualDebug::TrackPoint track;
  io::FlightState previous;
  const auto integrate = [&](const io::FlightState &sample) {
    tracker.push(sample);
    if (previous.valid) {
      const auto ns = sample.sample_timestamp_ns - previous.sample_timestamp_ns;
      if (ns > 100000000) {
        ++track.gaps;  // 超过 100 ms 缺失区间不外推
      } else if (ns > 0) {
        track.ne += sample.displacement_from(previous).head<2>();
      }
    }
    previous = sample;
  };
  tools::log(std::cerr, "UART: automatic tracking enabled");
#endif
  tools::VisualDebug debug(config, "traj_test", detector.calibration(), standoff);

  // 视觉线程只提交观测。无效帧也要入队，避免丢失目标后继续执行旧轨迹。
  vision::ObservationQueue observations;
  std::atomic<bool> stop{false};
  std::thread vision_thread([&] {
    try {
      while (!stop) {
        auto frame = camera.try_read_frame(10ms);  // 到帧即唤醒，停流时也能响应退出
        if (!frame) continue;
        const auto begin = Clock::now();
        auto result = detector.detect(frame->image, frame->received_at);
        const double ms = std::chrono::duration<double, std::milli>(Clock::now() - begin).count();
        observations.push(result.observation);
        debug.publish(std::move(frame->image), std::move(result), ms);
      }
    } catch (...) {
      observations.close(std::current_exception());
    }
  });

  std::exception_ptr failure;
  auto tick = Clock::now();
  try {
    while (!exiter.exit()) {
      const auto observation = observations.latest();
#ifdef RM_DRONE_LINUX_UART
      const auto state = serial.state(integrate);
#else
      io::FlightState state;  // 无串口平台仅按静止、水平朝北预览
      state.received = observation.captured;
      state.valid = true;
#endif
      const auto now = Clock::now();
      const auto target = tracker.update(observation, state, now);
      if (target) {
        // 沿ArUco 码外法线偏移 standoff 米，终点速度为零，机头朝向标志中心。
        planning::MotionState goal;
        goal.position = target->center + standoff * target->normal;
        goal.velocity.setZero();
        goal.yaw = target->center.head<2>().norm() > 1e-4
          ? std::atan2(target->center.y(), target->center.x()) : state.yaw;

        auto aligned = state;
        aligned.z += state.velocity.z() * target->feedback_age_s;
        planner.update(goal, aligned, now, tick);
      } else if (tracker.status() == tracking::TrackingState::TEMP_LOST) {
        planner.hold(state, now);
      } else {
        planner.reset();
      }
      const auto reference = planner.sample(now);
#ifdef RM_DRONE_LINUX_UART
      serial.send_reference(reference);
      debug.publish(state, planner.trajectory(), target, track);
#else
      const auto r = reference.value_or(planning::MotionReference{});
      tools::log(std::cout, "[REF only]", tools::motion_fields(r.vx, r.vy, r.z, r.yaw, r.yaw_rate));
      debug.publish(state, planner.trajectory(), target);
#endif

      // 50 Hz 采样发送，超时不追发。10 Hz 重规划由 Planner 管理。
      tick += 20ms;
      if (tick < Clock::now()) tick = Clock::now() + 20ms;
      std::this_thread::sleep_until(tick);
    }
  } catch (...) {
    failure = std::current_exception();
  }

  stop = true;
  vision_thread.join();
#ifdef RM_DRONE_LINUX_UART
  try {
    serial.send_shutdown();
  } catch (...) {
    if (!failure) failure = std::current_exception();
  }
#endif
  if (failure) std::rethrow_exception(failure);
  return 0;
} catch (const std::exception &e) {
  tools::log(std::cerr, "traj_test: ", e.what());
  return 1;
}
