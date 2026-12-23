// 固定机库装甲板引导。Linux 下启动后自动连接串口。
#include "io/camera/camera.hpp"
#include "io/serial/serial.hpp"
#include "tasks/armor/detector.hpp"
#include "tasks/armor/solver.hpp"
#include "tasks/planning/planner.hpp"
#include "tasks/tracking/tracker.hpp"
#include "tools/config.hpp"
#include "tools/exiter.hpp"
#include "tools/logger.hpp"
#include "tools/vision_types.hpp"
#include "tools/visual_debug.hpp"

#include <atomic>
#include <chrono>
#include <exception>
#include <iostream>
#include <thread>
#include <utility>

using namespace std::chrono_literals;
using Clock = std::chrono::steady_clock;

int main(int argc, char **argv)
try {
  const auto config = tools::load(tools::config_path(argc, argv));
  tools::Exiter exiter;
  cv::setNumThreads(2);
  armor::Detector detector(config);
  armor::Solver solver(config);
  tracking::Tracker tracker(config);
  planning::Planner planner(config);
  io::Camera camera(config["camera"], io::Camera::Output::Bgr);
#ifdef RM_DRONE_LINUX_UART
  io::Serial serial(config["serial"]);
  tools::log(std::cerr, "UART: automatic tracking enabled");
#endif
  tools::VisualDebug debug(config, "armor_test", solver.calibration(), planner.standoff());

  // 视觉线程只提交观测。无效帧也要入队，避免丢失目标后继续执行旧轨迹。
  vision::ObservationQueue observations;
  std::atomic<bool> stop{false};
  std::thread vision_thread([&] {
    try {
      while (!stop) {
        auto frame = camera.try_read_frame(10ms);  // 到帧即唤醒，停流时也能响应退出
        if (!frame) continue;
        const auto begin = Clock::now();
        auto candidates = detector.detect(frame->image);
        auto result = solver.solve_panel(std::move(candidates), frame->received_at);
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
      const auto state = serial.state([&](const io::FlightState &s) { tracker.push(s); });
#else
      io::FlightState state;  // 无串口平台仅按静止、水平朝北预览
      state.received = observation.captured;
      state.valid = true;
#endif
      const auto now = Clock::now();
      const auto target = tracker.update(observation, state, now);
      planner.update(target, state, now, tick);
      const auto reference = planner.sample(now);
#ifdef RM_DRONE_LINUX_UART
      serial.send_reference(reference);
#else
      const auto r = reference.value_or(planning::MotionReference{});
      tools::log(std::cout, "[REF only]", tools::motion_fields(r.vx, r.vy, r.z, r.yaw));
#endif
      debug.publish(state, planner.trajectory(), target);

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
  tools::log(std::cerr, "armor_test: ", e.what());
  return 1;
}
