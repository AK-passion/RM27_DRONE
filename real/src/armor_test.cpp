// 固定机库装甲板引导。Linux 下启动后自动连接串口。
#include "io/camera/camera.hpp"
#include "io/serial/serial.hpp"
#include "tasks/vision/detector.hpp"
#include "tasks/vision/solver.hpp"
#include "tasks/planning/planner.hpp"
#include "tools/config.hpp"
#include "tools/exiter.hpp"
#include "tools/log_timestamp.hpp"
#include "tools/thread_safe_queue.hpp"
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
  vision::Detector detector(config);
  vision::Solver solver(config);
  rm_drone::Planner planner(config);
  io::Camera camera(config["camera"], io::Camera::Output::Bgr);
#ifdef RM_DRONE_LINUX_UART
  io::Serial serial(config["serial"]);
  std::cerr << tools::log_timestamp() << "UART: automatic tracking enabled\n";
#endif
  tools::VisualDebug debug(config, "armor_test", solver.calibration(), planner.standoff());

  // 视觉线程只提交观测。无效帧也要入队，避免丢失目标后继续执行旧轨迹。
  tools::ThreadSafeQueue<rm_drone::Observation> observations(8);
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

  rm_drone::Observation target;
  std::exception_ptr failure;
  auto tick = Clock::now();
  try {
    while (!exiter.exit()) {
      // 同轮出现无效帧就撤销本轮控制，仍保留最新观测供下一轮使用。
      bool lost = false;
      while (auto obs = observations.pop_for(0ms)) {
        lost |= !obs->valid();
        target = std::move(*obs);
      }
#ifdef RM_DRONE_LINUX_UART
      const auto state = serial.state();
#else
      rm_drone::FlightState state;  // 无串口平台仅按静止、水平朝北预览
      state.received = target.captured;
      state.valid = true;
#endif
      const auto now = Clock::now();
      if (lost) planner.reset();
      else planner.update(target, state, now, tick);

      const auto packet = io::make_packet(planner.sample(now));
#ifdef RM_DRONE_LINUX_UART
      serial.send(packet);
      io::log_command(packet, true);
#else
      io::log_command(packet, false);
#endif
      debug.publish(state, planner.trajectory());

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
    const io::TxPacket end{0, 0, 0, 0, 0};
    serial.send(end);
    io::log_command(end, true);
  } catch (...) {
    if (!failure) failure = std::current_exception();
  }
#endif
  if (failure) std::rethrow_exception(failure);
  return 0;
} catch (const std::exception &e) {
  std::cerr << tools::log_timestamp() << "armor_test: " << e.what() << '\n';
  return 1;
}
