// USB 相机独立诊断：连续读取原始图像，统计帧率并保存一张预览图。
#include "io/camera/camera.hpp"
#include "tools/config.hpp"
#include "tools/telemetry.hpp"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <filesystem>
#include <iomanip>
#include <iostream>
#include <stdexcept>
#include <string>
#include <opencv2/core/utility.hpp>
#include <opencv2/imgcodecs.hpp>

namespace {
namespace fs = std::filesystem;
using Clock = std::chrono::steady_clock;

constexpr const char *keys =
  "{help h usage ? |                        | Show help }"
  "{@config-path   | real/configs/main.yaml | YAML configuration path }"
  "{device         | auto                   | USB device; auto uses camera.device }"
  "{width w        | 0                      | Width; 0 uses camera.image_width }"
  "{height         | 0                      | Height; 0 uses camera.image_height }"
  "{seconds        | 10                     | Test duration in seconds }"
  "{output         | real/assets/record/camera_test.png | Latest captured image }";
}

int main(int argc, char **argv)
{
  cv::CommandLineParser cli(argc, argv, keys);
  if (cli.has("help")) {
    cli.printMessage();
    return 0;
  }
  const auto config_path = cli.get<std::string>(0);
  auto device = cli.get<std::string>("device");
  const int requested_width = cli.get<int>("width");
  const int requested_height = cli.get<int>("height");
  const double seconds = cli.get<double>("seconds");
  const fs::path output = cli.get<std::string>("output");
  if (!cli.check()) {
    cli.printErrors();
    return 1;
  }

  try {
    const auto root = tools::load(config_path);
    const auto config = root["camera"];
    tools::Telemetry telemetry(rm_drone::get(root, "debug", false), "camera_test");
    if (device == "auto") device = tools::read<std::string>(config, "device");
    const int width = requested_width == 0 ?
      tools::read<int>(config, "image_width") : requested_width;
    const int height = requested_height == 0 ?
      tools::read<int>(config, "image_height") : requested_height;
    if (width <= 0 || height <= 0 || !std::isfinite(seconds) || seconds <= 0 ||
        output.empty()) {
      throw std::invalid_argument("Set positive width, height, seconds and an output path");
    }

    // 使用与轨迹测试相同的相机驱动、分辨率检查和 180 度旋转逻辑。
    std::cout << "Opening " << device << " at " << width << 'x' << height << std::endl;
    io::Camera camera(device, width, height, tools::read<int>(config, "rotation_deg"),
      rm_drone::get(config, "mjpg_fps", 0));
    const auto first = camera.read_frame();
    if (first.image.empty()) throw std::runtime_error("Empty first frame");
    std::cout << "First frame: " << first.image.cols << 'x' << first.image.rows
              << ", channels=" << first.image.channels() << ", type=" << first.image.type()
              << std::endl;

    // 时间戳是主机接收时刻；统计消费者实际获得的帧率，不冒充硬件曝光频率。
    const auto start = Clock::now();
    auto previous = first.received_at;
    auto last_report = start;
    std::size_t count = 1, last_count = 1;
    double max_gap_ms = 0.0, fps = 0.0;
    cv::Mat latest = first.image;
    telemetry.publish(latest, {{"宽度 / px", static_cast<double>(width)},
      {"高度 / px", static_cast<double>(height)}, {"通道", static_cast<double>(latest.channels())},
      {"帧数", 0.0}, {"FPS", 0.0}, {"最大帧间隔 / ms", 0.0}});
    while (std::chrono::duration<double>(Clock::now() - start).count() < seconds) {
      const auto frame = camera.read_frame();
      if (frame.image.empty() || frame.image.size() != first.image.size())
        throw std::runtime_error("Invalid frame");
      if (frame.received_at <= previous)
        throw std::runtime_error("Camera timestamps are not strictly increasing");
      const double gap_ms = std::chrono::duration<double, std::milli>(
        frame.received_at - previous).count();
      max_gap_ms = std::max(max_gap_ms, gap_ms);
      previous = frame.received_at;
      latest = frame.image;
      ++count;
      const auto now = Clock::now();
      const double elapsed = std::chrono::duration<double>(now - last_report).count();
      if (elapsed >= 1.0) {
        fps = (count - last_count) / elapsed;
        std::cout << std::fixed << std::setprecision(1)
                  << "Frames: " << count << " | FPS: " << fps
                  << " | Max frame gap: " << max_gap_ms << " ms" << std::endl;
        last_report = now;
        last_count = count;
      }
      telemetry.publish(latest, {{"帧数", static_cast<double>(count)}, {"FPS", fps},
        {"宽度 / px", static_cast<double>(width)}, {"高度 / px", static_cast<double>(height)},
        {"通道", static_cast<double>(latest.channels())}, {"最大帧间隔 / ms", max_gap_ms}});
    }

    // 结束时保存全分辨率图像；debug 开启时的预览编码计入测试负载。
    const double elapsed = std::chrono::duration<double>(Clock::now() - start).count();
    if (!output.parent_path().empty()) fs::create_directories(output.parent_path());
    if (!cv::imwrite(output.string(), latest)) throw std::runtime_error("Cannot save image");
    std::cout << "Camera test completed: " << count << " frames, elapsed "
              << elapsed << " s, max frame gap " << max_gap_ms << " ms\n"
              << "Snapshot: " << fs::absolute(output) << std::endl;
  } catch (const std::exception &e) {
    std::cerr << "camera_test: " << e.what() << std::endl;
    return 1;
  }
  return 0;
}
