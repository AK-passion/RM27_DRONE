// 独立 ArUco 观测：只采集、识别和显示，不连接飞控。
#include "io/camera/camera.hpp"
#include "tasks/localization/marker.hpp"
#include "tools/config.hpp"
#include "tools/visual_debug.hpp"

#include <chrono>
#include <cmath>
#include <iostream>
#include <limits>
#include <stdexcept>
#include <opencv2/core/utility.hpp>

const std::string keys =
  "{help h usage ? | | 输出命令行参数说明}"
  "{@config-path | real/configs/main.yaml | yaml 配置文件路径}";

int main(int argc, char **argv)
{
  cv::CommandLineParser cli(argc, argv, keys);
  if (cli.has("help")) { cli.printMessage(); return 0; }
  const auto config_path = cli.get<std::string>(0);
  if (!cli.check()) { cli.printErrors(); return 1; }

  try {
    const auto config = tools::load(config_path);
    const auto camera_config = config["camera"];
    const auto vision_config = config["vision"];
    rm_drone::CameraCalibration calibration;
    std::string error;
    if (!rm_drone::loadCameraCalibration(config_path, calibration, &error))
      throw std::invalid_argument(error);
    const int dictionary = tools::read<int>(vision_config, "landing_dictionary_id");
    const int id = tools::read<int>(vision_config, "landing_marker_id");
    const float side = tools::read<float>(vision_config, "landing_marker_side_m");
    const double min_distance = tools::read<double>(vision_config, "landing_min_distance");
    const double max_distance = tools::read<double>(vision_config, "landing_max_distance");
    const double max_error = tools::read<double>(vision_config, "landing_max_reprojection_error");
    if (!std::isfinite(side) || side <= 0 || !std::isfinite(min_distance) || min_distance <= 0 ||
        !std::isfinite(max_distance) || max_distance <= min_distance ||
        !std::isfinite(max_error) || max_error <= 0)
      throw std::invalid_argument("Invalid marker size or observation limits");

    io::Camera camera(tools::read<std::string>(camera_config, "device"),
      calibration.width, calibration.height, tools::read<int>(camera_config, "rotation_deg"),
      rm_drone::get(camera_config, "mjpg_fps", 0));
    tools::Telemetry telemetry(rm_drone::get(config, "debug", false), "aruco_test");
    using Clock = std::chrono::steady_clock;
    auto last_report = Clock::now();
    std::size_t count = 0;
    while (true) {
      auto frame = camera.read_frame();
      const auto start = Clock::now();
      const auto observation = landing::detect_marker(frame.image, calibration.intrinsics,
        calibration.distortion, dictionary, id, side);
      const double distance = observation ? cv::norm(observation->t_vec) : 0;
      const bool valid = observation && distance >= min_distance && distance <= max_distance &&
        observation->reprojection_error <= max_error;
      const double ms = std::chrono::duration<double, std::milli>(Clock::now() - start).count();
      Eigen::Isometry3d body_from_marker = Eigen::Isometry3d::Identity();
      if (valid) body_from_marker = calibration.body_from_camera *
        tools::camera_pose(observation->r_vec, observation->t_vec);
      ++count;

      if (telemetry.enabled()) {
        auto scene = tools::body_scene(calibration);
        if (observation) {
          tools::draw_corners(frame.image, observation->corners,
            valid ? cv::Scalar(0, 255, 0) : cv::Scalar(0, 255, 255));
        }
        if (valid) {
          // 标记局部坐标：X 向右、Y 向上、Z 指向码外。
          scene.push_back(tools::scene_box(body_from_marker, {side, side, 0.002}, {0.9,0.9,0.9,1}));
          cv::drawFrameAxes(frame.image, calibration.intrinsics, calibration.distortion,
            observation->r_vec, observation->t_vec, side / 2);
          cv::putText(frame.image, "ID " + std::to_string(id), observation->corners.front(),
            cv::FONT_HERSHEY_SIMPLEX, 0.5, {0, 255, 0}, 1);
        }
        telemetry.publish(frame.image, {{"valid_pose", valid ? 1.0 : 0.0},
          {"marker_id", static_cast<double>(id)}, {"processing_ms", ms},
          {"reprojection_px", observation ? observation->reprojection_error :
            std::numeric_limits<double>::quiet_NaN()}});
        telemetry.publish_scene(scene);
      }

      const auto now = Clock::now();
      const double seconds = std::chrono::duration<double>(now - last_report).count();
      if (seconds >= 1) {
        std::cout << "FPS=" << count / seconds << " marker_id=" << id << " valid=" << valid
                  << " processing_ms=" << ms;
        if (valid) std::cout << " body FRD xyz (m)=" << body_from_marker.translation().transpose()
          << " reprojection_px=" << observation->reprojection_error;
        std::cout << std::endl;
        last_report = now;
        count = 0;
      }
    }
  } catch (const std::exception &e) {
    std::cerr << "aruco_test: " << e.what() << '\n';
    return 1;
  }
}
