// 独立装甲板观测：只采集图像、识别和显示，不连接飞控。
#include "io/camera/camera.hpp"
#include "tasks/vision/detector.hpp"
#include "tasks/vision/solver.hpp"
#include "tools/config.hpp"
#include "tools/visual_debug.hpp"

#include <chrono>
#include <iostream>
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

    vision::Detector detector(config_path);
    vision::Solver solver(config_path);
    io::Camera camera(tools::read<std::string>(camera_config, "device"),
      calibration.width, calibration.height, tools::read<int>(camera_config, "rotation_deg"),
      rm_drone::get(camera_config, "mjpg_fps", 0));
    tools::Telemetry telemetry(rm_drone::get(config, "debug", false), "armor_test");
    const double small_width = tools::read<double>(vision_config, "small_armor_bar_distance");
    const double large_width = tools::read<double>(vision_config, "large_armor_bar_distance");
    const double height = tools::read<double>(vision_config, "light_bar_length");
    using Clock = std::chrono::steady_clock;
    auto last_report = Clock::now();
    std::size_t count = 0;

    while (true) {
      auto frame = camera.read_frame();
      const auto start = Clock::now();
      const auto candidates = detector.detect(frame.image);
      const auto detections = solver.solve(candidates,
        std::chrono::duration<double>(frame.received_at.time_since_epoch()).count());
      const double ms = std::chrono::duration<double, std::milli>(Clock::now() - start).count();
      ++count;

      if (telemetry.enabled()) {
        auto scene = tools::body_scene(calibration);
        for (const auto &candidate : candidates)
          tools::draw_corners(frame.image, candidate.corners, {0, 255, 255});
        for (const auto &d : detections.armors) {
          Eigen::Isometry3d camera_from_armor = Eigen::Isometry3d::Identity();
          camera_from_armor.linear() = d.camera_rotation.toRotationMatrix();
          camera_from_armor.translation() = d.camera_translation;
          const auto body_from_armor = calibration.body_from_camera * camera_from_armor;
          const double width = d.armor_type == rm_drone::ArmorType::Large ? large_width : small_width;
          scene.push_back(tools::scene_box(body_from_armor, {width, height, 0.003},
            {0.25, 0.25, 0.25, 0.8}));
          // 两侧灯条用实际中心间距和高度表示，厚度仅为示意。
          for (double x : {-width / 2, width / 2}) {
            Eigen::Isometry3d bar = body_from_armor;
            bar.translate(Eigen::Vector3d(x, 0, 0));
            const std::array<double, 4> color = d.color == "red" ?
              std::array<double, 4>{1, 0.1, 0.1, 1} : std::array<double, 4>{0.1, 0.3, 1, 1};
            scene.push_back(tools::scene_box(bar, {0.004, height, 0.006}, color, false));
          }
          std::vector<cv::Point2f> corners;
          for (int i = 0; i < 4; ++i) corners.emplace_back(d.corners[2*i], d.corners[2*i+1]);
          tools::draw_corners(frame.image, corners, {0, 255, 0});
          cv::Matx33d rotation;
          for (int r = 0; r < 3; ++r)
            for (int c = 0; c < 3; ++c) rotation(r,c) = camera_from_armor.linear()(r,c);
          cv::Vec3d r_vec;
          cv::Rodrigues(rotation, r_vec);
          const auto t = d.camera_translation;
          cv::drawFrameAxes(frame.image, calibration.intrinsics, calibration.distortion,
            r_vec, cv::Vec3d(t.x(), t.y(), t.z()), static_cast<float>(height));
        }
        telemetry.publish(frame.image, {{"candidates", static_cast<double>(candidates.size())},
          {"valid_poses", static_cast<double>(detections.armors.size())}, {"processing_ms", ms}});
        telemetry.publish_scene(scene);
      }

      const auto now = Clock::now();
      const double seconds = std::chrono::duration<double>(now - last_report).count();
      if (seconds >= 1) {
        std::cout << "FPS=" << count / seconds << " candidates=" << candidates.size()
                  << " poses=" << detections.armors.size() << " processing_ms=" << ms << std::endl;
        for (const auto &d : detections.armors) {
          const Eigen::Vector3d p = calibration.body_from_camera * d.camera_translation;
          std::cout << "body FRD xyz (m): " << p.transpose()
                    << " reprojection_px=" << d.reprojection_error << '\n';
        }
        last_report = now;
        count = 0;
      }
    }
  } catch (const std::exception &e) {
    std::cerr << "armor_test: " << e.what() << '\n';
    return 1;
  }
}
