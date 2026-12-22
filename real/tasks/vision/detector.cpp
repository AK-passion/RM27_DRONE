// 传统灯条检测参考 sp_vision/tasks/auto_aim/detector.cpp 的几何筛选流程。
#include "tasks/vision/detector.hpp"
#include "tools/config.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <opencv2/imgproc.hpp>

namespace vision {
Detector::Detector(const std::string &config_path)
  : Detector(tools::load(config_path)) {}

Detector::Detector(const YAML::Node &root)
{
  // 读取视觉配置；仅为所选后端初始化所需参数。
  const auto config = root["vision"];
  const bool use_traditional = tools::read<bool>(config, "use_traditional");
  color_ = tools::read<std::string>(config, "enemy_color");
  if (color_ != "red" && color_ != "blue")
    throw std::invalid_argument("enemy_color must be red or blue");
  if (!use_traditional) {
    yolo_ = std::make_unique<rm_drone::YoloDetector>(
      tools::read<std::string>(config, "yolo_model"),
      tools::read<std::string>(config, "yolo_device"), color_,
      tools::read<float>(config, "yolo_score_threshold"),
      tools::read<float>(config, "yolo_nms_threshold"),
      tools::read<int>(config, "yolo_threads"));
    return;
  }

  // 传统检测参数：配置中的角度以度为单位，内部统一使用弧度。
  threshold_ = tools::read<double>(config, "brightness_threshold");
  min_bar_ratio_ = tools::read<double>(config, "min_bar_ratio");
  max_bar_ratio_ = tools::read<double>(config, "max_bar_ratio");
  max_bar_angle_ = tools::read<double>(config, "max_bar_tilt_deg") * CV_PI / 180;
  min_bar_length_ = tools::read<double>(config, "min_bar_length");
  min_bar_area_ = tools::read<double>(config, "min_bar_area");
  min_armor_ratio_ = tools::read<double>(config, "min_armor_ratio");
  max_armor_ratio_ = tools::read<double>(config, "max_armor_ratio");
  max_side_ratio_ = tools::read<double>(config, "max_side_ratio");
  max_rectangular_error_ = tools::read<double>(config, "max_rectangular_error_deg") * CV_PI / 180;
  large_ratio_ = tools::read<double>(config, "small_large_ratio_split");
  // 检查参数是否合法，避免无效阈值进入图像处理。
  for (double x : {threshold_, min_bar_ratio_, max_bar_ratio_, max_bar_angle_,
    min_bar_length_, min_bar_area_, min_armor_ratio_, max_armor_ratio_,
    max_side_ratio_, max_rectangular_error_, large_ratio_}) {
    if (!std::isfinite(x) || x <= 0) throw std::invalid_argument("Invalid traditional detector threshold");
  }
  if (threshold_ > 255 || min_bar_ratio_ >= max_bar_ratio_ ||
      min_armor_ratio_ >= max_armor_ratio_ || max_side_ratio_ < 1 ||
      max_bar_angle_ >= CV_PI/2 || max_rectangular_error_ >= CV_PI/2)
    throw std::invalid_argument("Invalid traditional detector geometry");
}

std::vector<Detector::Lightbar> Detector::find_bars(const cv::Mat &bgr) const
{
  // 灰度二值化后提取轮廓，避免颜色差分导致灯条中心丢失。
  cv::Mat gray, binary;
  cv::cvtColor(bgr, gray, cv::COLOR_BGR2GRAY);
  cv::threshold(gray, binary, threshold_, 255, cv::THRESH_BINARY);
  std::vector<std::vector<cv::Point>> contours;
  // 仅提取外部轮廓，并保留完整轮廓点供颜色统计使用。
  cv::findContours(binary, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_NONE);
  std::vector<Lightbar> bars;
  for (const auto &contour : contours) {
    if (cv::contourArea(contour) < min_bar_area_) continue;
    // 求轮廓的最小外接旋转矩形，近似灯条形状。
    const auto rect = cv::minAreaRect(contour);
    cv::Point2f pts[4];
    rect.points(pts);
    // 按图像 y 坐标排序，取上下短边中点作为灯条端点。
    std::sort(pts, pts + 4, [](auto a, auto b) { return a.y < b.y; });
    const auto top = (pts[0] + pts[1]) * 0.5f;
    const auto bottom = (pts[2] + pts[3]) * 0.5f;
    const auto direction = bottom - top;
    const double length = cv::norm(direction), width = cv::norm(pts[0] - pts[1]);
    // 角度相对图像 x 轴，竖直向下对应 pi/2。
    const double angle = std::atan2(direction.y, direction.x);
    if (width <= 0 || length < min_bar_length_ || length / width < min_bar_ratio_ ||
        length / width > max_bar_ratio_ || std::abs(angle - CV_PI/2) > max_bar_angle_) continue;

    // 统计轮廓上的红、蓝通道，仅保留指定颜色。
    double red = 0, blue = 0;
    for (const auto &point : contour) {
      const auto pixel = bgr.at<cv::Vec3b>(point);
      red += pixel[2];
      blue += pixel[0];
    }
    if ((color_ == "red" && red <= blue) || (color_ == "blue" && blue <= red)) continue;
    bars.push_back({top, bottom, rect.center, length, angle});
  }
  // 从左到右排列灯条，便于后续配对。
  std::sort(bars.begin(), bars.end(), [](const auto &a, const auto &b) {
    return a.center.x < b.center.x;
  });
  return bars;
}

std::vector<Armor> Detector::match_bars(const std::vector<Lightbar> &bars) const
{
  std::vector<Armor> armors;
  // 遍历灯条组合，每对灯条只检查一次。
  for (std::size_t i = 0; i < bars.size(); ++i) {
    for (std::size_t j = i + 1; j < bars.size(); ++j) {
      const auto &left = bars[i], &right = bars[j];
      // 两灯条中心连线决定候选宽度和图像中的倾斜方向。
      const auto delta = right.center - left.center;
      const double ratio = cv::norm(delta) / std::max(left.length, right.length);
      const double side_ratio = std::max(left.length, right.length) / std::min(left.length, right.length);
      const double roll = std::atan2(delta.y, delta.x);
      const double error = std::max(std::abs(left.angle - roll - CV_PI/2),
                                    std::abs(right.angle - roll - CV_PI/2));
      // SP 的装甲几何判据：宽高比、两侧长度比、矩形角度误差。
      if (ratio < min_armor_ratio_ || ratio > max_armor_ratio_ ||
          side_ratio > max_side_ratio_ || error > max_rectangular_error_) continue;
      // 排除中间夹有其他灯条的组合，减少错误跨灯条配对。
      bool blocked = false;
      for (std::size_t k = i + 1; k < j; ++k) {
        if (bars[k].center.y > std::min(left.top.y, right.top.y) &&
            bars[k].center.y < std::max(left.bottom.y, right.bottom.y)) blocked = true;
      }
      if (blocked) continue;
      // 统一角点顺序，大小装甲板根据宽高比分界判断。
      armors.push_back({{left.top, left.bottom, right.bottom, right.top},
                        ratio > large_ratio_, color_, "", 0.f, -1});
    }
  }
  return armors;
}

std::vector<Armor> Detector::detect(const cv::Mat &bgr)
{
  // 检查图像格式；传统检测和 YOLO 均使用 BGR 彩色图。
  if (bgr.empty() || bgr.type() != CV_8UC3) return {};
  // 使用同一个对外接口，按构造时选定的后端执行。
  if (!yolo_) return match_bars(find_bars(bgr));
  std::vector<Armor> armors;
  // 将 YOLO 输出转换为与传统检测一致的数据结构。
  for (const auto &d : yolo_->Detect(bgr)) {
    armors.push_back({std::vector<cv::Point2f>(d.corners.begin(), d.corners.end()),
                      d.large, color_, d.kind, d.confidence, d.class_id});
  }
  return armors;
}
}  // namespace vision
