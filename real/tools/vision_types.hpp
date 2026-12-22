#pragma once
#include "tools/types.hpp"
#include <opencv2/core.hpp>

namespace rm_drone {

// 视觉算法的单帧结果。规划只复制 observation，原始角点和尺寸留给观测诊断。
struct Detection {
  Observation observation;
  std::string status;
  int id{-1};
  std::string label;
  double width_m{}, height_m{};
  std::vector<cv::Point2f> corners;
  std::vector<std::vector<cv::Point2f>> rejected;
};

}  // namespace rm_drone
