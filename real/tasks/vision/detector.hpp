#pragma once

#include "tasks/vision/yolo.hpp"
#include <yaml-cpp/yaml.h>

namespace vision {

// 两种检测后端统一返回四个灯条端点：左上、左下、右下、右上。
struct Armor {
  std::vector<cv::Point2f> corners;
  bool large{false};           // 是否为大装甲板
  std::string color;           // 颜色：red 或 blue
  std::string kind;            // YOLO 类别名称，传统检测留空
  float confidence{0};        // YOLO 置信度，传统检测不提供
  int class_id{-1};            // YOLO 类别编号，传统检测为 -1
};

class Detector {
public:
  // 读取 YAML 并初始化选定的检测后端。
  explicit Detector(const std::string &config_path);
  explicit Detector(const YAML::Node &root);
  // 输入 BGR 彩色图像，返回当前帧的装甲板候选，不负责位姿解算。
  std::vector<Armor> detect(const cv::Mat &bgr);

private:
  struct Lightbar {
    cv::Point2f top, bottom, center;  // 图像坐标，单位 px
    double length, angle;  // 灯条长度（px）、朝向角（rad）
  };
  // 从图像提取符合颜色和几何条件的灯条。
  std::vector<Lightbar> find_bars(const cv::Mat &bgr) const;
  // 对灯条进行两两配对并筛选装甲板候选。
  std::vector<Armor> match_bars(const std::vector<Lightbar> &bars) const;

  std::string color_;  // 待检测颜色
  // 灰度阈值、灯条长宽比范围、最大倾斜角（rad）。
  double threshold_, min_bar_ratio_, max_bar_ratio_, max_bar_angle_;
  // 灯条最小长度（px）、面积（px²）、装甲板宽高比范围。
  double min_bar_length_, min_bar_area_, min_armor_ratio_, max_armor_ratio_;
  // 两侧最大长度比、直角误差（rad）、大小装甲板分界比例。
  double max_side_ratio_, max_rectangular_error_, large_ratio_;
  std::unique_ptr<rm_drone::YoloDetector> yolo_;  // 为空时使用传统 CV
};

}  // namespace vision
