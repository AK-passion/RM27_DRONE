#pragma once

#include <array>
#include <cstdint>
#include <string>
#include <vector>
#include <Eigen/Geometry>
#include <opencv2/core.hpp>

namespace armor {

// 两种检测后端统一返回四个灯条端点：左上、左下、右下、右上。
struct Armor {
  std::vector<cv::Point2f> corners;
  bool large{false};           // 是否为大装甲板
  std::string color;           // 颜色：red 或 blue
  std::string kind;            // YOLO 类别名称，传统检测留空
  float confidence{0};        // YOLO 置信度，传统检测不提供
  int class_id{-1};            // YOLO 类别编号，传统检测为 -1
};

enum class ArmorType : std::uint8_t
{
  Small = 0,
  Large = 1
};

struct ArmorDetection
{
  ArmorType armor_type{ArmorType::Small};
  std::string color;  // red / blue
  std::string kind;   // base / outpost; empty for the traditional light-bar backend
  float confidence{0.0f};
  int class_id{-1};
  Eigen::Vector3d camera_translation{Eigen::Vector3d::Zero()};  // armour centre in camera optical frame
  Eigen::Quaterniond camera_rotation{Eigen::Quaterniond::Identity()}; // camera <- armour
  float distance{0.0f};
  float reprojection_error{0.0f};
  std::array<float, 8> corners{};  // image (x,y) x 4: TL, BL, BR, TR
};

struct ArmorDetectionArray
{
  double stamp_s{-1.0};
  std::vector<ArmorDetection> armors;
};

}  // namespace armor
