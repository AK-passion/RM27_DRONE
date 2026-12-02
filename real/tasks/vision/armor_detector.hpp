// 装甲板检测接口：配置检测后端、物理尺寸和筛选条件，对外返回装甲板观测。
#pragma once
// 装甲识别（纯 C++17）：YOLO11 关键点 / 传统灯条配对 -> 共用 PnP（IPPE）、深度修正与 map 坐标转换。
// 移植自 ws/src/rm_drone_vision/src/armor_detector_node.cpp，去掉 ROS 通信、工作线程、预览窗口、
// 位姿历史插值与时效门限：图像、内参、深度点云、同步后的机体位姿都由调用方提供并负责时效。
#include <cstddef>
#include <memory>
#include <string>
#include <vector>

#include <Eigen/Core>
#include <Eigen/Geometry>
#include <opencv2/core.hpp>
#include <yaml-cpp/yaml.h>

#include "tools/types.hpp"
#include "tasks/vision/yolo_detector.hpp"

namespace rm_drone
{

struct ArmorDetectorConfig
{
  std::string enemy_color{"blue"};
  std::string backend{"yolo"};
  int color_threshold{70};
  int brightness_threshold{140};
  double min_bar_ratio{1.5};
  double max_bar_ratio{15.0};
  double max_bar_tilt_deg{40.0};
  double min_bar_area{3.0};
  double small_large_ratio_split{3.4};
  double light_bar_length{0.056};
  double small_armor_bar_distance{0.125};
  double large_armor_bar_distance{0.242};
  std::vector<double> cam_xyz{0.045, 0.025, 0.008};
  double cam_pitch{-0.17};
  std::vector<double> depth_cam_xyz{0.05, 0.0, -0.005};
  double depth_cam_pitch{0.15};
  bool use_depth_guidance{false};
  double max_reprojection_error{4.0};
  double min_distance{0.2};
  double max_distance{8.0};
  // yolo fields
  std::string yolo_model;
  std::string yolo_device{"CPU"};
  double yolo_score_threshold{0.7};
  double yolo_nms_threshold{0.3};
  int yolo_threads{2};
};

// 读取 configSection(root, "vision")。数值非法、颜色/后端名非法或 yolo 模式缺少模型路径时返回 false。
bool loadArmorDetectorConfig(const YAML::Node & root, ArmorDetectorConfig & config);

// 深度点云已经解析成深度光学系下的米制 XYZ（不是 PointCloud2 字节流）。
// 无效点用 NaN 表示并跳过；points 按行优先存放 width*height 个点。
struct DepthPointCloud
{
  double stamp_s{-1.0};
  std::size_t width{0}, height{0};
  std::vector<Vec3> points;  // row-major width*height, may contain NaN
};

class ArmorDetector
{
public:
  // 构造时按 cam_xyz/cam_pitch 与 depth_cam_xyz/depth_cam_pitch 求外参；
  // backend=="yolo" 时同时加载 OpenVINO 模型（参数非法会抛 std::invalid_argument / std::runtime_error）。
  explicit ArmorDetector(const ArmorDetectorConfig & config);

  // `T_map_base` 是图像采样时刻同步好的机体位姿；pose_ok=false 时只输出相机系位姿。
  // 返回值里的 stamp_s 直接用入参 stamp_s。
  //
  // 线程约定：本函数是逻辑只读的（检测结果只依赖入参），但 OpenVINO 的 InferRequest
  // 本身有状态，且 stats() 返回的快照也由最近一次调用写入；因此同一个实例必须由
  // 单一调用线程驱动，不能并发调用。
  ArmorDetectionArray detect(const cv::Mat & bgr, double stamp_s,
    const cv::Mat & K, const cv::Mat & D,
    const Eigen::Isometry3d & T_map_base, bool pose_ok,
    const DepthPointCloud * depth, cv::Mat * debug_image = nullptr) const;

  // 单相机实机用同一份 main.yaml 的 T_body_from_camera 覆盖构造时的
  // cam_xyz/cam_pitch。调用后再 detect()，相机-机体系以该完整刚体变换为准。
  void setBodyFromCamera(const Eigen::Isometry3d & T_body_camera);

  // 最近一次 detect() 的 YOLO 诊断统计（traditional 后端保持默认值）。
  const YoloStats & stats() const;

private:
  struct LightBar
  {
    cv::Point2f top, bottom, center;
    float length, width, tilt_deg;
  };

  struct Armor
  {
    LightBar left, right;
    bool large;
    std::vector<cv::Point2f> corners;  // 左上、左下、右下、右上
    std::string kind{};
    float confidence{0.f};
    int class_id{-1};
  };

  cv::Mat binarize(const cv::Mat & bgr) const;
  std::vector<LightBar> findBars(const cv::Mat & bin) const;
  std::vector<Armor> matchBars(const std::vector<LightBar> & bars) const;
  // 投影邻域中值测距 + 板面拟合；成功时原地更新 center / orientation。
  bool refineDepth(const cv::Mat & K, const DepthPointCloud * depth, Eigen::Vector3d & center,
    Eigen::Matrix3d & orientation, double hw, double hh, bool & plane_ok) const;

  ArmorDetectorConfig cfg_;
  Eigen::Matrix3d R_base_cam_{Eigen::Matrix3d::Identity()};
  Eigen::Vector3d t_base_cam_{Eigen::Vector3d::Zero()};
  Eigen::Matrix3d R_cam_depth_{Eigen::Matrix3d::Identity()};
  Eigen::Vector3d t_cam_depth_{Eigen::Vector3d::Zero()};
  std::unique_ptr<YoloDetector> yolo_;
  // 仅作诊断快照；detect() 是 const，所以这里标记 mutable。单线程调用前提下无数据竞争。
  mutable YoloStats stats_;
};

}  // namespace rm_drone
