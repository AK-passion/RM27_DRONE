// 装甲板处理：检测图像特征，再根据相机标定和板的尺寸求位姿。
// 装甲识别（纯 C++17）：灯条/关键点 -> PnP（IPPE）-> 深度平面校正 -> map 位姿。
// 与 ROS 节点的差异只在输入输出边界：没有订阅/发布、没有位姿历史插值、没有时效门限、
// 没有预览窗口和调试话题；调用方负责时间同步与新鲜度判断。
#include "tasks/vision/armor_detector.hpp"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <stdexcept>

#include <Eigen/Dense>
#include <opencv2/calib3d.hpp>
#include <opencv2/imgproc.hpp>

#include "tools/config.hpp"

namespace rm_drone
{

namespace
{
bool finitePositive(double value)
{
  return std::isfinite(value) && value > 0.0;
}

bool finiteXyz(const std::vector<double> & values)
{
  return values.size() == 3 && std::isfinite(values[0]) && std::isfinite(values[1]) &&
         std::isfinite(values[2]);
}
}  // namespace

bool loadArmorDetectorConfig(const YAML::Node & root, ArmorDetectorConfig & config)
{
  try {
    const YAML::Node node = configSection(root, "vision");
    ArmorDetectorConfig parsed = config;
    parsed.enemy_color = get(node, "enemy_color", parsed.enemy_color);
    parsed.backend = get(node, "detector_backend", parsed.backend);
    parsed.color_threshold = get(node, "color_threshold", parsed.color_threshold);
    parsed.brightness_threshold = get(node, "brightness_threshold", parsed.brightness_threshold);
    parsed.min_bar_ratio = get(node, "min_bar_ratio", parsed.min_bar_ratio);
    parsed.max_bar_ratio = get(node, "max_bar_ratio", parsed.max_bar_ratio);
    parsed.max_bar_tilt_deg = get(node, "max_bar_tilt_deg", parsed.max_bar_tilt_deg);
    parsed.min_bar_area = get(node, "min_bar_area", parsed.min_bar_area);
    parsed.small_large_ratio_split = get(node, "small_large_ratio_split", parsed.small_large_ratio_split);
    parsed.light_bar_length = get(node, "light_bar_length", parsed.light_bar_length);
    parsed.small_armor_bar_distance = get(node, "small_armor_bar_distance", parsed.small_armor_bar_distance);
    parsed.large_armor_bar_distance = get(node, "large_armor_bar_distance", parsed.large_armor_bar_distance);
    parsed.cam_xyz = getVec(node, "cam_xyz", parsed.cam_xyz);
    parsed.cam_pitch = get(node, "cam_pitch", parsed.cam_pitch);
    parsed.depth_cam_xyz = getVec(node, "depth_cam_xyz", parsed.depth_cam_xyz);
    parsed.depth_cam_pitch = get(node, "depth_cam_pitch", parsed.depth_cam_pitch);
    parsed.use_depth_guidance = get(node, "use_depth_guidance", parsed.use_depth_guidance);
    parsed.max_reprojection_error = get(node, "max_reprojection_error", parsed.max_reprojection_error);
    parsed.min_distance = get(node, "min_distance", parsed.min_distance);
    parsed.max_distance = get(node, "max_distance", parsed.max_distance);
    parsed.yolo_model = get(node, "yolo_model", parsed.yolo_model);
    parsed.yolo_device = get(node, "yolo_device", parsed.yolo_device);
    parsed.yolo_score_threshold = get(node, "yolo_score_threshold", parsed.yolo_score_threshold);
    parsed.yolo_nms_threshold = get(node, "yolo_nms_threshold", parsed.yolo_nms_threshold);
    parsed.yolo_threads = get(node, "yolo_threads", parsed.yolo_threads);

    if ((parsed.enemy_color != "red" && parsed.enemy_color != "blue") ||
      (parsed.backend != "yolo" && parsed.backend != "traditional") ||
      parsed.color_threshold < 0 || parsed.color_threshold > 255 ||
      parsed.brightness_threshold < 0 || parsed.brightness_threshold > 255 ||
      !finitePositive(parsed.min_bar_ratio) || !finitePositive(parsed.max_bar_ratio) ||
      parsed.max_bar_ratio <= parsed.min_bar_ratio ||
      !finitePositive(parsed.max_bar_tilt_deg) || parsed.max_bar_tilt_deg >= 90.0 ||
      !finitePositive(parsed.min_bar_area) || !finitePositive(parsed.small_large_ratio_split) ||
      !finitePositive(parsed.light_bar_length) || !finitePositive(parsed.small_armor_bar_distance) ||
      !finitePositive(parsed.large_armor_bar_distance) ||
      !finiteXyz(parsed.cam_xyz) || !std::isfinite(parsed.cam_pitch) ||
      !finiteXyz(parsed.depth_cam_xyz) || !std::isfinite(parsed.depth_cam_pitch) ||
      !finitePositive(parsed.max_reprojection_error) ||
      !finitePositive(parsed.min_distance) || !finitePositive(parsed.max_distance) ||
      parsed.max_distance <= parsed.min_distance ||
      !finitePositive(parsed.yolo_score_threshold) || parsed.yolo_score_threshold > 1.0 ||
      !finitePositive(parsed.yolo_nms_threshold) || parsed.yolo_nms_threshold > 1.0 ||
      parsed.yolo_threads < 1 || parsed.yolo_device.empty() ||
      (parsed.backend == "yolo" && parsed.yolo_model.empty())) {
      return false;
    }
    config = parsed;
    return true;
  } catch (const std::exception &) {
    return false;
  }
}

ArmorDetector::ArmorDetector(const ArmorDetectorConfig & config)
: cfg_(config)
{
  if ((cfg_.enemy_color != "red" && cfg_.enemy_color != "blue") ||
    (cfg_.backend != "yolo" && cfg_.backend != "traditional") ||
    !finiteXyz(cfg_.cam_xyz) || !std::isfinite(cfg_.cam_pitch) ||
    !finiteXyz(cfg_.depth_cam_xyz) || !std::isfinite(cfg_.depth_cam_pitch) ||
    !finitePositive(cfg_.light_bar_length) || !finitePositive(cfg_.small_armor_bar_distance) ||
    !finitePositive(cfg_.large_armor_bar_distance)) {
    throw std::invalid_argument("invalid ArmorDetectorConfig (color/backend/extrinsics/sizes)");
  }

  const Eigen::Matrix3d Ry = Eigen::AngleAxisd(cfg_.cam_pitch, Eigen::Vector3d::UnitY()).toRotationMatrix();
  Eigen::Matrix3d R_link_opt;
  R_link_opt << 0, 0, 1, -1, 0, 0, 0, -1, 0;
  R_base_cam_ = Ry * R_link_opt;
  t_base_cam_ = Eigen::Vector3d(cfg_.cam_xyz[0], cfg_.cam_xyz[1], cfg_.cam_xyz[2]);
  // 深度相机外参由机体外参推导：R_cam_depth = R_base_cam^T * R_base_depth。
  R_cam_depth_ = R_base_cam_.transpose() *
    Eigen::AngleAxisd(cfg_.depth_cam_pitch, Eigen::Vector3d::UnitY()).toRotationMatrix() * R_link_opt;
  t_cam_depth_ = R_base_cam_.transpose() *
    (Eigen::Vector3d(cfg_.depth_cam_xyz[0], cfg_.depth_cam_xyz[1], cfg_.depth_cam_xyz[2]) - t_base_cam_);

  if (cfg_.backend == "yolo") {
    yolo_ = std::make_unique<YoloDetector>(cfg_.yolo_model, cfg_.yolo_device, cfg_.enemy_color,
      static_cast<float>(cfg_.yolo_score_threshold), static_cast<float>(cfg_.yolo_nms_threshold),
      cfg_.yolo_threads);
  }
}

void ArmorDetector::setBodyFromCamera(const Eigen::Isometry3d & T_body_camera)
{
  if (!T_body_camera.matrix().allFinite()) {
    throw std::invalid_argument("T_body_camera must be finite");
  }
  R_base_cam_ = T_body_camera.linear();
  t_base_cam_ = T_body_camera.translation();
  if (cfg_.use_depth_guidance) {
    const Eigen::Matrix3d Ry =
      Eigen::AngleAxisd(cfg_.depth_cam_pitch, Eigen::Vector3d::UnitY()).toRotationMatrix();
    Eigen::Matrix3d R_link_opt;
    R_link_opt << 0, 0, 1, -1, 0, 0, 0, -1, 0;
    R_cam_depth_ = R_base_cam_.transpose() * Ry * R_link_opt;
    t_cam_depth_ = R_base_cam_.transpose() *
      (Eigen::Vector3d(cfg_.depth_cam_xyz[0], cfg_.depth_cam_xyz[1], cfg_.depth_cam_xyz[2]) -
      t_base_cam_);
  }
}

const YoloStats & ArmorDetector::stats() const
{
  return stats_;
}

cv::Mat ArmorDetector::binarize(const cv::Mat & bgr) const
{
  std::vector<cv::Mat> ch;
  cv::split(bgr, ch);
  cv::Mat diff, bright, bin;
  if (cfg_.enemy_color == "red") {
    cv::subtract(ch[2], ch[0], diff);
  } else {
    cv::subtract(ch[0], ch[2], diff);
  }
  cv::threshold(diff, bin, cfg_.color_threshold, 255, cv::THRESH_BINARY);
  cv::Mat maxc;
  cv::max(ch[0], ch[2], maxc);
  cv::threshold(maxc, bright, cfg_.brightness_threshold, 255, cv::THRESH_BINARY);
  cv::bitwise_and(bin, bright, bin);
  cv::dilate(bin, bin, cv::getStructuringElement(cv::MORPH_RECT, {3, 3}));
  return bin;
}

std::vector<ArmorDetector::LightBar> ArmorDetector::findBars(const cv::Mat & bin) const
{
  std::vector<std::vector<cv::Point>> contours;
  cv::findContours(bin, contours, cv::RETR_EXTERNAL, cv::CHAIN_APPROX_NONE);
  std::vector<LightBar> bars;
  for (const auto & c : contours) {
    if (cv::contourArea(c) < cfg_.min_bar_area || c.size() < 5) {continue;}
    const cv::RotatedRect r = cv::minAreaRect(c);
    cv::Point2f p[4];
    r.points(p);
    std::sort(p, p + 4, [](const cv::Point2f & a, const cv::Point2f & b) {return a.y < b.y;});
    LightBar b;
    b.top = (p[0] + p[1]) / 2;
    b.bottom = (p[2] + p[3]) / 2;
    b.center = r.center;
    b.length = cv::norm(b.top - b.bottom);
    b.width = cv::norm(p[0] - p[1]);
    if (b.width < 1e-3) {continue;}
    const float ratio = b.length / b.width;
    b.tilt_deg = std::abs(std::atan2(b.bottom.x - b.top.x, b.bottom.y - b.top.y)) * 180.0 / M_PI;
    if (ratio < cfg_.min_bar_ratio || ratio > cfg_.max_bar_ratio ||
      b.tilt_deg > cfg_.max_bar_tilt_deg) {continue;}
    bars.push_back(b);
  }
  std::sort(bars.begin(), bars.end(), [](const LightBar & a, const LightBar & b) {return a.center.x < b.center.x;});
  return bars;
}

std::vector<ArmorDetector::Armor> ArmorDetector::matchBars(const std::vector<LightBar> & bars) const
{
  std::vector<Armor> armors;
  for (size_t i = 0; i < bars.size(); ++i) {
    for (size_t j = i + 1; j < bars.size(); ++j) {
      const auto & a = bars[i];
      const auto & b = bars[j];
      const float len_ratio = std::min(a.length, b.length) / std::max(a.length, b.length);
      const float avg_len = 0.5f * (a.length + b.length);
      const float dist = cv::norm(a.center - b.center);
      const float ratio = dist / avg_len;
      const float dy = std::abs(a.center.y - b.center.y) / avg_len;
      if (len_ratio < 0.6f || ratio < 0.8f || ratio > 5.5f || dy > 0.6f ||
        std::abs(a.tilt_deg - b.tilt_deg) > 15.0f) {continue;}
      // 两灯条之间不能夹着别的灯条
      bool blocked = false;
      for (size_t k = i + 1; k < j; ++k) {
        if (bars[k].center.y > std::min(a.top.y, b.top.y) && bars[k].center.y < std::max(a.bottom.y, b.bottom.y)) {
          blocked = true;
        }
      }
      if (blocked) {continue;}
      Armor ar{a, b, ratio > cfg_.small_large_ratio_split, {a.top, a.bottom, b.bottom, b.top}};
      armors.push_back(ar);
    }
  }
  return armors;
}

bool ArmorDetector::refineDepth(const cv::Mat & K, const DepthPointCloud * depth, Eigen::Vector3d & center,
  Eigen::Matrix3d & orientation, double hw, double hh, bool & plane_ok) const
{
  if (!cfg_.use_depth_guidance || depth == nullptr || K.empty() || K.rows < 3 || K.cols < 3) {
    return false;
  }
  const DepthPointCloud & cloud = *depth;
  // 点云已经是深度光学系的米制 XYZ，只校验形状；NaN 点在循环里跳过。
  if (cloud.width == 0 || cloud.height == 0 || cloud.points.size() != cloud.width * cloud.height) {return false;}
  const double fx = K.at<double>(0, 0), fy = K.at<double>(1, 1);
  const double cx = K.at<double>(0, 2), cy = K.at<double>(1, 2);
  if (!(fx > 0.0) || !(fy > 0.0)) {return false;}
  const double u = fx * center.x() / center.z() + cx, v = fy * center.y() / center.z() + cy;
  std::vector<double> values;
  std::vector<Eigen::Vector3d> plane_points;
  for (std::size_t y = 0; y < cloud.height; ++y) {
    for (std::size_t x = 0; x < cloud.width; ++x) {
      const Eigen::Vector3d & raw = cloud.points[y * cloud.width + x];
      if (!raw.allFinite()) {continue;}
      const Eigen::Vector3d point = R_cam_depth_ * raw + t_cam_depth_;
      if (point.z() < .15 || point.z() > 6) {continue;}
      const double du = fx * point.x() / point.z() + cx - u, dv = fy * point.y() / point.z() + cy - v;
      if (du * du + dv * dv < 4.5 * 4.5) {values.push_back(point.z());}
      // Inner plate area excludes raised lamps and the surrounding shell.
      // Metric bounds and the original PnP pose prevent fitting a background.
      const Eigen::Vector3d local = orientation.transpose() * (point - center);
      if (std::abs(local.x()) < .8 * hw && std::abs(local.y()) < .8 * hh &&
        std::abs(local.z()) < .04) {plane_points.push_back(point);}
    }
  }
  if (values.size() < 3) {return false;}
  std::sort(values.begin(), values.end());
  const double z = values[values.size() / 2];
  std::vector<double> deviations;
  deviations.reserve(values.size());
  for (double value : values) {deviations.push_back(std::abs(value - z));}
  std::sort(deviations.begin(), deviations.end());
  if (deviations[deviations.size() / 2] > .02 || z / center.z() < .6 || z / center.z() > 1.6) {return false;}
  center *= z / center.z();
  if (plane_points.size() >= 10) {
    Eigen::Vector3d mean = Eigen::Vector3d::Zero();
    for (const auto & p : plane_points) {mean += p;}
    mean /= plane_points.size();
    Eigen::Matrix3d covariance = Eigen::Matrix3d::Zero();
    for (const auto & p : plane_points) {
      const auto delta = p - mean;
      covariance += delta * delta.transpose();
    }
    covariance /= plane_points.size();
    Eigen::SelfAdjointEigenSolver<Eigen::Matrix3d> eigen(covariance);
    if (eigen.info() == Eigen::Success && eigen.eigenvalues()(0) < .002 * .002 &&
      eigen.eigenvalues()(1) > .004 * .004 && eigen.eigenvalues()(1) > .03 * eigen.eigenvalues()(2)) {
      Eigen::Vector3d inward = eigen.eigenvectors().col(0);
      if (inward.dot(center) < 0) {inward = -inward;}
      if (inward.dot(orientation.col(2)) > .9 && std::abs(inward.dot(center - mean)) < .008) {
        const Eigen::Vector3d right = orientation.col(0) - inward * inward.dot(orientation.col(0));
        if (right.norm() > .9) {
          orientation.col(0) = right.normalized();
          orientation.col(2) = inward;
          orientation.col(1) = inward.cross(orientation.col(0));
          plane_ok = true;
        }
      }
    }
  }
  return true;
}

ArmorDetectionArray ArmorDetector::detect(const cv::Mat & bgr, double stamp_s,
  const cv::Mat & K, const cv::Mat & D,
  const Eigen::Isometry3d & T_map_base, bool pose_ok,
  const DepthPointCloud * depth, cv::Mat * debug_image) const
{
  ArmorDetectionArray out;
  out.stamp_s = stamp_s;
  if (bgr.empty() || bgr.type() != CV_8UC3) {return out;}
  cv::Mat * dbg = debug_image;
  if (dbg) {*dbg = bgr.clone();}

  // 内参统一成 CV_64F：solvePnP/projectPoints 与深度反投影共用同一份数据。
  cv::Mat Kd, Dd;
  if (K.rows >= 3 && K.cols >= 3) {
    K.convertTo(Kd, CV_64F);
    // 退化的内参不能做 PnP；当作“无内参”处理（只识别，不给位姿）。
    if (!(Kd.at<double>(0, 0) > 0.0) || !(Kd.at<double>(1, 1) > 0.0)) {Kd.release();}
  }
  if (D.empty()) {
    Dd = cv::Mat::zeros(5, 1, CV_64F);
  } else {
    D.convertTo(Dd, CV_64F);
  }

  std::vector<LightBar> bars;
  std::vector<Armor> armors;
  if (yolo_) {
    for (const auto & detection : yolo_->Detect(bgr)) {
      Armor ar{};
      ar.large = detection.large;
      ar.corners.assign(detection.corners.begin(), detection.corners.end());
      ar.kind = detection.kind;
      ar.confidence = detection.confidence;
      ar.class_id = detection.class_id;
      armors.push_back(ar);
      if (dbg) {
        // One geometric outline by default: yellow keypoints before PnP,
        // overwritten in green after PnP passes, not a second detection.
        for (int k = 0; k < 4; ++k) {
          cv::line(*dbg, ar.corners[k], ar.corners[(k + 1) % 4], {0, 255, 255}, 2);
        }
        const auto text = detection.kind + " " + cv::format("%.2f", detection.confidence);
        cv::putText(*dbg, text, detection.box.tl() + cv::Point(0, -5),
          cv::FONT_HERSHEY_SIMPLEX, 0.45, {255, 180, 0}, 1);
        for (const auto & corner : detection.corners) {cv::circle(*dbg, corner, 3, {0, 255, 255}, -1);}
      }
    }
    // 诊断信息只反映最近一帧；YOLO 的 infer request 本身有状态，本类单线程使用。
    stats_ = yolo_->Stats();
    if (dbg && armors.empty() && !stats_.rejected_box.empty()) {
      // 橙色虚线是网络原始预测，不能用于 PnP 或任务目标关联。
      const auto & box = stats_.rejected_box;
      const cv::Scalar orange(0, 165, 255);
      for (int x = box.x; x < box.x + box.width; x += 12) {
        const int end = std::min(x + 6, box.x + box.width - 1);
        cv::line(*dbg, {x, box.y}, {end, box.y}, orange, 1);
        cv::line(*dbg, {x, box.y + box.height - 1}, {end, box.y + box.height - 1}, orange, 1);
      }
      for (int y = box.y; y < box.y + box.height; y += 12) {
        const int end = std::min(y + 6, box.y + box.height - 1);
        cv::line(*dbg, {box.x, y}, {box.x, end}, orange, 1);
        cv::line(*dbg, {box.x + box.width - 1, y}, {box.x + box.width - 1, end}, orange, 1);
      }
      const auto label = cv::format("raw c%d %.2f %s", stats_.rejected_class,
        stats_.rejected_score, stats_.rejection.c_str());
      cv::putText(*dbg, label, {std::max(0, std::min(box.x, dbg->cols - 390)), std::max(90, box.y - 6)},
        cv::FONT_HERSHEY_SIMPLEX, 0.4, orange, 1);
    }
    if (dbg) {
      const auto text = cv::format("model best=c%d %.2f raw=%d", stats_.top_class, stats_.top_score,
        stats_.above_threshold);
      cv::putText(*dbg, text, {8, bgr.rows - 12}, cv::FONT_HERSHEY_SIMPLEX, 0.5, {255, 180, 0}, 1);
    }
  } else {
    bars = findBars(binarize(bgr));
    armors = matchBars(bars);
  }
  if (dbg) {
    for (const auto & b : bars) {cv::line(*dbg, b.top, b.bottom, {0, 255, 255}, 1);}
  }

  for (const auto & ar : armors) {
    if (Kd.empty()) {break;}  // 无内参也可识别/显示关键点，但不能做 PnP。
    const double hw = (ar.large ? cfg_.large_armor_bar_distance : cfg_.small_armor_bar_distance) / 2.0;
    const double hh = cfg_.light_bar_length / 2.0;
    const float fhw = static_cast<float>(hw), fhh = static_cast<float>(hh);
    const std::vector<cv::Point3f> obj{{-fhw, -fhh, 0}, {-fhw, fhh, 0}, {fhw, fhh, 0}, {fhw, -fhh, 0}};
    std::vector<cv::Mat> rvecs, tvecs;
    const int nsol = cv::solvePnPGeneric(obj, ar.corners, Kd, Dd, rvecs, tvecs, false, cv::SOLVEPNP_IPPE);
    int best = -1;
    double err = 1e9;
    for (int s = 0; s < nsol; ++s) {
      if (tvecs[s].empty() || !std::isfinite(tvecs[s].at<double>(2))) {continue;}
      const double z = tvecs[s].at<double>(2);
      const double dist = cv::norm(tvecs[s]);
      if (z < cfg_.min_distance || dist > cfg_.max_distance) {continue;}
      std::vector<cv::Point2f> proj;
      cv::projectPoints(obj, rvecs[s], tvecs[s], Kd, Dd, proj);
      double e = 0;
      for (int k = 0; k < 4; ++k) {e += cv::norm(proj[k] - ar.corners[k]);}
      e /= 4.0;
      if (e < err) {err = e; best = s;}
    }
    if (best < 0 || err > cfg_.max_reprojection_error) {continue;}
    cv::Mat rvec = rvecs[best], tvec = tvecs[best];

    cv::Mat Rcv;
    cv::Rodrigues(rvec, Rcv);
    Eigen::Matrix3d R_cam_armor;
    for (int r = 0; r < 3; ++r) {for (int c = 0; c < 3; ++c) {R_cam_armor(r, c) = Rcv.at<double>(r, c);}}
    Eigen::Vector3d t_cam(tvec.at<double>(0), tvec.at<double>(1), tvec.at<double>(2));
    bool plane_ok = false;
    const bool ranged = refineDepth(Kd, depth, t_cam, R_cam_armor, hw, hh, plane_ok);
    if (plane_ok) {
      cv::Mat refined(3, 3, CV_64F);
      for (int r = 0; r < 3; ++r) {for (int c = 0; c < 3; ++c) {refined.at<double>(r, c) = R_cam_armor(r, c);}}
      cv::Rodrigues(refined, rvec);
    }
    if (ranged) {
      tvec = (cv::Mat_<double>(3, 1) << t_cam.x(), t_cam.y(), t_cam.z());
      std::vector<cv::Point2f> projected;
      cv::projectPoints(obj, rvec, tvec, Kd, Dd, projected);
      err = 0;
      for (int k = 0; k < 4; ++k) {err += cv::norm(projected[k] - ar.corners[k]);}
      err /= 4;
      if (err > cfg_.max_reprojection_error) {continue;}
    }

    ArmorDetection d;
    d.armor_type = ar.large ? ArmorType::Large : ArmorType::Small;
    d.color = cfg_.enemy_color;
    d.kind = ar.kind;
    d.confidence = ar.confidence;
    d.class_id = ar.class_id;
    d.distance = static_cast<float>(t_cam.norm());
    d.reprojection_error = static_cast<float>(err);
    d.has_depth_normal = plane_ok;
    for (int k = 0; k < 4; ++k) {
      d.corners[2 * k] = ar.corners[k].x;
      d.corners[2 * k + 1] = ar.corners[k].y;
    }
    d.camera_translation = t_cam;
    d.camera_rotation = Quat(R_cam_armor);

    if (pose_ok && (!cfg_.use_depth_guidance || ranged)) {
      // 装甲坐标系 z 轴指向板内，取其反向为朝外法向；map 中的装甲姿态用“x 轴=朝外法向”表示
      const Eigen::Matrix3d R_map_cam = T_map_base.linear() * R_base_cam_;
      const Eigen::Vector3d p_map = T_map_base * (R_base_cam_ * t_cam + t_base_cam_);
      const Eigen::Matrix3d plane = R_map_cam * R_cam_armor;
      Eigen::Matrix3d R_map_armor;
      R_map_armor.col(0) = -plane.col(2);  // outward normal, including inclination
      R_map_armor.col(1) = plane.col(0);
      R_map_armor.col(2) = -plane.col(1);
      // 本模块没有跨帧实例 ID，不做“上一位置”跳变门限；目标关联交给任务层。
      if (R_map_armor.allFinite() && p_map.allFinite()) {
        d.map_translation = p_map;
        d.map_rotation = Quat(R_map_armor).normalized();
        d.has_map_pose = true;
      }
    }
    out.armors.push_back(d);

    if (dbg) {
      for (int k = 0; k < 4; ++k) {cv::line(*dbg, ar.corners[k], ar.corners[(k + 1) % 4], {0, 255, 0}, 2);}
      char txt[64];
      std::snprintf(txt, sizeof(txt), "%s %.2fm e%.1f", ar.large ? "L" : "S", d.distance, err);
      cv::putText(*dbg, txt, ar.corners[0] + cv::Point2f(0, -6), cv::FONT_HERSHEY_SIMPLEX, 0.45,
        {0, 255, 0}, 1);
    }
  }

  if (dbg) {
    char hdr[160];
    std::snprintf(hdr, sizeof(hdr), "%s%s candidates=%zu poses=%zu", cfg_.backend.c_str(),
      yolo_ ? "/OpenVINO" : "", armors.size(), out.armors.size());
    cv::putText(*dbg, hdr, {8, 20}, cv::FONT_HERSHEY_SIMPLEX, 0.55, {255, 255, 255}, 1);
    if (yolo_) {
      cv::putText(*dbg, "yellow=YOLO | green=PnP", {300, 44},
        cv::FONT_HERSHEY_SIMPLEX, .35, {255, 255, 255}, 1);
    }
  }
  return out;
}

}  // namespace rm_drone
