#include "tasks/vision/solver.hpp"
#include "tools/config.hpp"
#include <cmath>
#include <stdexcept>
#include <opencv2/calib3d.hpp>

namespace vision {
using namespace rm_drone;
Solver::Solver(const std::string &config_path)
{
  std::string error;
  if (!loadCameraCalibration(config_path, calibration_, &error))
    throw std::invalid_argument(error);
  const auto node = tools::load(config_path)["vision"];
  small_width_ = tools::read<double>(node, "small_armor_bar_distance");
  large_width_ = tools::read<double>(node, "large_armor_bar_distance");
  height_ = tools::read<double>(node, "light_bar_length");
  min_distance_ = tools::read<double>(node, "min_distance");
  max_distance_ = tools::read<double>(node, "max_distance");
  max_error_ = tools::read<double>(node, "max_reprojection_error");
  for (double x : {small_width_, large_width_, height_, min_distance_, max_distance_, max_error_})
    if (!std::isfinite(x) || x <= 0) throw std::invalid_argument("Invalid armor geometry");
  if (max_distance_ <= min_distance_) throw std::invalid_argument("Invalid armor observation range");
}

ArmorDetectionArray Solver::solve(const std::vector<Armor> &armors, double stamp_s) const
{
  ArmorDetectionArray out;
  out.stamp_s = stamp_s;
  const auto &Kd = calibration_.intrinsics;
  const auto &Dd = calibration_.distortion;
  // IPPE 平面 PnP：选取正深度且重投影误差最小的解。
  for (const auto & ar : armors) {
    if (Kd.empty()) {break;}
    if (ar.corners.size() != 4) continue;  // 无内参也可识别/显示关键点，但不能做 PnP。
    const double hw = (ar.large ? large_width_ : small_width_) / 2.0;
    const double hh = height_ / 2.0;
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
      if (z < min_distance_ || dist > max_distance_) {continue;}
      std::vector<cv::Point2f> proj;
      cv::projectPoints(obj, rvecs[s], tvecs[s], Kd, Dd, proj);
      double e = 0;
      for (int k = 0; k < 4; ++k) {e += cv::norm(proj[k] - ar.corners[k]);}
      e /= 4.0;
      if (e < err) {err = e; best = s;}
    }
    if (best < 0 || err > max_error_) {continue;}
    cv::Mat rvec = rvecs[best], tvec = tvecs[best];

    cv::Mat Rcv;
    cv::Rodrigues(rvec, Rcv);
    Eigen::Matrix3d R_cam_armor;
    for (int r = 0; r < 3; ++r) {for (int c = 0; c < 3; ++c) {R_cam_armor(r, c) = Rcv.at<double>(r, c);}}
    Eigen::Vector3d t_cam(tvec.at<double>(0), tvec.at<double>(1), tvec.at<double>(2));
    ArmorDetection d;
    d.armor_type = ar.large ? ArmorType::Large : ArmorType::Small;
    d.color = ar.color;
    d.kind = ar.kind;
    d.confidence = ar.confidence;
    d.class_id = ar.class_id;
    d.distance = static_cast<float>(t_cam.norm());
    d.reprojection_error = static_cast<float>(err);
    for (int k = 0; k < 4; ++k) {
      d.corners[2 * k] = ar.corners[k].x;
      d.corners[2 * k + 1] = ar.corners[k].y;
    }
    d.camera_translation = t_cam;
    d.camera_rotation = Quat(R_cam_armor);

    out.armors.push_back(d);
  }
  return out;
}
}  // namespace vision
