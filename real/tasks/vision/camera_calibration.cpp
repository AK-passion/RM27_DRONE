#include "tasks/vision/camera_calibration.hpp"

#include "tools/config.hpp"

#include <cmath>
#include <stdexcept>
#include <vector>

#include <opencv2/calib3d.hpp>

namespace rm_drone
{
namespace
{

bool readTransform(const YAML::Node & storage, const char * key, Eigen::Isometry3d & out)
{
  const auto values = getVec(storage, key, {});
  if (values.empty()) {return false;}
  if (values.size() != 16) {return false;}
  for (double value : values) {
    if (!std::isfinite(value)) {return false;}
  }
  if (values[12] != 0.0 || values[13] != 0.0 || values[14] != 0.0 || values[15] != 1.0) {return false;}
  Eigen::Matrix3d rotation;
  for (int row = 0; row < 3; ++row) {
    for (int col = 0; col < 3; ++col) {rotation(row, col) = values[4 * row + col];}
  }
  const Eigen::Matrix3d should_be_identity = rotation.transpose() * rotation;
  if ((should_be_identity - Eigen::Matrix3d::Identity()).norm() > 1e-3 ||
    std::abs(rotation.determinant() - 1.0) > 1e-3) {
    return false;
  }
  out = Eigen::Isometry3d::Identity();
  out.linear() = rotation;
  out.translation() = Eigen::Vector3d(values[3], values[7], values[11]);
  return out.matrix().allFinite();
}

}  // namespace

cv::Mat readCalibrationMatrix(const YAML::Node & node)
{
  if (!node) return {};
  const int rows = node["rows"].as<int>();
  const int cols = node["cols"].as<int>();
  auto data = node["data"].as<std::vector<double>>();
  if (rows <= 0 || cols <= 0 ||
    data.size() != static_cast<std::size_t>(rows) * static_cast<std::size_t>(cols)) {
    throw std::invalid_argument("Invalid camera calibration matrix dimensions");
  }
  return cv::Mat(rows, cols, CV_64F, data.data()).clone();
}

bool CameraCalibration::bodyFromImu(Eigen::Isometry3d & out) const
{
  if (!has_body_from_camera || !has_imu_from_camera) {return false;}
  out = body_from_camera * imu_from_camera.inverse();
  return out.matrix().allFinite();
}

bool loadCameraCalibration(const std::string & path, CameraCalibration & calibration, std::string * error)
{
  const auto fail = [&](const std::string & message) {
      if (error) {*error = message;}
      return false;
    };
  try {
    const auto storage = configSection(YAML::LoadFile(path), "camera");
    calibration.width = get(storage, "image_width", 0);
    calibration.height = get(storage, "image_height", 0);
    auto intrinsics = readCalibrationMatrix(storage["camera_matrix"]);
    auto distortion = readCalibrationMatrix(storage["distortion_coefficients"]);
    if (calibration.width <= 0 || calibration.height <= 0) {
      return fail("camera calibration requires positive image_width/image_height");
    }
    if (intrinsics.rows != 3 || intrinsics.cols != 3 || intrinsics.channels() != 1 ||
      !cv::checkRange(intrinsics)) {
      return fail("camera_matrix must be a finite 3x3 matrix");
    }
    intrinsics.convertTo(intrinsics, CV_64F);
    if (intrinsics.at<double>(0, 0) <= 0.0 || intrinsics.at<double>(1, 1) <= 0.0) {
      return fail("camera_matrix requires positive fx and fy");
    }
    if (distortion.empty() || !cv::checkRange(distortion)) {
      return fail("distortion_coefficients must be finite");
    }
    distortion.convertTo(distortion, CV_64F);
    calibration.intrinsics = intrinsics;
    calibration.distortion = distortion;

    calibration.has_body_from_camera = readTransform(storage, "T_body_from_camera", calibration.body_from_camera);
    if (!calibration.has_body_from_camera) {
      return fail("T_body_from_camera must be a finite rigid 4x4 transform");
    }
    calibration.has_imu_from_camera = readTransform(storage, "T_imu_from_camera", calibration.imu_from_camera);
    return true;
  } catch (const std::exception & error) {
    return fail(error.what());
  }
}

}  // namespace rm_drone
