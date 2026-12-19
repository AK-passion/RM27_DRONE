// 中文导读（camera_calibration）：读取相机内参、畸变和安装外参。
// 标定读取实现：配置中的相机参数用于图像投影及相机与机体间的转换。
#include "tools/camera_calibration.hpp"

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
  const auto matrix = readCalibrationMatrix(storage[key], 4);
  if (matrix.rows != 4 || matrix.cols != 4 || !cv::checkRange(matrix)) {return false;}
  if (matrix.at<double>(3, 0) != 0.0 || matrix.at<double>(3, 1) != 0.0 ||
    matrix.at<double>(3, 2) != 0.0 || matrix.at<double>(3, 3) != 1.0) {return false;}
  Eigen::Matrix3d rotation;
  for (int row = 0; row < 3; ++row) {
    for (int col = 0; col < 3; ++col) {rotation(row, col) = matrix.at<double>(row, col);}
  }
  const Eigen::Matrix3d should_be_identity = rotation.transpose() * rotation;
  if ((should_be_identity - Eigen::Matrix3d::Identity()).norm() > 1e-3 ||
    std::abs(rotation.determinant() - 1.0) > 1e-3) {
    return false;
  }
  out = Eigen::Isometry3d::Identity();
  out.linear() = rotation;
  out.translation() = Eigen::Vector3d(matrix.at<double>(0, 3), matrix.at<double>(1, 3), matrix.at<double>(2, 3));
  return out.matrix().allFinite();
}

}  // namespace

cv::Mat readCalibrationMatrix(const YAML::Node & node, int flat_rows)
{
  if (!node || (node.IsSequence() && node.size() == 0)) return {};
  if (node.IsSequence()) {
    if (!node[0].IsSequence()) {
      auto values = node.as<std::vector<double>>();
      if (flat_rows <= 0 || values.size() % flat_rows != 0) {
        throw std::invalid_argument("Invalid flat camera calibration matrix dimensions");
      }
      return cv::Mat(flat_rows, static_cast<int>(values.size() / flat_rows),
        CV_64F, values.data()).clone();
    }

    const auto columns = node[0].size();
    if (columns == 0) throw std::invalid_argument("Empty camera calibration matrix row");
    cv::Mat matrix(static_cast<int>(node.size()), static_cast<int>(columns), CV_64F);
    for (std::size_t row = 0; row < node.size(); ++row) {
      if (!node[row].IsSequence() || node[row].size() != columns) {
        throw std::invalid_argument("Camera calibration matrix rows have different lengths");
      }
      for (std::size_t col = 0; col < columns; ++col) {
        matrix.at<double>(static_cast<int>(row), static_cast<int>(col)) = node[row][col].as<double>();
      }
    }
    return matrix;
  }

  const int rows = node["rows"].as<int>();
  const int cols = node["cols"].as<int>();
  auto data = node["data"].as<std::vector<double>>();
  if (rows <= 0 || cols <= 0 ||
    data.size() != static_cast<std::size_t>(rows) * static_cast<std::size_t>(cols)) {
    throw std::invalid_argument("Invalid camera calibration matrix dimensions");
  }
  return cv::Mat(rows, cols, CV_64F, data.data()).clone();
}

void scaleIntrinsics(cv::Mat & k, const YAML::Node & camera, cv::Size size)
{
  if (!camera["calibration_width"] && !camera["calibration_height"]) return;
  const int w = tools::read<int>(camera, "calibration_width");
  const int h = tools::read<int>(camera, "calibration_height");
  if (w <= 0 || h <= 0 || 1LL * size.width * h != 1LL * size.height * w)
    throw std::invalid_argument("Invalid calibration size or mismatched aspect ratio");
  k.rowRange(0, 2) *= static_cast<double>(size.width) / w;
}

bool loadCameraCalibration(const std::string & path, CameraCalibration & calibration, std::string * error)
{
  const auto fail = [&](const std::string & message) {
      if (error) {*error = message;}
      return false;
    };
  try {
    const auto storage = configSection(YAML::LoadFile(path), "camera");
    if (tools::read<std::string>(storage, "camera_model") != "pinhole" ||
        tools::read<std::string>(storage, "distortion_model") != "radtan") {
      return fail("Expected camera model pinhole/radtan");
    }
    calibration.width = get(storage, "image_width", 0);
    calibration.height = get(storage, "image_height", 0);
    auto intrinsics = readCalibrationMatrix(storage["camera_matrix"], 3);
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
    if (distortion.empty() || distortion.total() != 4 || !cv::checkRange(distortion)) {
      return fail("distortion_coefficients must be finite");
    }
    distortion.convertTo(distortion, CV_64F);
    scaleIntrinsics(intrinsics, storage, {calibration.width, calibration.height});
    calibration.intrinsics = intrinsics;
    calibration.distortion = distortion;

    calibration.has_body_from_camera = readTransform(storage, "T_body_from_camera", calibration.body_from_camera);
    if (!calibration.has_body_from_camera) {
      return fail("T_body_from_camera must be a finite rigid 4x4 transform");
    }
    return true;
  } catch (const std::exception & error) {
    return fail(error.what());
  }
}

}  // namespace rm_drone
