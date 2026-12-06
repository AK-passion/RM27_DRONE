// 中文导读（vio）：读取配置、转换测量输入并查询最近一次定位。
// VIO 适配接口：同一个 VioManager 持续接收 IMU 和图像，保留历次运动状态。
#pragma once

#include "io/serial/serial.hpp"
#include <Eigen/Geometry>
#include <opencv2/core.hpp>
#include <optional>

#include "core/VioManager.h"
#include <yaml-cpp/yaml.h>

namespace ov_msckf { class VioManager; }

namespace vio {

// 读取 main.yaml 的 vio 配置，返回用于创建 OpenVINS VioManager 的参数。
// width 和 height 是请求的相机采集尺寸，必须与标定分辨率一致，单位为像素。
// 参数缺失或无效时抛出异常，由调用方报告错误。
ov_msckf::VioManagerOptions load_options(const YAML::Node &config, int width, int height);

struct Estimate {
  // 本次估计对应的图像时间，单位秒，来自主机单调时钟。
  double camera_time_s;
  // IMU 原点在 VIO 局部系中的位置，单位米。
  Eigen::Vector3d position_in_local_m;
  // 将局部系向量变换到 IMU 系的旋转矩阵。
  Eigen::Matrix3d local_to_imu_rotation;
  // IMU 原点的速度，表达在 VIO 局部系中，单位 m/s。
  Eigen::Vector3d velocity_in_local_m_s;
};

// 一段采集过程共用同一个 VioManager。IMU 和图像都由同一处理线程送入。
void feed_imu(ov_msckf::VioManager &manager, const io::ImuData &sample);
// 送入图像前，先喂入覆盖图像时间戳的 IMU 数据，并计入相机与 IMU 的标定时间偏移。
void feed_frame(ov_msckf::VioManager &manager, std::int64_t timestamp_ns, const cv::Mat &gray);

// 查询最近一次定位。尚未初始化时返回空；结果可能来自上一帧。
// 在处理线程调用，调用方可用 camera_time_s 判断结果是否足够新。
std::optional<Estimate> get_estimate(ov_msckf::VioManager &manager);

}  // 结束 vio 命名空间
