#include "tasks/tracking/tracker.hpp"
#include "tools/config.hpp"
#include "tools/vision_types.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>

namespace tracking {
using namespace std::chrono_literals;

Tracker::Tracker(const YAML::Node &config)
{
  const auto node = config["tracking"];
  process_noise_ = tools::read<double>(node, "process_variance_m2_s");
  measurement_noise_ = tools::read<double>(node, "measurement_variance_m2");
  normal_alpha_ = tools::read<double>(node, "normal_alpha");
  camera_delay_ = std::chrono::milliseconds(tools::read<int>(node, "camera_delay_ms"));
  if (!std::isfinite(process_noise_) || process_noise_ <= 0 ||
      !std::isfinite(measurement_noise_) || measurement_noise_ <= 0 ||
      !(normal_alpha_ > 0 && normal_alpha_ <= 1) || camera_delay_ < 0ms || camera_delay_ >= 150ms)
    throw std::invalid_argument("Invalid tracking noise, normal_alpha or camera_delay_ms");
}

void Tracker::clear_target()
{
  estimate_.reset();
  status_ = TrackingState::LOST;
}

void Tracker::push(const io::FlightState &sample)
{
  // 缓存按飞控时钟排序，避免时钟偏移估计抖动改变相邻样本的积分步长。
  const auto ns = sample.sample_timestamp_ns - previous_.sample_timestamp_ns;
  if (ns <= 0) return;
  if (previous_.valid && ns <= 100000000) {
    displacement_ += sample.displacement_from(previous_);
  } else {
    history_.clear();
    displacement_.setZero();
    clear_target();
  }
  previous_ = sample;
  rm_drone::OdometrySample pose;
  pose.stamp_s = sample.sample_timestamp_ns * 1e-9;
  pose.position = displacement_;
  pose.orientation = sample.ned_from_frd;
  history_.push(pose);
}

std::optional<Target> Tracker::update(const vision::Observation &obs,
                                     const io::FlightState &state, std::chrono::steady_clock::time_point now)
{
  const auto reject = [&]() -> std::optional<Target> {
    clear_target();
    return std::nullopt;
  };
  // 每轮只取最后一个新包校时，同批串口包共用收包时间。
  if (previous_.sample_timestamp_ns > anchor_ns_) {
    anchor_ns_ = previous_.sample_timestamp_ns;
    clock_.observe(std::chrono::duration_cast<std::chrono::nanoseconds>(
      previous_.received.time_since_epoch()).count(), anchor_ns_);
  }
  const auto image = obs.captured - camera_delay_;
  if (!state.fresh(now) || obs.captured > now || now - image > 150ms ||
      std::chrono::abs(obs.captured - state.received) > 100ms ||
      std::chrono::abs(image - state.received) > 100ms || image < last_image_)
    return reject();

  // 无串口预览沿用静止假设。实机用当前时钟偏移把图像时间映射回飞控采样轴。
  double lag = 0;
  if (state.sample_timestamp_ns) {
    if (!clock_.ready() || anchor_ns_ != state.sample_timestamp_ns) return reject();
    const auto mapped = vision::TimePoint(std::chrono::duration_cast<vision::TimePoint::duration>(
      std::chrono::nanoseconds(clock_.toHost(anchor_ns_))));
    lag = std::chrono::duration<double>(now - mapped).count();
    if (lag < -0.02 || lag > 0.1) return reject();
  }

  // 仅视觉漏检可保留 KF。沿用原有 150 ms 连续性窗口，重复读帧不续期。
  // 不向规划器输出旧目标，恢复后用累计位移和完整时间间隔更新 KF。
  constexpr auto continuity = 150ms;
  if (!obs.valid()) {
    if (!estimate_ || now - last_image_ > continuity) return reject();
    status_ = TrackingState::TEMP_LOST;
    return std::nullopt;
  }
  if (status_ == TrackingState::TEMP_LOST && now - last_image_ > continuity)
    clear_target();

  // 同一帧只更新一次 KF。重复采样时仅把图像时刻的结果预测到当前时刻。
  if (!estimate_ || image != last_image_) {
    Eigen::Vector3d position = displacement_;
    Eigen::Matrix3d rotation = state.ned_from_frd.toRotationMatrix();
    if (state.sample_timestamp_ns) {
      const double delta = lag - std::chrono::duration<double>(now - image).count();
      const auto pose = history_.poseAt(anchor_ns_ * 1e-9 + delta, 0.020);
      if (!pose) return reject();
      rotation = pose->linear();
      position = pose->translation();
      // 图像略新于最新反馈时保持姿态，平移按末速度短时外推。
      if (delta > 0) position += state.velocity * delta;
    }
    const auto &source = *obs.body_from_target;
    const Eigen::Vector3d z = rotation * source.translation();
    const Eigen::Vector3d normal = rotation * source.linear().col(2);
    if (!z.allFinite() || !normal.allFinite() || normal.norm() < 0.5) return reject();

    const double dt = std::chrono::duration<double>(image - last_image_).count();
    if (!estimate_ || image - last_image_ > continuity) {
      estimate_ = Target{z, z, z, normal.normalized(), 0, 1};
      variance_ = measurement_noise_;
    } else {
      // 三轴独立同噪声，F = H = I，P、Q、R 均为标量乘单位阵。
      auto &e = *estimate_;
      const Eigen::Vector3d predicted = e.filtered - (position - at_image_);
      const double prior = variance_ + process_noise_ * dt;
      e.gain = prior / (prior + measurement_noise_);
      e.raw = z;
      e.filtered = predicted + e.gain * (z - predicted);
      variance_ = (1 - e.gain) * prior;
      const Eigen::Vector3d blended = (1 - normal_alpha_) * e.normal + normal_alpha_ * normal;
      if (blended.norm() < 1e-6) return reject();
      e.normal = blended.normalized();
    }
    at_image_ = position;
    last_image_ = image;
  }

  auto result = *estimate_;
  result.age_ms = std::chrono::duration<double, std::milli>(now - image).count();
  result.feedback_age_s = std::max(0.0, lag);
  result.center = result.filtered - (displacement_ - at_image_) - state.velocity * result.feedback_age_s;
  if (!result.center.allFinite()) return reject();
  status_ = TrackingState::TRACKING;
  return result;
}

}  // namespace tracking
