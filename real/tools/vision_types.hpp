#pragma once

#include "tools/thread_safe_queue.hpp"
#include <chrono>
#include <exception>
#include <utility>
#include <optional>
#include <string>
#include <vector>
#include <Eigen/Geometry>
#include <opencv2/core/types.hpp>

namespace vision {

using TimePoint = std::chrono::steady_clock::time_point;

// 标志系以面板中心为原点，正视时 X 向右、Y 向上、Z 沿外法线。无效帧保留采集时间。
struct Observation {
  TimePoint captured{};
  std::optional<Eigen::Isometry3d> body_from_target;
  double distance_m{}, reprojection_error_px{};
  bool valid() const { return body_from_target.has_value(); }
};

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

// 视觉线程写，控制线程读。无新帧时沿用最近观测，由规划器判断时效。
class ObservationQueue {
 public:
  void push(const Observation &obs) { queue_.push(obs); }
  void close(std::exception_ptr error) { queue_.close(error); }

  Observation latest() {
    bool lost = false;
    while (auto obs = queue_.pop_for(std::chrono::milliseconds(0))) {
      lost |= !obs->valid();
      last_ = std::move(*obs);
    }
    // 同轮先丢失后恢复仍撤销一轮控制，下一轮可从最新有效观测重新起步。
    auto result = last_;
    if (lost) result.body_from_target.reset();
    return result;
  }

 private:
  tools::ThreadSafeQueue<Observation> queue_{8};
  Observation last_;
};

}  // namespace vision
