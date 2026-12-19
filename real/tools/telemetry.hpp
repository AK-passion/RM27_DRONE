#pragma once

#include <array>
#include <initializer_list>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>
#include <opencv2/core.hpp>

namespace tools {

// 通用只读调试接口，与具体业务和 Foxglove SDK 解耦。
class Telemetry {
 public:
  using Fields = std::initializer_list<std::pair<std::string_view, double>>;

  struct Pose {
    double time_s;
    std::array<double, 3> position_m;
    std::array<double, 3> velocity_m_s;
    std::array<double, 4> orientation_wxyz;
    bool has_velocity = true;  // 单帧视觉位姿没有速度观测。
  };

  explicit Telemetry(bool enabled, std::string mode, bool show_pose = false);
  ~Telemetry();
  bool enabled() const;

  // 输入三维向量和 wxyz 四元数。
  template<class Vector, class Quaternion>
  static Pose make_pose(double t, const Vector &p, const Vector &v, const Quaternion &q)
  {
    return {t, {p.x(), p.y(), p.z()}, {v.x(), v.y(), v.z()},
      {q.w(), q.x(), q.y(), q.z()}};
  }

  // 图像、具名数值、位姿均可缺省；force 用于立即发布状态变化。
  void publish(const cv::Mat &image = {}, Fields fields = {},
               const std::optional<Pose> &pose = std::nullopt, bool force = false);


  // 只读三维示意：位置、姿态、尺寸、RGBA，全部以指定固定坐标系表达。
  struct SceneBox {
    std::array<double, 3> position_m;
    std::array<double, 4> orientation_wxyz;
    std::array<double, 3> size_m;
    std::array<double, 4> color_rgba;
    bool axes = true;
  };
  using ScenePath = std::vector<std::array<double, 3>>;
  void publish_scene(const std::vector<SceneBox> &boxes, const std::string &frame = "body",
                     const ScenePath &path = {});

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};
}  // namespace tools
