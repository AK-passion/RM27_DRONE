// 中文导读（yolo_detector）：加载模型并执行目标检测推理。
// YOLO 后端实现：可用能力由构建时的 OpenVINO 支持和运行配置决定。
#include "tasks/vision/yolo.hpp"

#include <algorithm>
#include <cmath>
#include <stdexcept>
#include <opencv2/imgproc.hpp>
#include <opencv2/dnn.hpp>

#ifdef RM_HAVE_OPENVINO
#include <openvino/openvino.hpp>
#include <openvino/core/preprocess/pre_post_process.hpp>
#endif

namespace rm_drone
{
struct YoloDetector::Impl
{
#ifdef RM_HAVE_OPENVINO
  ov::Core core;
  ov::CompiledModel model;
  ov::InferRequest request;
#endif
  int channels{50};
  std::string enemy;
  float score, nms;
  YoloStats stats;
};

YoloDetector::YoloDetector(const std::string & model, const std::string & device,
  const std::string & enemy, float score_threshold, float nms_threshold, int threads)
: impl_(std::make_unique<Impl>())
{
  if ((enemy != "blue" && enemy != "red") || !std::isfinite(score_threshold) ||
    !std::isfinite(nms_threshold) || score_threshold <= 0 || score_threshold > 1 ||
    nms_threshold <= 0 || nms_threshold > 1 || threads < 1)
  {throw std::invalid_argument("Invalid YOLO color/threshold/thread parameters");}
#ifdef RM_HAVE_OPENVINO
  auto net = impl_->core.read_model(model);
  if (net->inputs().size() != 1 || net->outputs().size() != 1 ||
    net->input().get_partial_shape() != ov::PartialShape{1, 3, 640, 640} ||
    (net->output().get_partial_shape() != ov::PartialShape{1, 50, 8400} &&
      net->output().get_partial_shape() != ov::PartialShape{1, 16, 8400}))
  {throw std::runtime_error("Armor model output must be legacy [1,50,8400] or simulation four-class [1,16,8400]");}
  impl_->channels = static_cast<int>(net->output().get_shape()[1]);
  ov::preprocess::PrePostProcessor ppp(net);
  ppp.input().tensor().set_element_type(ov::element::u8).set_shape({1,640,640,3})
    .set_layout("NHWC").set_color_format(ov::preprocess::ColorFormat::BGR);
  ppp.input().model().set_layout("NCHW");
  ppp.input().preprocess().convert_element_type(ov::element::f32)
    .convert_color(ov::preprocess::ColorFormat::RGB).scale(255.f);
  ppp.output().tensor().set_element_type(ov::element::f32);
  ov::AnyMap properties{{ov::hint::performance_mode.name(), ov::hint::PerformanceMode::LATENCY}};
  if (device == "CPU") {properties[ov::inference_num_threads.name()] = threads;}
  impl_->model = impl_->core.compile_model(ppp.build(), device, properties);
  impl_->request = impl_->model.create_infer_request();  // reused, never recreated per image
  impl_->enemy = enemy;
  impl_->score = score_threshold;
  impl_->nms = nms_threshold;
#else
  (void)model;
  (void)device;
  throw std::runtime_error("OpenVINO was not found when building rm_drone_vision; install its C++ runtime and rebuild, or select detector:=traditional");
#endif
}

YoloDetector::~YoloDetector() = default;

YoloStats YoloDetector::Stats() const {return impl_->stats;}

std::vector<YoloDetection> YoloDetector::Detect(const cv::Mat & bgr)
{
#ifdef RM_HAVE_OPENVINO
  if (bgr.empty() || bgr.type() != CV_8UC3) {throw std::invalid_argument("YOLO requires a nonempty BGR8 image");}
  const double scale = std::min(640.0 / bgr.cols, 640.0 / bgr.rows);
  const int width = std::max(1, static_cast<int>(bgr.cols * scale));
  const int height = std::max(1, static_cast<int>(bgr.rows * scale));
  const bool simulation = impl_->channels == 16;
  const int pad_x = simulation ? (640-width)/2 : 0, pad_y = simulation ? (640-height)/2 : 0;
  cv::Mat input(640, 640, CV_8UC3, simulation ? cv::Scalar(114,114,114) : cv::Scalar(0,0,0));
  cv::resize(bgr, input(cv::Rect(pad_x, pad_y, width, height)), {width, height});
  impl_->request.set_input_tensor(ov::Tensor(ov::element::u8, {1,640,640,3}, input.data));
  impl_->request.infer();
  auto output = impl_->request.get_output_tensor();
  cv::Mat channels(impl_->channels, 8400, CV_32F, output.data<float>());
  if (simulation) {
    // Ultralytics standard centered letterbox; legacy RM27 keeps its original
    // top-left black padding. Convert coordinates before common validation.
    channels = channels.clone();
    channels.row(0) -= pad_x; channels.row(1) -= pad_y;
    for (int k = 0; k < 4; ++k) {channels.row(8+2*k) -= pad_x; channels.row(9+2*k) -= pad_y;}
  }
  return DecodeYolo11(channels, bgr.size(), scale, impl_->enemy, impl_->score, impl_->nms, &impl_->stats);
#else
  (void)bgr;
  throw std::runtime_error("YOLO backend unavailable");
#endif
}
}  // namespace rm_drone

namespace rm_drone
{
std::vector<YoloDetection> DecodeYolo11(
  const cv::Mat & channels, cv::Size image_size, double scale,
  const std::string & enemy, float score_threshold, float nms_threshold, YoloStats * stats)
{
  if (channels.type() != CV_32F || (channels.rows != 50 && channels.rows != 16) || channels.cols != 8400 ||
    !std::isfinite(scale) || scale <= 0 || image_size.area() <= 0 ||
    (enemy != "blue" && enemy != "red"))
  {
    throw std::invalid_argument("Expected armor pose [50,8400] or simulation [16,8400] float output and a red/blue enemy");
  }
  const bool simulation = channels.rows == 16;
  const int classes = simulation ? 4 : 38;
  const int keypoints = 4 + classes;
  std::vector<YoloDetection> candidates;
  if (stats) {*stats = YoloStats{};}
  for (int i = 0; i < channels.cols; ++i) {
    float score = -1;
    int class_id = -1;
    for (int c = 0; c < classes; ++c) {
      const float value = channels.at<float>(4 + c, i);
      if (std::isfinite(value) && value > score) {score = value; class_id = c;}
    }
    if (stats && score >= 0 && score <= 1) {
      if (score > stats->top_score) {stats->top_score = score; stats->top_class = class_id;}
      if (score >= score_threshold) {++stats->above_threshold;}
    }
    if (score < std::min(0.3f, score_threshold) || score > 1) {continue;}
    // Keep only illuminated enemy ordinary armor. No dart/buff/robot armor targets.
    const bool blue = enemy == "blue";
    const bool outpost = class_id == (simulation ? (blue ? 3 : 2) : (blue ? 18 : 19));
    const bool large_base = !simulation && class_id == (blue ? 21 : 22);
    const bool small_base = class_id == (simulation ? (blue ? 1 : 0) : (blue ? 25 : 26));
    const bool base = large_base || small_base;
    const float x = channels.at<float>(0, i), y = channels.at<float>(1, i);
    const float w = channels.at<float>(2, i), h = channels.at<float>(3, i);
    if (!std::isfinite(x) || !std::isfinite(y) || !std::isfinite(w) || !std::isfinite(h) ||
      w <= 0 || h <= 0 || w / scale > 2 * image_size.width || h / scale > 2 * image_size.height)
    {continue;}
    const cv::Rect2f raw((x - w / 2) / scale, (y - h / 2) / scale, w / scale, h / scale);
    const cv::Rect2f clipped = raw & cv::Rect2f(0, 0, image_size.width, image_size.height);
    if (clipped.width < 2 || clipped.height < 2) {continue;}
    const auto rejected = [&](const std::string & reason) {
        if (stats && score >= 0.3f && score > stats->rejected_score) {
          stats->rejected_box = cv::Rect(clipped);
          stats->rejected_class = class_id;
          stats->rejected_score = score;
          stats->rejection = reason;
        }
      };
    if ((!outpost && !base) || score < score_threshold) {
      rejected(!outpost && !base ? "class rejected" : "score rejected");
      continue;
    }
    std::array<cv::Point2f, 4> points;
    bool valid = true;
    for (int k = 0; k < 4; ++k) {
      points[k] = {static_cast<float>(channels.at<float>(keypoints + 2*k, i) / scale),
        static_cast<float>(channels.at<float>(keypoints + 1 + 2*k, i) / scale)};
      const auto & p = points[k];
      if (!std::isfinite(p.x) || !std::isfinite(p.y) || p.x < 0 || p.y < 0 ||
        p.x >= image_size.width || p.y >= image_size.height ||
        p.x < raw.x - 0.1f * raw.width || p.x > raw.x + 1.1f * raw.width ||
        p.y < raw.y - 0.1f * raw.height || p.y > raw.y + 1.1f * raw.height)
      {valid = false;}
    }
    if (!valid) {rejected("keypoints rejected"); continue;}
    // Image roll is bounded by the aircraft; split into left/right bars, then top/bottom.
    std::sort(points.begin(), points.end(), [](const auto & a, const auto & b) {return a.x < b.x;});
    if (points[0].y > points[1].y) {std::swap(points[0], points[1]);}
    if (points[2].y < points[3].y) {std::swap(points[2], points[3]);}
    const std::vector<cv::Point2f> polygon(points.begin(), points.end());
    if (!cv::isContourConvex(polygon) || std::abs(cv::contourArea(polygon)) < 4 ||
      cv::norm(points[0] - points[1]) < 2 || cv::norm(points[2] - points[3]) < 2)
    {rejected("keypoints rejected"); continue;}
    candidates.push_back({cv::Rect(clipped), points, class_id, score, large_base, base ? "base" : "outpost"});
  }
  // NMS by semantic class, including the official map's small-base modules.
  std::vector<YoloDetection> result;
  for (int semantic : (simulation ? std::vector<int>{0, 1, 2, 3} : std::vector<int>{18, 19, 21, 22, 25, 26})) {
    std::vector<cv::Rect> boxes;
    std::vector<float> scores;
    std::vector<size_t> lookup;
    for (size_t i = 0; i < candidates.size(); ++i) {
      if (candidates[i].class_id != semantic) {continue;}
      boxes.push_back(candidates[i].box);
      scores.push_back(candidates[i].confidence);
      lookup.push_back(i);
    }
    std::vector<int> kept;
    cv::dnn::NMSBoxes(boxes, scores, score_threshold, nms_threshold, kept);
    for (int i : kept) {result.push_back(candidates[lookup[i]]);}
  }
  return result;
}
}  // namespace rm_drone
