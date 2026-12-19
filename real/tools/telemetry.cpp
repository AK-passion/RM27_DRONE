#include "tools/log_timestamp.hpp"
#include "tools/telemetry.hpp"

#include <iostream>
#ifdef RM_HAVE_FOXGLOVE
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <cstddef>
#include <cstdint>
#include <vector>
#include <deque>
#include <iomanip>
#include <locale>
#include <sstream>
#include <stdexcept>
#include <foxglove/channel.hpp>
#include <foxglove/messages.hpp>
#include <foxglove/websocket.hpp>
#include <opencv2/imgcodecs.hpp>
#include <opencv2/imgproc.hpp>
#ifdef __linux__
#include <atomic>
#include <cctype>
#include <condition_variable>
#include <ctime>
#include <filesystem>
#include <fstream>
#include <mutex>
#include <thread>
#include <unistd.h>
#endif
#endif

namespace tools {

#ifdef RM_HAVE_FOXGLOVE
namespace {
namespace fg = foxglove;
namespace msg = foxglove::messages;
using Clock = std::chrono::steady_clock;

template<class T>
T checked(fg::FoxgloveResult<T> result)
{
  if (!result.has_value()) throw std::runtime_error(fg::strerror(result.error()));
  return std::move(result.value());
}

template<std::size_t N>
bool finite(const std::array<double, N> &values)
{
  return std::all_of(values.begin(), values.end(), [](double x) { return std::isfinite(x); });
}

// JSON 字段名支持中文和空格，转义引号及反斜杠。
void quote(std::ostream &out, std::string_view value)
{
  out << '"';
  for (unsigned char c : value) {
    if (c == '"' || c == '\\') out << '\\' << static_cast<char>(c);
    else if (c < 32) out << '?';
    else out << static_cast<char>(c);
  }
  out << '"';
}

fg::WebSocketServer start_server(const std::string &mode)
{
  fg::WebSocketServerOptions options;
  options.name = mode;
  options.host = "0.0.0.0";
  options.port = 8765;
  // 不提供客户端发布、服务调用和参数修改能力。
  return checked(fg::WebSocketServer::create(std::move(options)));
}

// 统一数值消息格式，业务字段可按需要增加。
fg::RawChannel metrics_channel(Telemetry::Fields fields)
{
  std::ostringstream schema_text;
  schema_text << R"({
    "type":"object",
    "properties":{
      "pose_valid":{"type":"boolean"},
      "sensor_time_s":{"type":"number"},
      "position_m":{"type":"object","properties":{"x":{"type":"number"},"y":{"type":"number"},"z":{"type":"number"}}},
      "velocity_m_s":{"type":"object","properties":{"x":{"type":"number"},"y":{"type":"number"},"z":{"type":"number"}}},
      "orientation_wxyz":{"type":"object","properties":{"w":{"type":"number"},"x":{"type":"number"},"y":{"type":"number"},"z":{"type":"number"}}},
      "metrics":{"type":"object","additionalProperties":{"type":"number"},"properties":{)";
  bool first = true;
  for (const auto &[key, value] : fields) {
    if (!first) schema_text << ',';
    first = false;
    quote(schema_text, key);
    schema_text << R"(:{"type":"number"})";
  }
  schema_text << "}}}}";
  const auto json_schema = schema_text.str();
  fg::Schema schema{"rm27.Telemetry", "jsonschema",
    reinterpret_cast<const std::byte *>(json_schema.data()), json_schema.size()};
  return checked(fg::RawChannel::create("/metrics", "json", schema));
}

void xyz(std::ostream &out, const std::array<double, 3> &v)
{
  out << "{\"x\":" << v[0] << ",\"y\":" << v[1] << ",\"z\":" << v[2] << '}';
}
#ifdef __linux__
// 只读取 Linux 内核统计信息，不调用外部程序。
struct CpuTicks {
  uint64_t total = 0;
  uint64_t idle = 0;
};

std::optional<CpuTicks> cpu_ticks()
{
  std::ifstream in("/proc/stat");
  std::string name;
  std::array<uint64_t, 8> ticks{};
  if (!(in >> name) || name != "cpu") return std::nullopt;
  for (auto &tick : ticks)
    if (!(in >> tick)) return std::nullopt;
  CpuTicks result;
  for (auto tick : ticks) result.total += tick;
  result.idle = ticks[3] + ticks[4];  // idle + iowait，不重复统计 guest。
  return result;
}

std::optional<double> process_cpu_seconds()
{
  // 用户态 + 内核态 CPU 时间，包含本进程所有线程。
  const auto ticks = std::clock();
  if (ticks == static_cast<std::clock_t>(-1)) return std::nullopt;
  return static_cast<double>(ticks) / CLOCKS_PER_SEC;
}

std::optional<double> read_kib(const std::string &line, const std::string &key)
{
  if (line.compare(0, key.size(), key) != 0) return std::nullopt;
  std::istringstream in(line.substr(key.size()));
  double value;
  if (!(in >> value) || value < 0) return std::nullopt;
  return value;
}

std::filesystem::path cpu_temperature_path()
{
  // 只选择明确标为 CPU 的温区，找不到就不显示温度。
  std::error_code ec;
  for (std::filesystem::directory_iterator it("/sys/class/thermal", ec), end;
       !ec && it != end; it.increment(ec)) {
    if (it->path().filename().string().find("thermal_zone") != 0) continue;
    std::ifstream in(it->path() / "type");
    std::string type;
    if (!(in >> type)) continue;
    std::transform(type.begin(), type.end(), type.begin(),
      [](unsigned char c) { return static_cast<char>(std::tolower(c)); });
    if (type.find("cpu") != std::string::npos) return it->path() / "temp";
  }
  return {};
}

fg::RawChannel system_channel()
{
  constexpr std::string_view schema_text = R"({
    "type":"object",
    "properties":{
      "整机 CPU（%）":{"type":"number"},
      "本程序 CPU 占整机（%）":{"type":"number"},
      "整机内存（%）":{"type":"number"},
      "本程序内存占整机（%）":{"type":"number"},
      "交换空间（%）":{"type":"number"},
      "cpu_usage":{"type":"number"},
      "process_cpu_usage":{"type":"number"},
      "memory_usage":{"type":"number"},
      "process_memory_mb":{"type":"number"},
      "memory_available_mb":{"type":"number"},
      "swap_usage_mb":{"type":"number"},
      "cpu_temperature":{"type":"number"},
      "jpeg_encode_ms":{"type":"number"},
      "image_bandwidth_kbps":{"type":"number"}
    }
  })";
  fg::Schema schema{"rm27.System", "jsonschema",
    reinterpret_cast<const std::byte *>(schema_text.data()), schema_text.size()};
  return checked(fg::RawChannel::create("/system", "json", schema));
}

// 独立的低频采样线程：即使业务循环阻塞，也能继续刷新性能曲线。
class SystemMonitor {
 public:
  SystemMonitor() : channel_(system_channel()), worker_([this] { run(); }) {}
  ~SystemMonitor()
  {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      stop_ = true;
    }
    wake_.notify_one();
    worker_.join();
  }

  void record_image(double encode_ms, std::size_t bytes)
  {
    jpeg_ms_.store(encode_ms, std::memory_order_relaxed);
    image_bytes_.fetch_add(bytes, std::memory_order_relaxed);
  }

 private:
  void run()
  {
    try {
      const auto temperature_path = cpu_temperature_path();
      const long ticks_per_second = ::sysconf(_SC_CLK_TCK);
      auto prev_cpu = cpu_ticks();
      auto prev_process = process_cpu_seconds();
      auto prev_time = Clock::now();
      std::unique_lock<std::mutex> lock(mutex_);
      while (!wake_.wait_for(lock, std::chrono::seconds(1), [this] { return stop_; })) {
        lock.unlock();
        const auto now = Clock::now();
        const double elapsed = std::chrono::duration<double>(now - prev_time).count();
        const auto cpu = cpu_ticks();
        const auto process = process_cpu_seconds();
        std::ostringstream out;
        out.imbue(std::locale::classic());
        out << std::setprecision(6) << '{';
        bool first = true;
        const auto add = [&](const char *key, double value) {
          if (!std::isfinite(value) || value < 0) return;
          if (!first) out << ',';
          first = false;
          quote(out, key);
          out << ':' << value;
        };
        if (cpu && prev_cpu && cpu->total > prev_cpu->total &&
            cpu->idle >= prev_cpu->idle) {
          const auto total = cpu->total - prev_cpu->total;
          const auto idle = cpu->idle - prev_cpu->idle;
          if (idle <= total) {
            const double usage = 100.0 * (total - idle) / total;
            add("整机 CPU（%）", usage);
            add("cpu_usage", usage);
          }
          // /proc/stat 的总 tick 覆盖所有核心，原 process_cpu_usage 仍按单核计。
          if (process && prev_process && ticks_per_second > 0)
            add("本程序 CPU 占整机（%）", 100.0 * (*process - *prev_process) * ticks_per_second / total);
        }
        if (process && prev_process && elapsed > 0)
          add("process_cpu_usage", 100.0 * (*process - *prev_process) / elapsed);
        prev_cpu = cpu;
        prev_process = process;
        prev_time = now;

        std::optional<double> total, available, swap_total, swap_free;
        std::ifstream memory("/proc/meminfo");
        for (std::string line; std::getline(memory, line);) {
          if (auto v = read_kib(line, "MemTotal:")) total = v;
          else if (auto v = read_kib(line, "MemAvailable:")) available = v;
          else if (auto v = read_kib(line, "SwapTotal:")) swap_total = v;
          else if (auto v = read_kib(line, "SwapFree:")) swap_free = v;
        }
        if (total && available && *total > 0 && *available <= *total) {
          const double usage = 100.0 * (1.0 - *available / *total);
          add("整机内存（%）", usage);
          add("memory_usage", usage);
        }
        if (available) add("memory_available_mb", *available / 1024.0);
        if (swap_total && swap_free && *swap_free <= *swap_total) {
          const double used = *swap_total - *swap_free;
          if (*swap_total > 0) add("交换空间（%）", 100.0 * used / *swap_total);
          add("swap_usage_mb", used / 1024.0);
        }

        std::ifstream status("/proc/self/status");
        for (std::string line; std::getline(status, line);) {
          if (auto rss = read_kib(line, "VmRSS:")) {
            if (total && *total > 0) add("本程序内存占整机（%）", 100.0 * *rss / *total);
            add("process_memory_mb", *rss / 1024.0);
            break;
          }
        }
        if (!temperature_path.empty()) {
          std::ifstream temperature(temperature_path);
          double milli_c;
          if (temperature >> milli_c) add("cpu_temperature", milli_c / 1000.0);
        }

        // JPEG 耗时为最近一次编码耗时；带宽为统计周期内的 JPEG 有效载荷，
        // 不包含 WebSocket/TCP 开销，也不乘以客户端数量。
        add("jpeg_encode_ms", jpeg_ms_.exchange(-1, std::memory_order_relaxed));
        const auto bytes = image_bytes_.exchange(0, std::memory_order_relaxed);
        if (elapsed > 0) add("image_bandwidth_kbps", 8.0 * bytes / elapsed / 1000.0);
        out << '}';
        if (channel_.hasSinks()) {
          const auto data = out.str();
          channel_.log(reinterpret_cast<const std::byte *>(data.data()), data.size());
        }
        lock.lock();
      }
    } catch (const std::exception &e) {
      std::cerr << tools::log_timestamp() << "System monitor stopped: " << e.what() << '\n';
    }
  }

  fg::RawChannel channel_;
  std::atomic<double> jpeg_ms_{-1};
  std::atomic<uint64_t> image_bytes_{0};
  std::mutex mutex_;
  std::condition_variable wake_;
  bool stop_ = false;
  std::thread worker_;
};
#endif

}  // namespace

struct Telemetry::Impl {
  fg::WebSocketServer server;
  std::optional<fg::RawChannel> metrics;
  std::optional<msg::CompressedImageChannel> image_channel;
  std::optional<msg::FrameTransformChannel> transform;
  std::optional<msg::SceneUpdateChannel> trajectory;
  std::optional<msg::SceneUpdateChannel> visual_scene;
  Clock::time_point last_scene{};
  bool scene_paced_by_caller = false;
  std::deque<msg::Point3> points;
  Clock::time_point last{}, last_image{};
#ifdef __linux__
  std::unique_ptr<SystemMonitor> system_monitor;
#endif

  Impl(const std::string &mode, bool show_pose)
    : server(start_server(mode)), scene_paced_by_caller(mode == "traj_test")
  {
    if (show_pose) {
      transform.emplace(checked(msg::FrameTransformChannel::create("/local/transform")));
      trajectory.emplace(checked(msg::SceneUpdateChannel::create("/local/trajectory")));
    }
#ifdef __linux__
    try {
      system_monitor = std::make_unique<SystemMonitor>();
    } catch (const std::exception &e) {
      std::cerr << tools::log_timestamp() << "System monitor disabled: " << e.what() << '\n';
    }
#endif
  }


  void publish_scene(const std::vector<SceneBox> &boxes, const std::string &frame, const ScenePath &path)
  {
    if (!visual_scene)
      visual_scene.emplace(checked(msg::SceneUpdateChannel::create("/vision/scene")));
    const auto now = Clock::now();
    if ((!scene_paced_by_caller && now - last_scene < std::chrono::milliseconds(250)) ||
        server.clientCount() == 0 || !visual_scene->hasSinks()) return;
    last_scene = now;
    const auto ns = static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::system_clock::now().time_since_epoch()).count());
    msg::SceneEntity entity;
    entity.timestamp = msg::Timestamp{static_cast<uint32_t>(ns / 1000000000),
      static_cast<uint32_t>(ns % 1000000000)};
    entity.frame_id = frame;
    entity.id = "visual_test";
    entity.frame_locked = true;
    // 同一实体每次完整替换，目标丢失时不会残留旧模型。
    for (const auto &box : boxes) {
      if (!finite(box.position_m) || !finite(box.orientation_wxyz) ||
          !finite(box.size_m) || !finite(box.color_rgba)) continue;
      const auto &p = box.position_m;
      const auto &q = box.orientation_wxyz;
      const auto &s = box.size_m;
      const auto &c = box.color_rgba;
      const msg::Pose pose{msg::Vector3{p[0], p[1], p[2]},
        msg::Quaternion{q[1], q[2], q[3], q[0]}};
      msg::CubePrimitive cube;
      cube.pose = pose;
      cube.size = msg::Vector3{s[0], s[1], s[2]};
      cube.color = msg::Color{c[0], c[1], c[2], c[3]};
      entity.cubes.push_back(std::move(cube));
      if (!box.axes) continue;
      for (int axis = 0; axis < 3; ++axis) {
        msg::LinePrimitive line;
        line.pose = pose;
        line.type = msg::LinePrimitive::LineType::LINE_STRIP;
        line.thickness = 2;
        line.scale_invariant = true;
        line.color = msg::Color{axis == 0 ? 1.0 : 0.0, axis == 1 ? 1.0 : 0.0,
          axis == 2 ? 1.0 : 0.0, 1.0};
        msg::Point3 end{};
        if (axis == 0) end.x = 0.08;
        if (axis == 1) end.y = 0.08;
        if (axis == 2) end.z = 0.08;
        line.points = {{0, 0, 0}, end};
        entity.lines.push_back(std::move(line));
      }
    }
    if (path.size() > 1) {
      msg::LinePrimitive line;
      line.type = msg::LinePrimitive::LineType::LINE_STRIP;
      line.pose = msg::Pose{msg::Vector3{}, msg::Quaternion{0, 0, 0, 1}};
      line.thickness = 3;
      line.scale_invariant = true;
      line.color = msg::Color{0, 0.85, 1, 1};
      for (const auto &p : path) line.points.push_back({p[0], p[1], p[2]});
      entity.lines.push_back(std::move(line));
    }
    msg::SceneUpdate update;
    update.entities.push_back(std::move(entity));
    visual_scene->log(update, ns);
  }

  void publish(const cv::Mat &image, Fields fields,
               const std::optional<Pose> &pose, bool force)
  {
    if (!metrics) metrics.emplace(metrics_channel(fields));
    if (!image.empty() && !image_channel)
      image_channel.emplace(checked(msg::CompressedImageChannel::create("/camera/image")));
    const auto now = Clock::now();
    if (!force && now - last < std::chrono::milliseconds(250)) return;
    last = now;

    const bool valid = pose && std::isfinite(pose->time_s) &&
      finite(pose->position_m) && finite(pose->orientation_wxyz) &&
      (!pose->has_velocity || finite(pose->velocity_m_s));
    // 保留最多 1000 个降采样位置点，防止长时间运行积压内存。
    if (valid && trajectory) {
      const auto &p = pose->position_m;
      points.push_back({p[0], p[1], p[2]});
      if (points.size() > 1000) points.pop_front();
    }
    if (server.clientCount() == 0) return;

    // Foxglove 使用 Unix 时间；传感器单调时间仍保存在 sensor_time_s 中。
    const auto ns = static_cast<uint64_t>(std::chrono::duration_cast<std::chrono::nanoseconds>(
      std::chrono::system_clock::now().time_since_epoch()).count());
    const msg::Timestamp stamp{static_cast<uint32_t>(ns / 1000000000),
      static_cast<uint32_t>(ns % 1000000000)};

    if (metrics->hasSinks()) {
      std::ostringstream out;
      out.imbue(std::locale::classic());
      out << std::setprecision(12) << "{\"pose_valid\":" << (valid ? "true" : "false")
          << ",\"metrics\":{";
      bool first = true;
      for (const auto &[key, value] : fields) {
        if (!std::isfinite(value)) continue;
        if (!first) out << ',';
        first = false;
        quote(out, key);
        out << ':' << value;
      }
      out << '}';
      if (valid) {
        out << ",\"sensor_time_s\":" << pose->time_s << ",\"position_m\":";
        xyz(out, pose->position_m);
        if (pose->has_velocity) {
          out << ",\"velocity_m_s\":";
          xyz(out, pose->velocity_m_s);
        }
        const auto &q = pose->orientation_wxyz;
        out << ",\"orientation_wxyz\":{\"w\":" << q[0] << ",\"x\":" << q[1]
            << ",\"y\":" << q[2] << ",\"z\":" << q[3] << '}';
      }
      out << '}';
      const auto data = out.str();
      metrics->log(reinterpret_cast<const std::byte *>(data.data()), data.size(), ns);
    }

    // 只有订阅图像时才进行 JPEG 编码；默认最多 2 FPS，调用方自行定时可用 force。
    if (image_channel && image_channel->hasSinks() && !image.empty() &&
        (force || now - last_image >= std::chrono::milliseconds(500))) {
      last_image = now;
      cv::Mat preview;
      const double scale = std::min(1.0, 480.0 / image.cols);
      cv::resize(image, preview, {}, scale, scale, cv::INTER_AREA);
      std::vector<unsigned char> jpeg;
      const auto encode_start = Clock::now();
      if (cv::imencode(".jpg", preview, jpeg, {cv::IMWRITE_JPEG_QUALITY, 60})) {
#ifdef __linux__
        const double encode_ms = std::chrono::duration<double, std::milli>(
          Clock::now() - encode_start).count();
#endif
        msg::CompressedImage data;
        data.timestamp = stamp;
        data.frame_id = "camera";
        data.format = "jpeg";
        data.data.resize(jpeg.size());
        std::memcpy(data.data.data(), jpeg.data(), jpeg.size());
        const auto result = image_channel->log(data, ns);
#ifdef __linux__
        if (system_monitor)
          system_monitor->record_image(encode_ms,
            result == fg::FoxgloveError::Ok ? jpeg.size() : 0);
#endif
      }
    }

    if (!valid || !transform) return;
    // 局部坐标系下的机体位姿；SDK 四元数顺序为 xyzw。
    const auto &p = pose->position_m;
    const auto &q = pose->orientation_wxyz;
    if (transform->hasSinks()) {
      msg::FrameTransform tf;
      tf.timestamp = stamp;
      tf.parent_frame_id = "local";
      tf.child_frame_id = "drone";
      tf.translation = msg::Vector3{p[0], p[1], p[2]};
      tf.rotation = msg::Quaternion{q[1], q[2], q[3], q[0]};
      transform->log(tf, ns);
    }
    if (trajectory->hasSinks() && points.size() >= 2) {
      msg::LinePrimitive line;
      line.type = msg::LinePrimitive::LineType::LINE_STRIP;
      line.pose = msg::Pose{msg::Vector3{}, msg::Quaternion{0, 0, 0, 1}};
      line.thickness = 2;
      line.scale_invariant = true;
      line.color = msg::Color{0.15, 0.55, 1.0, 1.0};
      line.points.assign(points.begin(), points.end());
      msg::SceneEntity entity;
      entity.timestamp = stamp;
      entity.frame_id = "local";
      entity.id = "trajectory";
      entity.frame_locked = true;
      entity.lines.push_back(std::move(line));
      msg::SceneUpdate scene;
      scene.entities.push_back(std::move(entity));
      trajectory->log(scene, ns);
    }
  }
};
#else
struct Telemetry::Impl {};
#endif

Telemetry::Telemetry(bool enabled, std::string mode, bool show_pose)
{
  if (!enabled) return;
#ifdef RM_HAVE_FOXGLOVE
  try {
    impl_ = std::make_unique<Impl>(mode, show_pose);
    std::cout << tools::log_timestamp() << "Foxglove: ws://<board-ip>:8765 (" << mode << ")\n";
  } catch (const std::exception &e) {
    std::cerr << tools::log_timestamp() << "Debug telemetry disabled: " << e.what() << '\n';
  }
#else
  std::cerr << tools::log_timestamp() << "Debug telemetry disabled: rebuild with RM_ENABLE_FOXGLOVE=ON\n";
#endif
}

Telemetry::~Telemetry() = default;
bool Telemetry::enabled() const { return static_cast<bool>(impl_); }

void Telemetry::publish(const cv::Mat &image, Fields fields,
                        const std::optional<Pose> &pose, bool force)
{
#ifdef RM_HAVE_FOXGLOVE
  if (!impl_) return;
  try {
    impl_->publish(image, fields, pose, force);
  } catch (const std::exception &e) {
    std::cerr << tools::log_timestamp() << "Debug telemetry disabled: " << e.what() << '\n';
    impl_.reset();
  }
#endif
}

void Telemetry::publish_scene(const std::vector<SceneBox> &boxes, const std::string &frame, const ScenePath &path)
{
#ifdef RM_HAVE_FOXGLOVE
  if (!impl_) return;
  try {
    impl_->publish_scene(boxes, frame, path);
  } catch (const std::exception &e) {
    std::cerr << tools::log_timestamp() << "Debug scene disabled: " << e.what() << '\n';
    impl_.reset();
  }
#endif
}

}  // namespace tools
