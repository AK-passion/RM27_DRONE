#pragma once
// Maps the flight controller's state sample clock to the host monotonic clock.
// The serial protocol carries a 64-bit sample timestamp, but it may be the
// MCU boot clock rather than Linux CLOCK_MONOTONIC. We estimate the offset from
// the host receipt time of each batch and use a median over recent batches so a
// single scheduling glitch cannot move the state timeline.
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <deque>
#include <vector>

namespace tools
{

class ClockAligner
{
public:
  explicit ClockAligner(std::size_t window = 31) : window_(window) {}

  // `host_received_ns` is the host steady_clock receipt time for the batch;
  // `sensor_ns` is the sample timestamp of the packet used as the batch anchor
  // (normally the last packet in the batch).
  void observe(std::int64_t host_received_ns, std::int64_t sensor_ns)
  {
    if (sensor_ns <= 0 || !std::isfinite(static_cast<double>(sensor_ns)) ||
      !std::isfinite(static_cast<double>(host_received_ns))) {
      return;
    }
    offsets_.push_back(host_received_ns - sensor_ns);
    while (offsets_.size() > window_) {offsets_.pop_front();}
  }

  bool ready() const {return !offsets_.empty();}

  std::int64_t toHost(std::int64_t sensor_ns) const
  {
    if (sensor_ns <= 0 || offsets_.empty()) {return 0;}
    return sensor_ns + medianOffset();
  }

  // Converts a sensor timestamp only when the mapped value would advance past
  // `last_host_ns`; otherwise returns 0 so the caller can drop the sample.
  std::int64_t toHostAfter(std::int64_t sensor_ns, std::int64_t last_host_ns) const
  {
    const auto mapped = toHost(sensor_ns);
    return mapped > last_host_ns ? mapped : 0;
  }

private:
  std::int64_t medianOffset() const
  {
    std::vector<std::int64_t> sorted(offsets_.begin(), offsets_.end());
    std::sort(sorted.begin(), sorted.end());
    return sorted[sorted.size() / 2];
  }

  std::size_t window_;
  std::deque<std::int64_t> offsets_;
};

}  // namespace tools
