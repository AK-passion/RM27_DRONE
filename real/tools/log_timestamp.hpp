#pragma once

#include <chrono>
#include <ctime>
#include <iomanip>
#include <sstream>
#include <string>

namespace tools {
// 本机系统时间，精确到毫秒。耗时统计另用 steady_clock。
inline std::string log_timestamp()
{
  using namespace std::chrono;
  const auto now = system_clock::now();
  const auto sec = time_point_cast<seconds>(now);
  const auto raw = system_clock::to_time_t(sec);
  std::tm local{};
#ifdef _WIN32
  localtime_s(&local, &raw);
#else
  localtime_r(&raw, &local);
#endif
  std::ostringstream out;
  out << std::put_time(&local, "[%Y-%m-%d %H:%M:%S.") << std::setfill('0')
      << std::setw(3) << duration_cast<milliseconds>(now - sec).count() << "] ";
  return out.str();
}
}  // namespace tools
