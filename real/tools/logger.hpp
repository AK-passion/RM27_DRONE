#pragma once

#include <chrono>
#include <ctime>
#include <iomanip>
#include <iostream>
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

// 每行先在本地格式化，避免精度和格式设置影响其他线程的输出。
template<class... Args>
inline void log(std::ostream &out, const Args &...args)
{
  std::ostringstream line;
  line << log_timestamp();
  (line << ... << args);
  line << '\n';
  out << line.str();
}

// 串口发送值和无串口预览值使用同样的单位和精度。
inline std::string motion_fields(double vx, double vy, double z, double yaw, double omega)
{
  std::ostringstream line;
  line << std::fixed << std::setprecision(4)
       << " vx=" << vx << " vy=" << vy << " m/s z=" << z << " m yaw=" << yaw << " rad"
       << " omega=" << omega << " rad/s";
  return line.str();
}
}  // namespace tools
