#pragma once
// Minimal logging for the ROS-free EGO port. Upstream EGO used printf/cout and
// the ROS 2 logger; the embedded build only needs stderr diagnostics, so this
// header provides the three severity macros used by the ported sources.
//
// Include root: `real/` (this file is `real/tasks/ego/ego_log.hpp`).
#include <cstdarg>
#include <cstdio>

namespace ego_planner
{
namespace detail
{

inline void egoLog(const char * level, const char * file, int line, const char * format, ...)
{
  std::fprintf(stderr, "[ego %s] %s:%d: ", level, file, line);
  va_list args;
  va_start(args, format);
  std::vfprintf(stderr, format, args);
  va_end(args);
  std::fputc('\n', stderr);
}

}  // namespace detail
}  // namespace ego_planner

#define EGO_LOG_INFO(...) ::ego_planner::detail::egoLog("info", __FILE__, __LINE__, __VA_ARGS__)
#define EGO_LOG_WARN(...) ::ego_planner::detail::egoLog("warn", __FILE__, __LINE__, __VA_ARGS__)
#define EGO_LOG_ERROR(...) ::ego_planner::detail::egoLog("error", __FILE__, __LINE__, __VA_ARGS__)
