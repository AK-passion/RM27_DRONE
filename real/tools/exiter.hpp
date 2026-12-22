#pragma once
#include <csignal>

namespace tools {
// 每个进程的主入口持有一个。信号处理器只置位，线程回收和串口收尾由主循环完成。
class Exiter {
 public:
  Exiter() {
    interrupted_ = 0;
    std::signal(SIGINT, interrupt);
    std::signal(SIGTERM, interrupt);
  }
  bool exit() const { return interrupted_ != 0; }

 private:
  inline static volatile std::sig_atomic_t interrupted_ = 0;
  static void interrupt(int) { interrupted_ = 1; }
};
}  // namespace tools
