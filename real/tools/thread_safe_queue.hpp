// 中文导读（thread_safe_queue）：有界线程安全 FIFO，满时丢最旧值并支持关闭唤醒。
// 线程安全 FIFO：push 超出容量时丢最旧数据；pop 无数据时等待，close 会唤醒等待者。
#pragma once

#include <chrono>
#include <condition_variable>
#include <cstddef>
#include <deque>
#include <exception>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <utility>

namespace tools {

template<class T>
class ThreadSafeQueue {
 public:
  explicit ThreadSafeQueue(std::size_t capacity) : capacity_(capacity) {
    if (capacity == 0) throw std::invalid_argument("Queue capacity must be positive");
  }

  // Keep the newest values when the consumer falls behind.
  void push(T value) {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (closed_) return;
      queue_.push_back(std::move(value));
      if (queue_.size() > capacity_) queue_.pop_front();
    }
    ready_.notify_one();
  }

  std::optional<T> pop() {
    std::unique_lock<std::mutex> lock(mutex_);
    ready_.wait(lock, [this] { return closed_ || !queue_.empty(); });
    if (error_) std::rethrow_exception(error_);
    if (queue_.empty()) return std::nullopt;
    auto value = std::move(queue_.front());
    queue_.pop_front();
    return value;
  }

  // Return an empty result on timeout, or when the closed queue has drained.
  std::optional<T> pop_for(std::chrono::milliseconds timeout) {
    std::unique_lock<std::mutex> lock(mutex_);
    if (timeout.count() > 0 && !ready_.wait_for(lock, timeout, [this] { return closed_ || !queue_.empty(); })) {
      return std::nullopt;
    }
    if (error_) std::rethrow_exception(error_);
    if (queue_.empty()) return std::nullopt;
    auto value = std::move(queue_.front());
    queue_.pop_front();
    return value;
  }

  // Wake waiting consumers when the producer stops or fails.
  void close(std::exception_ptr error = {}) {
    {
      std::lock_guard<std::mutex> lock(mutex_);
      if (closed_) return;
      closed_ = true;
      error_ = std::move(error);
    }
    ready_.notify_all();
  }

 private:
  const std::size_t capacity_;
  std::mutex mutex_;
  std::condition_variable ready_;
  std::deque<T> queue_;
  bool closed_ = false;
  std::exception_ptr error_;
};

}  // namespace tools
