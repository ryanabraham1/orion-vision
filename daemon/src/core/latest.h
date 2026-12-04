// Latest-value hand-off slot: the producer never blocks and never queues. If the consumer has not
// taken the previous value yet, it is replaced (and counted as dropped).
#pragma once

#include <chrono>
#include <condition_variable>
#include <cstdint>
#include <mutex>
#include <optional>

namespace hyperion {

template <class T>
class LatestSlot {
 public:
  /// Store `v`, replacing any untaken value. Returns true if a value was dropped.
  bool put(T&& v) {
    bool dropped;
    [[maybe_unused]] T old;   // holds a dropped value so it is destroyed outside the lock
    {
      std::lock_guard lk(mu_);
      dropped = full_;
      if (dropped) old = std::move(value_);   // destroyed outside the lock
      value_ = std::move(v);
      full_ = true;
      ++seq_;
      if (dropped) ++drops_;
    }
    cv_.notify_one();
    return dropped;
  }

  /// Wait up to `timeout` for a value; moves it out. Returns false on timeout or close().
  bool take(T& out, std::chrono::microseconds timeout) {
    std::unique_lock lk(mu_);
    if (!cv_.wait_for(lk, timeout, [&] { return full_ || closed_; })) return false;
    if (!full_) return false;
    out = std::move(value_);
    value_ = T{};
    full_ = false;
    return true;
  }

  bool try_take(T& out) {
    std::lock_guard lk(mu_);
    if (!full_) return false;
    out = std::move(value_);
    value_ = T{};
    full_ = false;
    return true;
  }

  void close() {
    {
      std::lock_guard lk(mu_);
      closed_ = true;
    }
    cv_.notify_all();
  }
  void reopen() {
    std::lock_guard lk(mu_);
    closed_ = false;
  }
  void clear() {
    T old;
    std::lock_guard lk(mu_);
    if (full_) old = std::move(value_);
    value_ = T{};
    full_ = false;
  }
  uint64_t drops() const {
    std::lock_guard lk(mu_);
    return drops_;
  }

 private:
  mutable std::mutex mu_;
  std::condition_variable cv_;
  T value_{};
  bool full_ = false;
  bool closed_ = false;
  uint64_t seq_ = 0;
  uint64_t drops_ = 0;
};

/// Multi-reader "latest snapshot" with a sequence number. Readers copy the value out (copy
/// assignment reuses the reader's capacity, so no allocation once warm). Readers can wait for a
/// newer sequence than the one they last saw.
template <class T>
class Snapshot {
 public:
  template <class F>
  void update(F&& f) {
    {
      std::lock_guard lk(mu_);
      f(value_);
      ++seq_;
    }
    cv_.notify_all();
  }
  uint64_t read(T& out) const {
    std::lock_guard lk(mu_);
    out = value_;
    return seq_;
  }
  /// Wait until seq > last_seq (or timeout); returns the new seq (or last_seq on timeout).
  uint64_t wait_read(T& out, uint64_t last_seq, std::chrono::milliseconds timeout) const {
    std::unique_lock lk(mu_);
    if (!cv_.wait_for(lk, timeout, [&] { return seq_ > last_seq; })) return last_seq;
    out = value_;
    return seq_;
  }
  uint64_t seq() const {
    std::lock_guard lk(mu_);
    return seq_;
  }

 private:
  mutable std::mutex mu_;
  mutable std::condition_variable cv_;
  T value_{};
  uint64_t seq_ = 0;
};

}  // namespace hyperion
