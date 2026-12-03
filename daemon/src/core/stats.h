// Rolling latency statistics. The hot path only writes one value into a ring (no locks, no
// allocation); readers (status thread, 4 Hz) compute median / p99 on a copy.
#pragma once

#include <array>
#include <atomic>
#include <cstdint>
#include <vector>

namespace hyperion {

class RollingStat {
 public:
  static constexpr size_t kN = 512;
  void add(double v) {
    uint64_t i = n_.load(std::memory_order_relaxed);
    vals_[i % kN].store(float(v), std::memory_order_relaxed);
    n_.store(i + 1, std::memory_order_release);
  }
  void reset() { n_.store(0); }
  uint64_t count() const { return n_.load(std::memory_order_acquire); }
  /// Copy of the most recent values (unordered).
  std::vector<float> values() const;
  double median() const { return percentile(0.5); }
  double p99() const { return percentile(0.99); }
  double percentile(double q) const;
  double mean() const;

 private:
  std::array<std::atomic<float>, kN> vals_{};
  std::atomic<uint64_t> n_{0};
};

/// Event-rate meter (frames per second over a sliding window of timestamps).
class RateMeter {
 public:
  static constexpr size_t kN = 128;
  void tick(int64_t t_us) {
    uint64_t i = n_.load(std::memory_order_relaxed);
    ts_[i % kN].store(t_us, std::memory_order_relaxed);
    n_.store(i + 1, std::memory_order_release);
  }
  /// Rate over the last ~1 s (or the available history), 0 if stale (> 1 s since last tick).
  double rate(int64_t now_us) const;
  void reset() { n_.store(0); }

 private:
  std::array<std::atomic<int64_t>, kN> ts_{};
  std::atomic<uint64_t> n_{0};
};

}  // namespace hyperion
