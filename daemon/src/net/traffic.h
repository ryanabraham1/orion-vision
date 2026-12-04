// Bytes oriond actually writes to sockets, per category, with a sliding-window rate (Status
// network.usage). Thread-safe; add() is cheap (one short critical section).
#pragma once

#include <array>
#include <atomic>
#include <string>
#include <cstddef>
#include <cstdint>
#include <cstdio>
#include <mutex>

namespace orion::net {

enum class Cat : int { Preview = 0, Sse = 1, Api = 2, Nt = 3, Loopback = 4 };
constexpr int kCats = 5;

class Traffic {
 public:
  static constexpr int kBucketUs = 100'000;
  static constexpr int kBuckets = 20;   // 2 s window
  static constexpr double kWindowS = kBucketUs * kBuckets / 1e6;

  struct Snapshot {
    std::array<double, kCats> bps{};        // bit/s over the window
    std::array<uint64_t, kCats> total{};    // bytes since start
  };

  void add(Cat c, size_t bytes, int64_t now_us);
  void add(Cat c, size_t bytes);
  Snapshot snapshot(int64_t now_us) const;
  Snapshot snapshot() const;
  /// Radio (budgeted) bit/s excluding previews: SSE + API.
  double other_radio_bps(int64_t now_us) const;

  static Traffic& instance();

 private:
  mutable std::mutex mu_;
  std::array<std::array<uint64_t, kBuckets>, kCats> b_{};
  std::array<int64_t, kBuckets> id_{};
  std::array<uint64_t, kCats> total_{};
  int64_t start_us_ = -1;
  void roll(int64_t bucket);
};

/// "4", "0.5", "12.25": a bit rate in Mbit/s for messages (2 decimals, trailing zeros trimmed).
inline std::string mbit_str(double bps) {
  char b[32];
  std::snprintf(b, sizeof b, "%.2f", bps / 1e6);
  std::string s = b;
  while (s.back() == '0') s.pop_back();
  if (s.back() == '.') s.pop_back();
  return s;
}

/// Loopback peers (127/8, ::1, ::ffff:127/104) do not cross the robot radio and are not budgeted.
bool is_loopback(const std::string& addr);
/// Fault injection: count loopback clients as radio clients (budgets testable on one machine).
extern std::atomic<bool> loopback_is_radio;
inline bool is_radio_client(const std::string& addr) { return loopback_is_radio.load() || !is_loopback(addr); }
/// Category for `radio_cat` traffic to `addr` (Loopback when the peer is not a radio client).
inline Cat cat_for(const std::string& addr, Cat radio_cat) { return is_radio_client(addr) ? radio_cat : Cat::Loopback; }

}  // namespace orion::net
