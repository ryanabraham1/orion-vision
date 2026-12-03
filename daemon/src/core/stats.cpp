#include "core/stats.h"

#include <algorithm>
#include <cmath>

namespace hyperion {

std::vector<float> RollingStat::values() const {
  uint64_t n = count();
  size_t m = size_t(std::min<uint64_t>(n, kN));
  std::vector<float> out(m);
  for (size_t i = 0; i < m; ++i) out[i] = vals_[(n - 1 - i) % kN].load(std::memory_order_relaxed);
  return out;
}

double RollingStat::percentile(double q) const {
  auto v = values();
  if (v.empty()) return 0.0;
  size_t k = size_t(std::clamp(std::ceil(q * double(v.size())) - 1.0, 0.0, double(v.size() - 1)));
  std::nth_element(v.begin(), v.begin() + long(k), v.end());
  return v[k];
}

double RollingStat::mean() const {
  auto v = values();
  if (v.empty()) return 0.0;
  double s = 0;
  for (float x : v) s += x;
  return s / double(v.size());
}

double RateMeter::rate(int64_t now_us) const {
  uint64_t n = n_.load(std::memory_order_acquire);
  if (n < 2) return 0.0;
  int64_t last = ts_[(n - 1) % kN].load(std::memory_order_relaxed);
  if (now_us - last > 1000000) return 0.0;
  // Walk back up to ~1 s.
  uint64_t m = std::min<uint64_t>(n, kN);
  uint64_t k = 1;
  int64_t first = last;
  for (; k < m; ++k) {
    int64_t t = ts_[(n - 1 - k) % kN].load(std::memory_order_relaxed);
    if (last - t > 1000000) break;
    first = t;
  }
  if (k < 2 || last == first) return 0.0;
  return double(k - 1) * 1e6 / double(last - first);
}

}  // namespace hyperion
