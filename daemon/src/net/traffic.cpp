#include "net/traffic.h"

#include <algorithm>

#include "core/time.h"

namespace orion::net {

std::atomic<bool> loopback_is_radio{false};

bool is_loopback(const std::string& a) {
  return a.rfind("127.", 0) == 0 || a == "::1" || a.rfind("::ffff:127.", 0) == 0 || a == "localhost";
}

Traffic& Traffic::instance() {
  static Traffic t;
  return t;
}

void Traffic::roll(int64_t bucket) {
  const int i = int(bucket % kBuckets);
  if (id_[size_t(i)] != bucket) {
    id_[size_t(i)] = bucket;
    for (auto& c : b_) c[size_t(i)] = 0;
  }
}

void Traffic::add(Cat c, size_t bytes, int64_t now_us) {
  const int64_t bucket = now_us / kBucketUs;
  std::lock_guard lk(mu_);
  if (start_us_ < 0) start_us_ = now_us;
  roll(bucket);
  b_[size_t(c)][size_t(bucket % kBuckets)] += bytes;
  total_[size_t(c)] += bytes;
}

void Traffic::add(Cat c, size_t bytes) { add(c, bytes, mono_us()); }

Traffic::Snapshot Traffic::snapshot(int64_t now_us) const {
  Snapshot s;
  const int64_t bucket = now_us / kBucketUs;
  std::lock_guard lk(mu_);
  // Window: the kBuckets-1 completed buckets plus the elapsed part of the current one.
  double span_s = ((kBuckets - 1) * kBucketUs + (now_us - bucket * kBucketUs)) / 1e6;
  if (start_us_ >= 0) span_s = std::min(span_s, std::max(0.1, (now_us - start_us_) / 1e6));
  for (int c = 0; c < kCats; ++c) {
    uint64_t sum = 0;
    for (int k = 0; k < kBuckets; ++k)
      if (id_[size_t(k)] > bucket - kBuckets && id_[size_t(k)] <= bucket) sum += b_[size_t(c)][size_t(k)];
    s.bps[size_t(c)] = span_s > 0 ? sum * 8.0 / span_s : 0.0;
    s.total[size_t(c)] = total_[size_t(c)];
  }
  return s;
}

Traffic::Snapshot Traffic::snapshot() const { return snapshot(mono_us()); }

double Traffic::other_radio_bps(int64_t now_us) const {
  auto s = snapshot(now_us);
  return s.bps[size_t(Cat::Sse)] + s.bps[size_t(Cat::Api)];
}

}  // namespace orion::net
