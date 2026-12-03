#include "nt/time_sync.h"

#include <algorithm>
#include <cmath>
#include <cstdlib>

namespace hyperion {

int64_t TimeSyncFilter::min_rtt_us() const {
  int64_t m = INT64_MAX;
  for (size_t i = 0; i < n_; ++i) m = std::min(m, win_[i].s.rtt());
  return n_ ? m : 0;
}

int64_t TimeSyncFilter::jitter_us() const {
  if (n_ < 2) return 0;
  double mean = 0;
  size_t k = 0;
  for (size_t i = 0; i < n_; ++i)
    if (win_[i].gated) {
      mean += double(win_[i].s.rtt());
      ++k;
    }
  if (k < 2) return 0;
  mean /= double(k);
  double var = 0;
  for (size_t i = 0; i < n_; ++i)
    if (win_[i].gated) var += (double(win_[i].s.rtt()) - mean) * (double(win_[i].s.rtt()) - mean);
  return int64_t(std::sqrt(var / double(k - 1)));
}

int64_t TimeSyncFilter::estimate(int64_t now, int64_t* best_rtt) const {
  double best_score = 1e300;
  int64_t best_off = 0;
  for (size_t i = 0; i < n_; ++i) {
    const Entry& e = win_[i];
    if (!e.gated) continue;
    double score = double(e.s.rtt()) / 2.0 + double(now - e.s.t_recv_local) * kDriftBound;
    if (score < best_score) {
      best_score = score;
      best_off = e.s.offset();
      if (best_rtt) *best_rtt = e.s.rtt();
    }
  }
  return best_off;
}

void TimeSyncFilter::clear() {
  n_ = head_ = 0;
  has_ = false;
  disagree_ = 0;
  good_since_reset_ = 0;
  last_server_ = 0;
}

void TimeSyncFilter::reset_for_server_restart() {
  bool had = has_;
  clear();
  if (had) ++steps_;
}

TimeSyncFilter::Result TimeSyncFilter::add(const SyncSample& s) {
  const int64_t rtt = s.rtt();
  if (rtt < 0 || rtt > 10'000'000) return Result::Invalid;   // nonsense (or > 10 s)
  last_rtt_ = rtt;
  // Backwards server time on the same connection = server restarted.
  if (last_server_ != 0 && s.server_time + rtt + 100000 < last_server_) reset_for_server_restart();
  last_server_ = s.server_time;

  // Insert into the window (all samples: they define min_rtt).
  win_[head_] = Entry{s, false};
  size_t idx = head_;
  head_ = (head_ + 1) % kWindow;
  n_ = std::min(n_ + 1, kWindow);
  const int64_t min_rtt = min_rtt_us();
  if (rtt > min_rtt + kRttGateUs) {
    ++rejected_;
    return Result::Rejected;
  }
  win_[idx].gated = true;
  ++accepted_;
  last_good_ = s.t_recv_local;
  ++good_since_reset_;

  if (!has_) {
    applied_ = estimate(s.t_recv_local, nullptr);
    has_ = true;
    last_update_local_ = s.t_recv_local;
    disagree_ = 0;
    return Result::Initial;
  }

  // Step detection: does this good sample agree with the current estimate?
  const int64_t dev = std::llabs(s.offset() - applied_);
  if (dev > rtt / 2 + min_rtt / 2 + kStepThresholdUs) {
    disagree_samples_[size_t(disagree_)] = s;
    if (++disagree_ >= kStepConfirm) {
      // Clock step: rebuild the window from the disagreeing samples only.
      n_ = head_ = 0;
      for (int i = 0; i < kStepConfirm; ++i) {
        win_[head_] = Entry{disagree_samples_[size_t(i)], true};
        head_ = (head_ + 1) % kWindow;
        n_ = std::min(n_ + 1, kWindow);
      }
      applied_ = estimate(s.t_recv_local, nullptr);
      last_update_local_ = s.t_recv_local;
      disagree_ = 0;
      ++steps_;
      return Result::Stepped;
    }
    // Do not let a suspicious sample move the estimate.
    win_[idx].gated = false;
    return Result::Accepted;
  }
  disagree_ = 0;

  const int64_t target = estimate(s.t_recv_local, nullptr);
  const int64_t delta = target - applied_;
  if (std::llabs(delta) >= kStepThresholdUs) {
    applied_ = target;
    ++steps_;
    last_update_local_ = s.t_recv_local;
    return Result::Stepped;
  }
  const double dt = std::max<double>(1.0, double(s.t_recv_local - last_update_local_));
  const int64_t max_move = std::max<int64_t>(1, int64_t(dt * kMaxSlewPerSec));
  applied_ += std::clamp(delta, -max_move, max_move);
  last_update_local_ = s.t_recv_local;
  return Result::Accepted;
}

}  // namespace hyperion
