// Clock-offset filter (docs/ARCHITECTURE.md "Time synchronisation"; docs/NT_SCHEMA.md).
//
//   offset = server_time − rtt/2 − t_send_local      (server = local + offset)
//   (the server stamps when the ping arrives, i.e. at local time t_send + rtt/2)
//
// * sliding window of the last 30 exchanges; samples with rtt > min_rtt(window) + 2 ms are
//   rejected (RTT gate); if every sample fails the gate for 3 s (>= 5 samples) the path delay
//   changed: the window is re-based on the recent samples;
// * the estimate comes from the minimum-RTT accepted sample, with an NTP-style age penalty
//   (rtt/2 + age·50 ppm) so a very old sample cannot win forever against clock drift;
// * the applied offset slews (≤ 1 ms/s) for changes < 1 ms and steps otherwise (counted);
// * a server clock step is detected when 3 consecutive accepted samples disagree with the
//   estimate by more than their own uncertainty + 1 ms, or immediately when the transport
//   reports a new epoch / backwards server time (robot code restart). The window is then
//   discarded, the estimate is invalid until the next good sample (TIME_SYNCED clear), and the
//   step is counted.
// Pure logic, no I/O, no locks (callers serialise); unit tested.
#pragma once

#include <array>
#include <cstddef>
#include <cstdint>

namespace hyperion {

struct SyncSample {
  int64_t t_send_local = 0;   // local CLOCK_MONOTONIC µs when the ping left
  int64_t t_recv_local = 0;   // local µs when the pong arrived
  int64_t server_time = 0;    // server µs (stamped at receipt of the ping)
  int64_t rtt() const { return t_recv_local - t_send_local; }
  int64_t offset() const { return server_time - (t_send_local + t_recv_local) / 2; }
};

class TimeSyncFilter {
 public:
  static constexpr size_t kWindow = 30;
  static constexpr int64_t kRttGateUs = 2000;
  static constexpr int64_t kStepThresholdUs = 1000;
  static constexpr double kMaxSlewPerSec = 1000e-6;   // 1 ms of correction per second
  static constexpr double kDriftBound = 50e-6;        // 50 ppm age penalty
  static constexpr int kStepConfirm = 3;
  // Path-delay change: re-baseline the RTT minimum once every sample for this long (and at
  // least this many) failed the gate. Shorter bursts are treated as queueing and ignored.
  static constexpr int kRebaselineSamples = 5;
  static constexpr int64_t kRebaselineUs = 3'000'000;

  enum class Result { Initial, Accepted, Rejected, Stepped, Invalid };

  Result add(const SyncSample& s);
  /// Transport-detected server restart (new epoch / backwards time): drop everything now.
  void reset_for_server_restart();
  /// Connection lost: keep stats, but samples from a new connection start a fresh window.
  void clear();

  bool has_estimate() const { return has_; }
  /// A good-RTT sample disagreed with the estimate: a clock step is suspected and being
  /// confirmed (the caller should ping fast and must treat the offset as untrusted meanwhile).
  bool suspect() const { return disagree_ > 0; }
  /// Recent samples keep failing the RTT gate (path delay may have changed): ping fast.
  bool degraded() const { return reject_streak_ >= 2; }
  uint32_t rebaselines() const { return rebaselines_; }
  /// Usable for stamping observations (TIME_SYNCED).
  bool trusted() const { return has_ && disagree_ == 0; }
  /// Applied offset (server − local), µs.
  int64_t offset_us() const { return applied_; }
  int64_t to_server(int64_t local_us) const { return local_us + applied_; }
  int64_t to_local(int64_t server_us) const { return server_us - applied_; }
  int64_t min_rtt_us() const;
  int64_t last_rtt_us() const { return last_rtt_; }
  int64_t jitter_us() const;
  int64_t last_good_local_us() const { return last_good_; }
  uint32_t steps() const { return steps_; }
  uint32_t accepted() const { return accepted_; }
  uint32_t rejected() const { return rejected_; }
  uint32_t good_since_reset() const { return good_since_reset_; }
  int64_t last_server_time() const { return last_server_; }

 private:
  struct Entry {
    SyncSample s;
    bool gated = false;
  };
  int64_t estimate(int64_t now_local, int64_t* best_rtt) const;
  void rebaseline(size_t keep);

  std::array<Entry, kWindow> win_{};
  size_t n_ = 0, head_ = 0;
  bool has_ = false;
  int64_t applied_ = 0;
  int64_t last_update_local_ = 0;
  int64_t last_good_ = 0;
  int64_t last_rtt_ = 0;
  int64_t last_server_ = 0;
  uint32_t steps_ = 0, accepted_ = 0, rejected_ = 0, good_since_reset_ = 0;
  int disagree_ = 0;
  int reject_streak_ = 0;
  int64_t reject_since_ = 0;
  uint32_t rebaselines_ = 0;
  std::array<SyncSample, kStepConfirm> disagree_samples_{};
  bool pending_step_ = false;   // window was reset because of a detected step
};

}  // namespace hyperion
