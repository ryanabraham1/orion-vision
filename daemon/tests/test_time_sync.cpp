#include "doctest.h"

#include <random>

#include "core/time.h"
#include "nt/clock_sync.h"
#include "nt/time_sync.h"

using namespace hyperion;

namespace {
// Simulated exchange: server clock = local + offset; one-way delays d1 (to server), d2 (back).
SyncSample sample(int64_t t_local, int64_t offset, int64_t d1, int64_t d2) {
  SyncSample s;
  s.t_send_local = t_local;
  s.server_time = t_local + d1 + offset;
  s.t_recv_local = t_local + d1 + d2;
  return s;
}
}  // namespace

TEST_CASE("time sync: min-RTT sample wins, RTT gate rejects slow samples") {
  TimeSyncFilter f;
  const int64_t off = 1'234'567'890;
  int64_t t = 1'000'000;
  CHECK(f.add(sample(t, off, 300, 300)) == TimeSyncFilter::Result::Initial);
  CHECK(f.offset_us() == off);
  // Asymmetric slow samples (a 2.5 s queueing burst on the way back) must not move the estimate.
  for (int i = 0; i < 10; ++i) {
    t += 250'000;
    f.add(sample(t, off, 300, 9000));
  }
  CHECK(std::llabs(f.offset_us() - off) <= 5);
  CHECK(f.rejected() == 10);
  CHECK(f.rebaselines() == 0);
  CHECK(f.min_rtt_us() == 600);
  CHECK(f.trusted());
}

TEST_CASE("time sync: a persistent path-delay increase re-baselines instead of rejecting forever") {
  TimeSyncFilter f;
  const int64_t off = -987'654'321;
  int64_t t = 5'000'000;
  for (int i = 0; i < 30; ++i, t += 100'000) f.add(sample(t, off, 100, 100));
  REQUIRE(f.trusted());
  // Radio congestion: +50 ms each way from now on. Rejected at first (could be queueing)...
  int rejected_first = 0;
  for (int i = 0; i < 10; ++i, t += 250'000)   // 2.5 s: still looks like queueing
    rejected_first += f.add(sample(t, off, 50'100, 50'100)) == TimeSyncFilter::Result::Rejected;
  CHECK(rejected_first == 10);
  CHECK(f.degraded());
  // ...then re-based after 3 s: samples are accepted again and the (symmetric) offset is unchanged.
  int accepted = 0;
  for (int i = 0; i < 30; ++i, t += 250'000) {
    auto r = f.add(sample(t, off, 50'100, 50'100));
    accepted += r == TimeSyncFilter::Result::Accepted;
  }
  CHECK(f.rebaselines() == 1);
  CHECK(accepted >= 25);
  CHECK(!f.degraded());
  CHECK(f.trusted());
  CHECK(std::llabs(f.offset_us() - off) <= 5);
  CHECK(f.last_good_local_us() > t - 400'000);
  // Back to the fast path: the low-RTT samples win again immediately (no re-baseline needed).
  for (int i = 0; i < 5; ++i, t += 100'000) f.add(sample(t, off, 100, 100));
  CHECK(f.min_rtt_us() == 200);
  CHECK(std::llabs(f.offset_us() - off) <= 5);
}

TEST_CASE("time sync: jitter is averaged out by min-RTT selection") {
  TimeSyncFilter f;
  std::mt19937 rng(42);
  std::exponential_distribution<double> q(1.0 / 800.0);   // queueing delay
  const int64_t off = -5'000'000;
  int64_t t = 1'000'000;
  for (int i = 0; i < 200; ++i) {
    t += 250'000;
    f.add(sample(t, off, 200 + int64_t(q(rng)), 200 + int64_t(q(rng))));
  }
  CHECK(std::llabs(f.offset_us() - off) < 300);   // ±(d1-d2)/2 of the best sample in the window
}

TEST_CASE("time sync: small drift is slewed, not stepped") {
  TimeSyncFilter f;
  int64_t t = 1'000'000, off = 0;
  f.add(sample(t, off, 300, 300));
  for (int i = 0; i < 100; ++i) {
    t += 1'000'000;
    off += 20;   // 20 ppm drift
    f.add(sample(t, off, 300, 300));
  }
  CHECK(f.steps() == 0);
  CHECK(std::llabs(f.offset_us() - off) < 200);
}

TEST_CASE("time sync: a server clock step is confirmed and stepped, then trusted again") {
  TimeSyncFilter f;
  int64_t t = 1'000'000;
  const int64_t off1 = 10'000'000;
  for (int i = 0; i < 10; ++i) f.add(sample(t += 250'000, off1, 300, 300));
  REQUIRE(f.trusted());
  const int64_t off2 = off1 + 50'000;   // +50 ms jump forward
  f.add(sample(t += 20'000, off2, 300, 300));
  CHECK(f.suspect());       // untrusted until confirmed
  CHECK_FALSE(f.trusted());
  for (int i = 0; i < 4; ++i) f.add(sample(t += 20'000, off2, 300, 300));
  CHECK(f.trusted());
  CHECK(f.steps() >= 1);
  CHECK(std::llabs(f.offset_us() - off2) < 10);
}

TEST_CASE("time sync: server time going backwards (robot restart) resets immediately") {
  TimeSyncFilter f;
  int64_t t = 50'000'000;
  for (int i = 0; i < 10; ++i) f.add(sample(t += 250'000, 3'600'000'000, 300, 300));
  // Robot restarted: FPGA time ~0.
  const int64_t off2 = -t + 1000;   // server time ≈ 1 ms
  f.add(sample(t += 20'000, off2, 300, 300));
  CHECK(std::llabs(f.offset_us() - off2) < 10);
  CHECK(f.steps() >= 1);
  CHECK(f.trusted());
}

TEST_CASE("clock sync: UDP preferred, NT fallback, epoch change counts a step") {
  ClockSync c;
  const int64_t now = mono_us();
  // NT only
  for (int i = 0; i < 5; ++i) c.on_nt_sample(sample(now - 100'000 + i * 1000, 1'000'000, 2000, 2000));
  ClockState s = c.state();
  CHECK(s.synced);
  CHECK(s.source == SyncSource::Nt);
  // UDP arrives (smaller RTT, slightly different estimate) -> preferred.
  for (int i = 0; i < 12; ++i) c.on_udp_sample(sample(now - 50'000 + i * 1000, 1'000'100, 150, 150), 777);
  s = c.state();
  CHECK(s.source == SyncSource::Udp);
  CHECK(s.udp_alive);
  int64_t server;
  CHECK(c.to_server(now, server));
  CHECK(std::llabs(server - (now + 1'000'100)) < 20);
  uint32_t steps0 = s.steps;
  // Robot code restarted: new epoch, clock restarted near zero.
  c.on_udp_sample(sample(mono_us(), -mono_us() + 500, 150, 150), 778);
  s = c.state();
  CHECK(s.steps > steps0);
  CHECK(c.udp_interval_us() == 20'000);   // re-acquiring fast
  for (int i = 0; i < 12; ++i) c.on_udp_sample(sample(mono_us(), -mono_us() + 500 + 0, 150, 150), 778);
  CHECK(c.to_server(mono_us(), server));
  CHECK(server < 10'000'000);   // never the stale pre-restart offset
}

TEST_CASE("clock sync: no samples -> not synced, TIME_SYNCED must stay clear") {
  ClockSync c;
  int64_t server;
  CHECK_FALSE(c.to_server(mono_us(), server));
  CHECK_FALSE(c.state().synced);
  CHECK(c.state().source == SyncSource::None);
}
