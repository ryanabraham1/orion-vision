// Robot clock synchronisation: UDP time server (preferred, docs/NT_SCHEMA.md "Preferred time
// sync") with NT4 RTT pings as fallback, each through its own TimeSyncFilter.
#pragma once

#include <atomic>
#include <cstdint>
#include <mutex>
#include <string>
#include <vector>
#include <thread>

#include "nt/time_sync.h"

namespace orion {

enum class SyncSource : uint8_t { None, Udp, Nt };
const char* sync_source_name(SyncSource s);   // "udp" | "nt" | null-ish ""

struct ClockState {
  bool synced = false;
  SyncSource source = SyncSource::None;
  int64_t offset_us = 0, rtt_us = 0, jitter_us = 0;
  int64_t last_sync_age_ms = -1;
  uint32_t steps = 0;
  bool udp_alive = false;
  uint32_t udp_epoch = 0;
};

class ClockSync {
 public:
  static constexpr int64_t kStaleUs = 10'000'000;    // no good sample for 10 s => not synced
  static constexpr int64_t kUdpAliveUs = 3'000'000;  // UDP preferred while it answered < 3 s ago

  void on_udp_sample(const SyncSample& s, uint32_t epoch);
  void on_nt_sample(const SyncSample& s);
  void on_nt_connected();
  void on_nt_disconnected();

  /// local CLOCK_MONOTONIC µs -> server µs. Returns false (and server = local + last offset)
  /// when no trusted estimate exists — the observation must then go out with TIME_SYNCED clear.
  bool to_server(int64_t local_us, int64_t& server_us) const;
  bool to_local(int64_t server_us, int64_t& local_us) const;
  ClockState state() const;

  /// Ping cadence (µs) each transport should use right now.
  int64_t udp_interval_us() const;
  int64_t nt_interval_us() const;

 private:
  SyncSource active_locked(int64_t now) const;
  const TimeSyncFilter* filter_locked(SyncSource s) const;

  mutable std::mutex mu_;
  TimeSyncFilter udp_, nt_;
  uint32_t udp_epoch_ = 0;
  bool have_epoch_ = false;
  int64_t udp_acquired_at_ = 0, nt_acquired_at_ = 0;
  int64_t last_udp_rx_ = 0;
  int64_t nt_connected_at_ = 0;
  /// The UDP estimate is of the server connected now: a ping sent since then was answered.
  bool udp_current_ = true;
  mutable int64_t last_offset_ = 0;
};

/// UDP time-server client thread (port 5809 on the NT server host).
class UdpTimeClient {
 public:
  explicit UdpTimeClient(ClockSync& clock) : clock_(clock) {}
  ~UdpTimeClient() { stop(); }
  void start();
  void stop();
  /// Single host to ping. Thread-safe; "" disables.
  void set_host(const std::string& host, int port = 5809) { set_hosts(host.empty() ? std::vector<std::string>{} : std::vector<std::string>{host}, port); }
  /// Candidate hosts (the NT candidates). While no NT session is up, all of them are pinged and
  /// the first that answers is used until it stays silent for 3 s.
  void set_hosts(const std::vector<std::string>& hosts, int port = 5809);
  /// Numeric address of the host the NT session is connected to; "" when NT is down. While set,
  /// only this host is pinged, so time sync always follows the NT server.
  void set_preferred(const std::string& addr);
  uint64_t pongs() const { return pongs_.load(); }
  /// Numeric address currently used for sync ("" if none answers).
  std::string current() const;

 private:
  void run();
  ClockSync& clock_;
  std::thread th_;
  std::atomic<bool> stop_{false};
  mutable std::mutex mu_;
  std::vector<std::string> hosts_;
  std::string preferred_;
  std::string current_;
  int port_ = 5809;
  std::atomic<uint64_t> pongs_{0};
};

}  // namespace orion
