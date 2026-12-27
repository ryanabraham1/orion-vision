#include "nt/clock_sync.h"

#include <arpa/inet.h>
#include <netdb.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <cstring>

#include "core/log.h"
#include "core/threads.h"
#include "core/time.h"
#include "nt/discovery.h"

namespace orion {

const char* sync_source_name(SyncSource s) {
  switch (s) {
    case SyncSource::Udp: return "udp";
    case SyncSource::Nt: return "nt";
    default: return "";
  }
}

void ClockSync::on_udp_sample(const SyncSample& s, uint32_t epoch) {
  std::lock_guard lk(mu_);
  last_udp_rx_ = s.t_recv_local;
  if (s.t_send_local >= nt_connected_at_) udp_current_ = true;
  if (have_epoch_ && epoch != udp_epoch_) {
    log::warn("time sync: robot time server epoch changed ({:08x} -> {:08x}): robot code restarted, re-acquiring",
              udp_epoch_, epoch);
    udp_.reset_for_server_restart();
  }
  udp_epoch_ = epoch;
  have_epoch_ = true;
  uint32_t steps_before = udp_.steps();
  bool had = udp_.has_estimate();
  auto r = udp_.add(s);
  if (!had && udp_.has_estimate()) udp_acquired_at_ = s.t_recv_local;
  if (udp_.steps() != steps_before && r != TimeSyncFilter::Result::Initial)
    log::warn("time sync (udp): clock step detected, offset now {} us", udp_.offset_us());
}

void ClockSync::on_nt_sample(const SyncSample& s) {
  std::lock_guard lk(mu_);
  uint32_t steps_before = nt_.steps();
  bool had = nt_.has_estimate();
  auto r = nt_.add(s);
  if (!had && nt_.has_estimate()) nt_acquired_at_ = s.t_recv_local;
  if (nt_.steps() != steps_before && r != TimeSyncFilter::Result::Initial)
    log::warn("time sync (nt): clock step detected, offset now {} us", nt_.offset_us());
}

void ClockSync::on_nt_connected() {
  std::lock_guard lk(mu_);
  nt_.clear();   // a new connection may be a new server (restart): never reuse old samples
  nt_connected_at_ = mono_us();
  udp_current_ = false;
}

void ClockSync::on_nt_disconnected() {
  std::lock_guard lk(mu_);
  nt_.clear();
}

SyncSource ClockSync::active_locked(int64_t now) const {
  if (udp_current_ && udp_.trusted() && now - last_udp_rx_ < kUdpAliveUs && now - udp_.last_good_local_us() < kStaleUs)
    return SyncSource::Udp;
  if (nt_.trusted() && now - nt_.last_good_local_us() < kStaleUs) return SyncSource::Nt;
  return SyncSource::None;
}

const TimeSyncFilter* ClockSync::filter_locked(SyncSource s) const {
  if (s == SyncSource::Udp) return &udp_;
  if (s == SyncSource::Nt) return &nt_;
  return nullptr;
}

bool ClockSync::to_server(int64_t local_us, int64_t& server_us) const {
  std::lock_guard lk(mu_);
  const TimeSyncFilter* f = filter_locked(active_locked(mono_us()));
  if (!f) {
    server_us = local_us + last_offset_;
    return false;
  }
  server_us = f->to_server(local_us);
  last_offset_ = f->offset_us();
  return true;
}

bool ClockSync::to_local(int64_t server_us, int64_t& local_us) const {
  std::lock_guard lk(mu_);
  const TimeSyncFilter* f = filter_locked(active_locked(mono_us()));
  if (!f) {
    local_us = server_us - last_offset_;
    return false;
  }
  local_us = f->to_local(server_us);
  return true;
}

ClockState ClockSync::state() const {
  std::lock_guard lk(mu_);
  const int64_t now = mono_us();
  ClockState st;
  st.source = active_locked(now);
  st.synced = st.source != SyncSource::None;
  st.udp_alive = now - last_udp_rx_ < kUdpAliveUs && last_udp_rx_ != 0;
  st.udp_epoch = udp_epoch_;
  st.steps = udp_.steps() + nt_.steps();
  const TimeSyncFilter* f = filter_locked(st.source);
  if (!f) f = udp_.has_estimate() ? &udp_ : (nt_.has_estimate() ? &nt_ : nullptr);
  if (f) {
    st.offset_us = f->offset_us();
    st.rtt_us = f->min_rtt_us();
    st.jitter_us = f->jitter_us();
    st.last_sync_age_ms = f->last_good_local_us() ? (now - f->last_good_local_us()) / 1000 : -1;
  }
  return st;
}

int64_t ClockSync::udp_interval_us() const {
  std::lock_guard lk(mu_);
  const int64_t now = mono_us();
  if (!udp_current_ || !udp_.trusted() || udp_.suspect() || udp_.degraded() || udp_.good_since_reset() < 10) return 20'000;
  if (now - udp_acquired_at_ < 5'000'000) return 250'000;
  return 1'000'000;
}

int64_t ClockSync::nt_interval_us() const {
  std::lock_guard lk(mu_);
  const int64_t now = mono_us();
  if (!nt_.trusted() || nt_.suspect() || nt_.degraded() || nt_.good_since_reset() < 10) return 20'000;
  if (now - nt_acquired_at_ < 5'000'000) return 250'000;
  return 2'000'000;
}

// ---- UDP client ------------------------------------------------------------------------------

void UdpTimeClient::start() {
  stop_ = false;
  th_ = std::thread([this] { run(); });
}

void UdpTimeClient::stop() {
  stop_ = true;
  if (th_.joinable()) th_.join();
}

void UdpTimeClient::set_hosts(const std::vector<std::string>& hosts, int port) {
  std::lock_guard lk(mu_);
  hosts_ = hosts;
  port_ = port;
}

void UdpTimeClient::set_preferred(const std::string& addr) {
  std::lock_guard lk(mu_);
  preferred_ = addr;
}

std::string UdpTimeClient::current() const {
  std::lock_guard lk(mu_);
  return current_;
}

static void put_le64(uint8_t* p, int64_t v) {
  for (int i = 0; i < 8; ++i) p[i] = uint8_t(uint64_t(v) >> (8 * i));
}
static int64_t get_le64(const uint8_t* p) {
  uint64_t v = 0;
  for (int i = 7; i >= 0; --i) v = (v << 8) | p[i];
  return int64_t(v);
}

void UdpTimeClient::run() {
  set_thread_name("hy-udptime");
  pin_current_thread(background_cpus(available_cpus()));
  // IPv4 only: the robot time server binds IPv4 (roboRIO / SystemCore addresses are IPv4).
  int fd = ::socket(AF_INET, SOCK_DGRAM | SOCK_CLOEXEC | SOCK_NONBLOCK, 0);
  if (fd < 0) {
    log::error("udp time sync: socket: {}", std::strerror(errno));
    return;
  }
  auto& resolver = discovery::Resolver::instance();
  std::string locked;                 // address that answered while NT was down
  int64_t locked_last_rx = 0;
  std::string last_target;
  int64_t next_ping = 0;
  while (!stop_) {
    std::vector<std::string> hosts;
    std::string preferred;
    int port;
    {
      std::lock_guard lk(mu_);
      hosts = hosts_;
      preferred = preferred_;
      port = port_;
    }
    if (in_addr tmp; !preferred.empty() && inet_pton(AF_INET, preferred.c_str(), &tmp) != 1)
      preferred.clear();   // NT reached over IPv6: the time server is IPv4-only, search the candidates
    const int64_t now = mono_us();
    if (!locked.empty() && now - locked_last_rx > 3'000'000) locked.clear();
    // Who to ping: the NT server's address; else the host that answered; else every candidate.
    std::vector<std::string> targets;
    if (!preferred.empty()) targets = {preferred};
    else if (!locked.empty()) targets = {locked};
    else
      for (const auto& h : hosts) {
        auto r = resolver.lookup(h, 0);   // never blocks
        for (const auto& a : r.addrs) {
          in_addr tmp;
          if (inet_pton(AF_INET, a.c_str(), &tmp) == 1 && std::find(targets.begin(), targets.end(), a) == targets.end())
            targets.push_back(a);
        }
      }
    const std::string active = !preferred.empty() ? preferred : locked;
    if (active != last_target) {
      last_target = active;
      next_ping = 0;   // new host: ping right away
      std::lock_guard lk(mu_);
      current_ = active;
    }
    if (targets.empty()) {
      usleep(100000);
      continue;
    }
    if (now >= next_ping) {
      uint8_t ping[16] = {'O', 'R', 'T', 'S', 1, 1, 0, 0};
      for (const auto& t : targets) {
        sockaddr_in sa{};
        sa.sin_family = AF_INET;
        sa.sin_port = htons(uint16_t(port));
        if (inet_pton(AF_INET, t.c_str(), &sa.sin_addr) != 1) continue;
        put_le64(ping + 8, mono_us());
        ::sendto(fd, ping, sizeof ping, MSG_DONTWAIT, reinterpret_cast<sockaddr*>(&sa), sizeof sa);
      }
      // searching (no host yet): probe every 250 ms
      next_ping = now + (active.empty() ? 250'000 : clock_.udp_interval_us());
    }
    pollfd p{fd, POLLIN, 0};
    int wait_ms = int(std::max<int64_t>(1, std::min<int64_t>(100, (next_ping - mono_us()) / 1000)));
    if (::poll(&p, 1, wait_ms) <= 0) continue;
    for (;;) {
      uint8_t buf[64];
      sockaddr_in from{};
      socklen_t fl = sizeof from;
      ssize_t n = ::recvfrom(fd, buf, sizeof buf, MSG_DONTWAIT, reinterpret_cast<sockaddr*>(&from), &fl);
      const int64_t t_recv = mono_us();
      if (n < 0) break;
      if (n != 32 || std::memcmp(buf, "ORTS", 4) != 0 || buf[4] != 1 || buf[5] != 2) continue;   // ignore junk
      char fa[INET_ADDRSTRLEN] = {};
      inet_ntop(AF_INET, &from.sin_addr, fa, sizeof fa);
      const std::string src = fa;
      if (!preferred.empty() && src != preferred) continue;   // a reply from another host: not ours
      if (preferred.empty()) {
        if (locked.empty()) {
          locked = src;
          log::info("udp time sync: robot time server answered at {}", src);
        }
        if (src != locked) continue;
        locked_last_rx = t_recv;
      }
      SyncSample s;
      s.t_send_local = get_le64(buf + 8);
      s.server_time = get_le64(buf + 16);
      s.t_recv_local = t_recv;
      uint32_t epoch = uint32_t(buf[24]) | uint32_t(buf[25]) << 8 | uint32_t(buf[26]) << 16 | uint32_t(buf[27]) << 24;
      if (s.t_send_local <= 0 || s.t_send_local > t_recv || t_recv - s.t_send_local > 5'000'000) continue;
      clock_.on_udp_sample(s, epoch);
      pongs_.fetch_add(1);
    }
  }
  ::close(fd);
}

}  // namespace orion
