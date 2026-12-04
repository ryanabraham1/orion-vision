#include "nt/clock_sync.h"

#include <arpa/inet.h>
#include <netdb.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cstring>

#include "core/log.h"
#include "core/threads.h"
#include "core/time.h"

namespace hyperion {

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
}

void ClockSync::on_nt_disconnected() {
  std::lock_guard lk(mu_);
  nt_.clear();
}

SyncSource ClockSync::active_locked(int64_t now) const {
  if (udp_.trusted() && now - last_udp_rx_ < kUdpAliveUs && now - udp_.last_good_local_us() < kStaleUs)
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
  if (!udp_.trusted() || udp_.suspect() || udp_.degraded() || udp_.good_since_reset() < 10) return 20'000;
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

void UdpTimeClient::set_host(const std::string& host, int port) {
  std::lock_guard lk(mu_);
  if (host != host_ || port != port_) {
    host_ = host;
    port_ = port;
    ++host_gen_;
  }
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
  int fd = -1;
  uint64_t gen = UINT64_MAX;
  sockaddr_storage addr{};
  socklen_t addrlen = 0;
  int64_t next_ping = 0, next_resolve = 0;
  while (!stop_) {
    std::string host;
    int port;
    uint64_t g;
    {
      std::lock_guard lk(mu_);
      host = host_;
      port = port_;
      g = host_gen_;
    }
    const int64_t now = mono_us();
    if (host.empty()) {
      if (fd >= 0) ::close(fd);
      fd = -1;
      usleep(100000);
      continue;
    }
    if (g != gen || (fd < 0 && now >= next_resolve)) {
      if (fd >= 0) ::close(fd);
      fd = -1;
      gen = g;
      addrinfo hints{};
      hints.ai_family = AF_INET;
      hints.ai_socktype = SOCK_DGRAM;
      addrinfo* res = nullptr;
      if (getaddrinfo(host.c_str(), std::to_string(port).c_str(), &hints, &res) == 0 && res) {
        std::memcpy(&addr, res->ai_addr, res->ai_addrlen);
        addrlen = socklen_t(res->ai_addrlen);
        fd = ::socket(AF_INET, SOCK_DGRAM | SOCK_CLOEXEC | SOCK_NONBLOCK, 0);
        freeaddrinfo(res);
      } else {
        next_resolve = now + 2'000'000;
        usleep(200000);
        continue;
      }
    }
    if (fd < 0) {
      usleep(100000);
      continue;
    }
    if (now >= next_ping) {
      uint8_t ping[16] = {'H', 'Y', 'T', 'S', 1, 1, 0, 0};
      put_le64(ping + 8, mono_us());
      ::sendto(fd, ping, sizeof ping, MSG_DONTWAIT, reinterpret_cast<sockaddr*>(&addr), addrlen);
      next_ping = now + clock_.udp_interval_us();
    }
    pollfd p{fd, POLLIN, 0};
    int wait_ms = int(std::max<int64_t>(1, std::min<int64_t>(100, (next_ping - mono_us()) / 1000)));
    if (::poll(&p, 1, wait_ms) <= 0) continue;
    for (;;) {
      uint8_t buf[64];
      ssize_t n = ::recv(fd, buf, sizeof buf, MSG_DONTWAIT);
      const int64_t t_recv = mono_us();
      if (n < 0) break;
      if (n != 32 || std::memcmp(buf, "HYTS", 4) != 0 || buf[4] != 1 || buf[5] != 2) continue;   // ignore junk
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
  if (fd >= 0) ::close(fd);
}

}  // namespace hyperion
