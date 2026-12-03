// Hyperion Vision robot library — UDP time responder the coprocessor synchronises its clock
// against (docs/NT_SCHEMA.md, "Preferred time sync"). Answers each ping with the robot time at
// the moment the ping arrived. Started automatically by HyperionRobotState.
#pragma once

#include <atomic>
#include <chrono>
#include <cstdint>
#include <cstring>
#include <functional>
#include <memory>
#include <random>
#include <thread>
#include <utility>

#ifndef _WIN32
#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>
#endif

namespace hyperion {

class HyperionTimeServer {
 public:
  static constexpr int kPort = 5809;
  static constexpr int kPingBytes = 16;
  static constexpr int kPongBytes = 32;

  /// @param clockMicros robot clock in microseconds (use nt::Now, which is FPGA time on a robot)
  /// @param port UDP port; 0 picks a free one (tests)
  explicit HyperionTimeServer(std::function<int64_t()> clockMicros, int port = kPort)
      : m_clock{std::move(clockMicros)}, m_epoch{std::random_device{}()} {
#ifndef _WIN32
    m_fd = ::socket(AF_INET, SOCK_DGRAM, 0);
    if (m_fd < 0) return;
    int one = 1;
    ::setsockopt(m_fd, SOL_SOCKET, SO_REUSEADDR, &one, sizeof(one));
    // Wake up periodically so the destructor can stop the thread.
    timeval tv{0, 200000};
    ::setsockopt(m_fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
    sockaddr_in addr{};
    addr.sin_family = AF_INET;
    addr.sin_addr.s_addr = htonl(INADDR_ANY);
    addr.sin_port = htons(static_cast<uint16_t>(port));
    if (::bind(m_fd, reinterpret_cast<sockaddr*>(&addr), sizeof(addr)) != 0) {
      ::close(m_fd);
      m_fd = -1;
      return;
    }
    socklen_t len = sizeof(addr);
    ::getsockname(m_fd, reinterpret_cast<sockaddr*>(&addr), &len);
    m_port = ntohs(addr.sin_port);
    m_thread = std::thread{[this] { Run(); }};
#else
    (void)port;
#endif
  }

  ~HyperionTimeServer() {
    m_stop = true;
    if (m_thread.joinable()) m_thread.join();
#ifndef _WIN32
    if (m_fd >= 0) ::close(m_fd);
#endif
  }

  HyperionTimeServer(const HyperionTimeServer&) = delete;
  HyperionTimeServer& operator=(const HyperionTimeServer&) = delete;

  /// False if the socket could not be opened (the coprocessor then falls back to NT time sync).
  bool IsRunning() const { return m_port != 0; }
  int GetPort() const { return m_port; }
  uint32_t GetEpoch() const { return m_epoch; }
  /// Pings answered so far; non-zero confirms the coprocessor is reaching the robot.
  uint64_t GetPingCount() const { return m_pings; }

 private:
  void Run() {
#ifndef _WIN32
    uint8_t in[64];
    uint8_t out[kPongBytes];
    while (!m_stop) {
      sockaddr_in from{};
      socklen_t fromLen = sizeof(from);
      ssize_t n = ::recvfrom(m_fd, in, sizeof(in), 0, reinterpret_cast<sockaddr*>(&from), &fromLen);
      int64_t now = m_clock();
      if (n != kPingBytes || std::memcmp(in, "HYTS", 4) != 0 || in[4] != 1 || in[5] != 1) {
        continue;
      }
      std::memset(out, 0, sizeof(out));
      std::memcpy(out, "HYTS", 4);
      out[4] = 1;
      out[5] = 2;
      std::memcpy(out + 8, in + 8, 8);
      std::memcpy(out + 16, &now, 8);
      std::memcpy(out + 24, &m_epoch, 4);
      ::sendto(m_fd, out, sizeof(out), 0, reinterpret_cast<sockaddr*>(&from), fromLen);
      ++m_pings;
    }
#endif
  }

  std::function<int64_t()> m_clock;
  uint32_t m_epoch;
  int m_fd = -1;
  int m_port = 0;
  std::atomic<bool> m_stop{false};
  std::atomic<uint64_t> m_pings{0};
  std::thread m_thread;
};

}  // namespace hyperion
