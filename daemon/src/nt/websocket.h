// Minimal RFC 6455 WebSocket client for NT4 (ws:// only). Non-blocking socket: sends from any
// thread go straight to the kernel when possible (lowest latency), and anything the kernel does
// not take is queued and flushed by the I/O thread. Reads happen only on the I/O thread.
#pragma once

#include <cstdint>
#include <atomic>
#include <functional>
#include <mutex>
#include <string>
#include <vector>

namespace hyperion {

std::string sha1_base64(const std::string& s);
std::string base64_encode(const uint8_t* p, size_t n);

/// One TCP connect attempt of parallel_connect().
struct ConnectAttempt {
  std::string addr;     // numeric IPv4 / IPv6 address
  int port = 0;
  int tag = 0;          // caller's index (candidate); lower wins ties
  std::string error;    // set when this attempt failed
};

/// Starts non-blocking connects to every attempt at once and returns the fd of the first that
/// completes (ties: lowest tag), closing the others; -1 if none succeeds within `timeout_ms`.
/// A black-holed address therefore never delays a reachable one. `winner` = index into `a`.
int parallel_connect(std::vector<ConnectAttempt>& a, int timeout_ms, int& winner, const std::atomic<bool>* stop = nullptr);

class WebSocketClient {
 public:
  enum Op : uint8_t { Cont = 0, Text = 1, Binary = 2, Close = 8, Ping = 9, Pong = 10 };
  using Handler = std::function<void(Op op, const uint8_t* data, size_t n)>;

  ~WebSocketClient() { close(); }

  /// Resolve + TCP connect + HTTP upgrade. `protocols` in preference order; the server's choice
  /// is returned in `chosen`. Times out after `timeout_ms`.
  bool connect(const std::string& host, int port, const std::string& path, const std::vector<std::string>& protocols,
               int timeout_ms, std::string& chosen, std::string& err);
  /// HTTP upgrade on an already connected socket (takes ownership of `fd`). `host` is used for
  /// the Host header.
  bool connect_fd(int fd, const std::string& host, int port, const std::string& path,
                  const std::vector<std::string>& protocols, int timeout_ms, std::string& chosen, std::string& err);
  void close();
  bool is_open() const { return fd_ >= 0 && !broken_; }

  /// Thread-safe. Returns false if the connection is broken or the queue overflowed.
  bool send(Op op, const uint8_t* data, size_t n);
  bool send_text(const std::string& s) { return send(Text, reinterpret_cast<const uint8_t*>(s.data()), s.size()); }

  /// I/O thread: wait up to timeout for data / writability, dispatch complete messages to `h`.
  /// Returns false when the connection is closed or failed (err set).
  bool poll(int timeout_ms, const Handler& h, std::string& err);

  int64_t last_rx_us() const { return last_rx_us_; }
  size_t queued_bytes();
  static constexpr size_t kMaxMessage = 8u << 20;   // reject larger server messages
  static constexpr size_t kMaxQueue = 4u << 20;     // drop connection rather than buffer more

 private:
  bool flush_locked();
  bool parse(const Handler& h, std::string& err);

  int fd_ = -1;
  bool broken_ = false;
  std::mutex mu_;                 // guards out_ / fd writes
  std::vector<uint8_t> out_;
  std::vector<uint8_t> in_;
  std::vector<uint8_t> msg_;      // reassembled fragmented message
  Op msg_op_ = Text;
  bool in_fragment_ = false;
  int64_t last_rx_us_ = 0;
  uint32_t mask_state_ = 0x9e3779b9;
};

}  // namespace hyperion
