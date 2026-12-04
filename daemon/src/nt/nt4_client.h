// NT4.1 client (WebSocket + JSON control + MessagePack values), falling back to NT4.0.
// Reconnects forever. Publishing is thread-safe and sends immediately (no batching delay).
#pragma once

#include <atomic>
#include <cstdint>
#include <functional>
#include <map>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "json.hpp"
#include "nt/clock_sync.h"
#include "nt/websocket.h"

namespace hyperion {

enum class NtType : uint8_t {
  Boolean = 0, Double = 1, Int = 2, Float = 3, String = 4, Raw = 5,
  BooleanArray = 16, DoubleArray = 17, IntArray = 18, FloatArray = 19, StringArray = 20,
};

struct NtValue {
  NtType type = NtType::Raw;
  int64_t server_ts = 0;
  bool b = false;
  double d = 0;
  int64_t i = 0;
  std::string s;                 // string / raw
  std::vector<double> da;
  std::vector<int64_t> ia;
};

/// Several values sent in one WebSocket frame (one syscall). Reuse across frames.
class NtBatch {
 public:
  void clear() { buf_.clear(); }
  bool empty() const { return buf_.empty(); }
  void add_raw(int handle, int64_t ts, const uint8_t* p, size_t n);
  void add_double(int handle, int64_t ts, double v);
  void add_int(int handle, int64_t ts, int64_t v);
  void add_bool(int handle, int64_t ts, bool v);
  void add_string(int handle, int64_t ts, const std::string& v);
  void add_int_array(int handle, int64_t ts, const int64_t* v, size_t n);
  void add_double_array(int handle, int64_t ts, const double* v, size_t n);
  const std::vector<uint8_t>& bytes() const { return buf_; }

 private:
  std::vector<uint8_t> buf_;
};

struct NtStatus {
  bool connected = false;
  std::string server;            // host:port currently targeted
  std::string protocol;          // negotiated subprotocol
  std::string last_error;
  uint64_t connects = 0, malformed = 0, sent_frames = 0, dropped_frames = 0;
};

class Nt4Client {
 public:
  using Callback = std::function<void(const std::string& topic, const NtValue& v)>;

  Nt4Client(ClockSync& clock, std::string client_name);
  ~Nt4Client();

  /// Server host ("10.TE.AM.2", "robot.local", "127.0.0.1", "host:port"). "" = idle.
  void set_server(const std::string& host_port);
  /// Changes the client identity (`/nt/<name>`); reconnects if it differs.
  void set_name(const std::string& client_name);
  void start();
  void stop();

  /// Declare a publisher; safe before/after connecting (re-announced on reconnect).
  int publish(const std::string& name, const std::string& type, const nlohmann::json& props = nlohmann::json::object());
  /// Subscribe to exact names or prefixes (prefix=true). Callback runs on the I/O thread.
  void subscribe(const std::vector<std::string>& topics, bool prefix, bool all, Callback cb);
  /// Send a batch now. Values for publishers not yet acknowledged are still sent (NT4 allows
  /// values right after the publish message). Returns false if not connected.
  bool send(const NtBatch& b);
  bool connected() const { return connected_.load(); }
  NtStatus status() const;
  /// Called (I/O thread) right after each (re)connect, after publishes are re-announced.
  void on_connect(std::function<void()> f) { on_connect_ = std::move(f); }

  /// Testing hook: max time with no bytes received before declaring the link dead.
  int64_t rx_timeout_us = 3'000'000;

 private:
  struct Pub {
    std::string name, type;
    nlohmann::json props;
  };
  struct Sub {
    std::vector<std::string> topics;
    bool prefix, all;
    Callback cb;
  };
  void run();
  void session(const std::string& host, int port);
  void handle_text(const uint8_t* p, size_t n);
  void handle_binary(const uint8_t* p, size_t n);
  void send_time_ping();
  void announce_all();

  ClockSync& clock_;
  std::string name_;
  WebSocketClient ws_;
  std::thread th_;
  std::atomic<bool> stop_{false};
  std::atomic<bool> connected_{false};
  mutable std::mutex mu_;   // pubs_, subs_, status_, server_
  std::string server_;
  uint64_t server_gen_ = 0;
  std::vector<Pub> pubs_;
  std::vector<Sub> subs_;
  NtStatus status_;
  std::map<int64_t, std::pair<std::string, std::string>> topics_;   // server topic id -> (name, type)
  std::function<void()> on_connect_;
  int64_t last_ping_ = 0, last_ws_ping_ = 0;
  std::vector<uint8_t> scratch_;
};

}  // namespace hyperion
