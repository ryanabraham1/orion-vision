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
#include "nt/discovery.h"
#include "nt/websocket.h"

namespace orion {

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
  std::vector<std::string> sa;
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
  void add_string_array(int handle, int64_t ts, const std::vector<std::string>& v);
  const std::vector<uint8_t>& bytes() const { return buf_; }

 private:
  std::vector<uint8_t> buf_;
};

/// Per-candidate discovery state (status API).
struct NtCandidate {
  std::string host;
  int port = 0;
  std::string address;           // last resolved numeric address ("" unresolved)
  std::string last_error;        // why the last attempt failed ("" = none / connected)
  int64_t last_attempt_us = 0;   // mono time of the last attempt, 0 = never
};

struct NtStatus {
  bool connected = false;
  std::string server;            // host:port currently targeted (connected or first candidate)
  std::string mode;              // "team" | "explicit" | "none"
  std::vector<NtCandidate> candidates;
  std::string connected_host;    // candidate host of the current session ("" when disconnected)
  std::string connected_address; // numeric address:port of the current session
  std::string protocol;          // negotiated subprotocol
  std::string last_error;
  uint64_t connects = 0, malformed = 0, sent_frames = 0, dropped_frames = 0;
};

class Nt4Client {
 public:
  using Callback = std::function<void(const std::string& topic, const NtValue& v)>;

  Nt4Client(ClockSync& clock, std::string client_name);
  ~Nt4Client();

  /// Single explicit server ("10.TE.AM.2", "robot.local", "host:port", "[v6]:port"). "" = idle.
  void set_server(const std::string& host_port);
  /// Candidate servers, all tried at once on every (re)connect attempt; the first that answers
  /// wins and is kept until the session fails. `mode` is reported in the status ("team" ...).
  void set_targets(const std::vector<discovery::Target>& targets, const std::string& mode);
  /// Changes the client identity (`/nt/<name>`); reconnects if it differs.
  void set_name(const std::string& client_name);
  void start();
  void stop();

  /// Declare a publisher; safe before/after connecting (re-announced on reconnect).
  int publish(const std::string& name, const std::string& type, const nlohmann::json& props = nlohmann::json::object());
  /// Subscribe to exact names or prefixes (prefix=true). Callback runs on the I/O thread.
  void subscribe(const std::vector<std::string>& topics, bool prefix, bool all, Callback cb);
  /// Send a batch now. Values for publishers not yet acknowledged are still sent (NT4 allows
  /// values right after the publish message). Returns false if not connected, or if the server has
  /// not answered a time ping of this connection yet: a server drops values older than a topic's
  /// newest, so one stamped with a clock that is ahead (the robot restarted, or the coprocessor has
  /// been up longer) would silence the topic until the server's clock gets there. `server_stamps`:
  /// every timestamp in the batch is 0, which needs no clock.
  bool send(const NtBatch& b, bool server_stamps = false);
  bool connected() const { return connected_.load(); }
  NtStatus status() const;
  /// Called (I/O thread) right after each (re)connect, after publishes are re-announced.
  void on_connect(std::function<void()> f) { on_connect_ = std::move(f); }
  /// Called (I/O thread) with the numeric address of the server on connect, "" on disconnect.
  void on_link(std::function<void(const std::string& addr)> f) { on_link_ = std::move(f); }
  /// Per-attempt TCP connect timeout (all candidates are attempted in parallel).
  int connect_timeout_ms = 500;
  /// WebSocket upgrade timeout once TCP is connected.
  int handshake_timeout_ms = 1500;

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
  void session(int fd, size_t cand, const std::string& host, int port, const std::string& addr, uint64_t gen);
  bool attempt_cycle();   // one parallel connect round; true if a session ran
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
  std::atomic<bool> timed_{false};   // the server answered a time ping of this connection
  mutable std::mutex mu_;   // pubs_, subs_, status_, server_
  std::vector<discovery::Target> targets_;
  std::string mode_ = "none";
  std::vector<NtCandidate> cand_;
  std::vector<int64_t> penalty_until_;   // handshake failures: skip while others remain
  uint64_t server_gen_ = 0;
  std::vector<Pub> pubs_;
  std::vector<Sub> subs_;
  NtStatus status_;
  std::map<int64_t, std::pair<std::string, std::string>> topics_;   // server topic id -> (name, type)
  std::function<void()> on_connect_;
  std::function<void(const std::string&)> on_link_;
  int64_t last_ping_ = 0, last_ws_ping_ = 0;
  std::vector<uint8_t> scratch_;
};

}  // namespace orion
