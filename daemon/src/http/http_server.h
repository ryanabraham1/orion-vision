// HTTP API (docs/API.md) + embedded dashboard, on cpp-httplib.
#pragma once

#include <atomic>
#include <memory>
#include <mutex>
#include <string>
#include <thread>

namespace httplib {
class Server;
}

namespace hyperion {

class App;

class HttpServer {
 public:
  explicit HttpServer(App& app);
  ~HttpServer();
  /// Bind and start serving on a background thread. False (with err) if the port is unavailable.
  bool start(const std::string& bind, int port, std::string& err);
  void stop();
  int port() const { return port_; }
  int streaming_clients() const { return streams_.load(); }

 private:
  void routes();
  App& app_;
  std::unique_ptr<httplib::Server> svr_;
  std::thread th_;
  int port_ = 0;
  std::atomic<int> streams_{0};
  std::atomic<bool> stopping_{false};
  std::mutex rmw_;   // serialises read-modify-write config updates (concurrent PUTs)
};

}  // namespace hyperion
