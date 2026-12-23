#include "nt/nt4_client.h"

#include <unistd.h>

#include "core/log.h"
#include "core/threads.h"
#include "core/time.h"
#include "nt/msgpack.h"

namespace orion {

using nlohmann::json;

// ---- batch encoding ---------------------------------------------------------------------------
// NT4 value message: [topic/pubuid, timestamp µs, type id, value]

void NtBatch::add_raw(int h, int64_t ts, const uint8_t* p, size_t n) {
  msgpack::Writer w(buf_);
  w.array(4); w.integer(h); w.integer(ts); w.integer(int(NtType::Raw)); w.bin(p, n);
}
void NtBatch::add_double(int h, int64_t ts, double v) {
  msgpack::Writer w(buf_);
  w.array(4); w.integer(h); w.integer(ts); w.integer(int(NtType::Double)); w.f64(v);
}
void NtBatch::add_int(int h, int64_t ts, int64_t v) {
  msgpack::Writer w(buf_);
  w.array(4); w.integer(h); w.integer(ts); w.integer(int(NtType::Int)); w.integer(v);
}
void NtBatch::add_bool(int h, int64_t ts, bool v) {
  msgpack::Writer w(buf_);
  w.array(4); w.integer(h); w.integer(ts); w.integer(int(NtType::Boolean)); w.boolean(v);
}
void NtBatch::add_string(int h, int64_t ts, const std::string& v) {
  msgpack::Writer w(buf_);
  w.array(4); w.integer(h); w.integer(ts); w.integer(int(NtType::String)); w.str(v);
}
void NtBatch::add_string_array(int h, int64_t ts, const std::vector<std::string>& v) {
  msgpack::Writer w(buf_);
  w.array(4); w.integer(h); w.integer(ts); w.integer(int(NtType::StringArray));
  w.array(uint32_t(v.size()));
  for (const auto& s : v) w.str(s);
}
void NtBatch::add_int_array(int h, int64_t ts, const int64_t* v, size_t n) {
  msgpack::Writer w(buf_);
  w.array(4); w.integer(h); w.integer(ts); w.integer(int(NtType::IntArray));
  w.array(uint32_t(n));
  for (size_t i = 0; i < n; ++i) w.integer(v[i]);
}
void NtBatch::add_double_array(int h, int64_t ts, const double* v, size_t n) {
  msgpack::Writer w(buf_);
  w.array(4); w.integer(h); w.integer(ts); w.integer(int(NtType::DoubleArray));
  w.array(uint32_t(n));
  for (size_t i = 0; i < n; ++i) w.f64(v[i]);
}

// ---- client -----------------------------------------------------------------------------------

Nt4Client::Nt4Client(ClockSync& clock, std::string client_name) : clock_(clock), name_(std::move(client_name)) {}

Nt4Client::~Nt4Client() { stop(); }

void Nt4Client::set_server(const std::string& host_port) {
  if (host_port.empty()) return set_targets({}, "none");
  std::string err;
  auto t = discovery::parse_server(host_port, err);
  if (!t) {
    log::error("nt: invalid server '{}': {}", host_port, err);
    return set_targets({}, "none");
  }
  set_targets({*t}, "explicit");
}

void Nt4Client::set_targets(const std::vector<discovery::Target>& targets, const std::string& mode) {
  std::lock_guard lk(mu_);
  if (targets == targets_ && mode == mode_) return;
  targets_ = targets;
  mode_ = mode;
  cand_.clear();
  for (const auto& t : targets) cand_.push_back({t.host, t.port, "", "", 0});
  penalty_until_.assign(targets.size(), 0);
  ++server_gen_;
}

void Nt4Client::set_name(const std::string& client_name) {
  std::lock_guard lk(mu_);
  if (client_name != name_) {
    name_ = client_name;
    ++server_gen_;   // the session loop reconnects under the new identity
  }
}

void Nt4Client::start() {
  stop_ = false;
  th_ = std::thread([this] { run(); });
}

void Nt4Client::stop() {
  stop_ = true;
  if (th_.joinable()) th_.join();
  ws_.close();
}

int Nt4Client::publish(const std::string& name, const std::string& type, const json& props) {
  int id;
  {
    std::lock_guard lk(mu_);
    for (size_t i = 0; i < pubs_.size(); ++i)
      if (pubs_[i].name == name) return int(i) + 1;
    pubs_.push_back({name, type, props});
    id = int(pubs_.size());
    // Under mu_: announce_all() snapshots pubs_ and sets connected_ under the same lock, so a
    // publisher is either in that snapshot or sent here — never lost.
    if (connected_) {
      json msg = json::array({{{"method", "publish"},
                               {"params", {{"name", name}, {"pubuid", id}, {"type", type}, {"properties", props}}}}});
      ws_.send_text(msg.dump());
    }
  }
  return id;
}

void Nt4Client::subscribe(const std::vector<std::string>& topics, bool prefix, bool all, Callback cb) {
  int subuid;
  {
    std::lock_guard lk(mu_);
    subs_.push_back({topics, prefix, all, std::move(cb)});
    subuid = int(subs_.size());
    if (connected_) {
      json msg = json::array({{{"method", "subscribe"},
                               {"params", {{"topics", topics}, {"subuid", subuid},
                                           {"options", {{"prefix", prefix}, {"all", all}, {"periodic", 0.005}}}}}}});
      ws_.send_text(msg.dump());
    }
  }
}

bool Nt4Client::send(const NtBatch& b, bool server_stamps) {
  if (!connected_ || b.empty() || !(timed_ || server_stamps)) return false;
  bool ok = ws_.send(WebSocketClient::Binary, b.bytes().data(), b.bytes().size());
  std::lock_guard lk(mu_);
  if (ok) ++status_.sent_frames;
  else ++status_.dropped_frames;
  return ok;
}

NtStatus Nt4Client::status() const {
  std::lock_guard lk(mu_);
  NtStatus s = status_;
  s.connected = connected_;
  s.mode = mode_;
  s.candidates = cand_;
  return s;
}

void Nt4Client::announce_all() {
  // NT4: a client must not send values before the publish message for that pubuid. Values are
  // gated on connected_, which therefore only becomes true once the announcements are queued
  // (the WebSocket send queue preserves order).
  json msgs = json::array();
  {
    std::lock_guard lk(mu_);
    for (size_t i = 0; i < pubs_.size(); ++i)
      msgs.push_back({{"method", "publish"},
                      {"params", {{"name", pubs_[i].name}, {"pubuid", int(i) + 1}, {"type", pubs_[i].type},
                                  {"properties", pubs_[i].props}}}});
    for (size_t i = 0; i < subs_.size(); ++i)
      msgs.push_back({{"method", "subscribe"},
                      {"params", {{"topics", subs_[i].topics}, {"subuid", int(i) + 1},
                                  {"options", {{"prefix", subs_[i].prefix}, {"all", subs_[i].all}, {"periodic", 0.005}}}}}});
    if (!msgs.empty()) ws_.send_text(msgs.dump());
    connected_ = true;
  }
}

void Nt4Client::send_time_ping() {
  // [-1, 0, int type, client time µs]
  scratch_.clear();
  msgpack::Writer w(scratch_);
  w.array(4);
  w.integer(-1);
  w.integer(0);
  w.integer(int(NtType::Int));
  w.integer(mono_us());
  ws_.send(WebSocketClient::Binary, scratch_.data(), scratch_.size());
  last_ping_ = mono_us();
}

void Nt4Client::handle_text(const uint8_t* p, size_t n) {
  json j;
  try {
    j = json::parse(p, p + n);
  } catch (const std::exception& e) {
    std::lock_guard lk(mu_);
    if (status_.malformed++ < 10) log::warn("nt: malformed JSON from server: {}", e.what());
    return;
  }
  if (!j.is_array()) {
    std::lock_guard lk(mu_);
    ++status_.malformed;
    return;
  }
  for (const auto& m : j) {
    try {
      if (!m.is_object()) continue;
      const std::string method = m.value("method", "");
      const json& params = m.at("params");
      if (method == "announce") {
        int64_t id = params.at("id").get<int64_t>();
        std::lock_guard lk(mu_);
        topics_[id] = {params.at("name").get<std::string>(), params.at("type").get<std::string>()};
      } else if (method == "unannounce") {
        int64_t id = params.at("id").get<int64_t>();
        std::lock_guard lk(mu_);
        topics_.erase(id);
      }
      // "properties" messages need no action.
    } catch (const std::exception& e) {
      std::lock_guard lk(mu_);
      if (status_.malformed++ < 10) log::warn("nt: malformed control message: {}", e.what());
    }
  }
}

void Nt4Client::handle_binary(const uint8_t* p, size_t n) {
  msgpack::Reader r(p, n);
  while (!r.done() && r.ok()) {
    uint32_t len;
    int64_t id, ts, type;
    if (!r.read_array(len) || len != 4 || !r.read_int(id) || !r.read_int(ts) || !r.read_int(type)) {
      std::lock_guard lk(mu_);
      if (status_.malformed++ < 10) log::warn("nt: malformed binary frame from server");
      return;
    }
    const int64_t t_recv = mono_us();
    if (id == -1) {
      int64_t echoed;
      if (!r.read_int(echoed)) return;
      if (echoed <= 0 || echoed > t_recv) continue;
      SyncSample s{echoed, t_recv, ts};
      clock_.on_nt_sample(s);
      timed_ = true;
      continue;
    }
    std::string name, ttype;
    {
      std::lock_guard lk(mu_);
      auto it = topics_.find(id);
      if (it != topics_.end()) {
        name = it->second.first;
        ttype = it->second.second;
      }
    }
    NtValue v;
    v.type = NtType(type);
    v.server_ts = ts;
    bool ok = true;
    switch (NtType(type)) {
      case NtType::Boolean: ok = r.read_bool(v.b); break;
      case NtType::Double:
      case NtType::Float: ok = r.read_double(v.d); break;
      case NtType::Int: ok = r.read_int(v.i); break;
      case NtType::String:
      case NtType::Raw: {
        std::string_view sv;
        ok = r.read_bin(sv);
        if (ok) v.s.assign(sv);
        break;
      }
      case NtType::DoubleArray:
      case NtType::FloatArray: {
        uint32_t m;
        ok = r.read_array(m) && m <= 65536;
        for (uint32_t i = 0; ok && i < m; ++i) {
          double d;
          ok = r.read_double(d);
          v.da.push_back(d);
        }
        break;
      }
      case NtType::IntArray: {
        uint32_t m;
        ok = r.read_array(m) && m <= 65536;
        for (uint32_t i = 0; ok && i < m; ++i) {
          int64_t x;
          ok = r.read_int(x);
          v.ia.push_back(x);
        }
        break;
      }
      case NtType::StringArray: {
        uint32_t m;
        ok = r.read_array(m) && m <= 4096;
        for (uint32_t i = 0; ok && i < m; ++i) {
          std::string_view sv;
          ok = r.read_bin(sv);
          if (ok) v.sa.emplace_back(sv);
        }
        break;
      }
      default: ok = r.skip(); name.clear(); break;
    }
    if (!ok) {
      std::lock_guard lk(mu_);
      if (status_.malformed++ < 10) log::warn("nt: malformed value for topic id {}", id);
      return;
    }
    if (name.empty()) continue;
    std::vector<Callback> cbs;
    {
      std::lock_guard lk(mu_);
      for (const auto& s : subs_)
        for (const auto& t : s.topics)
          if (s.prefix ? name.rfind(t, 0) == 0 : name == t) {
            cbs.push_back(s.cb);
            break;
          }
    }
    for (auto& cb : cbs) cb(name, v);
  }
}

// `gen` is server_gen_ from when the target was chosen: a server or name set since then, also during
// the handshake, ends the session.
void Nt4Client::session(int fd, size_t cand, const std::string& host, int port, const std::string& addr, uint64_t gen) {
  std::string chosen, err;
  std::string path;
  {
    std::lock_guard lk(mu_);
    path = "/nt/" + name_;
  }
  if (!ws_.connect_fd(fd, host, port, path, {"v4.1.networktables.first.wpi.edu", "networktables.first.wpi.edu"},
                      handshake_timeout_ms, chosen, err)) {
    std::lock_guard lk(mu_);
    if (gen == server_gen_ && cand < cand_.size()) {
      cand_[cand].last_error = "WebSocket upgrade: " + err;
      penalty_until_[cand] = mono_us() + 10'000'000;
    }
    if (status_.last_error != err) log::debug("nt: upgrade {} ({}) failed: {}", host, addr, err);
    status_.last_error = err;
    return;
  }
  if (chosen != "v4.1.networktables.first.wpi.edu" && chosen != "networktables.first.wpi.edu") {
    log::warn("nt: server chose unsupported subprotocol '{}'", chosen);
    ws_.close();
    return;
  }
  {
    std::lock_guard lk(mu_);
    topics_.clear();
    status_.protocol = chosen;
    status_.last_error.clear();
    status_.connected_host = host;
    status_.connected_address = discovery::Target{addr, port}.str();
    status_.server = discovery::Target{host, port}.str();
    if (gen == server_gen_ && cand < cand_.size()) cand_[cand].last_error.clear();
    ++status_.connects;
  }
  timed_ = false;
  clock_.on_nt_connected();
  send_time_ping();
  announce_all();   // sets connected_
  log::info("nt: connected to {}:{}{} ({})", host, port, host == addr ? "" : " (" + addr + ")", chosen == "networktables.first.wpi.edu" ? "NT4.0" : "NT4.1");
  if (on_link_) on_link_(addr);
  if (on_connect_) on_connect_();
  last_ws_ping_ = mono_us();
  auto handler = [this](WebSocketClient::Op op, const uint8_t* p, size_t n) {
    if (op == WebSocketClient::Text) handle_text(p, n);
    else if (op == WebSocketClient::Binary) handle_binary(p, n);
  };
  while (!stop_) {
    if (!ws_.poll(20, handler, err)) break;
    const int64_t now = mono_us();
    if (now - last_ping_ >= clock_.nt_interval_us()) send_time_ping();
    if (now - last_ws_ping_ >= 1'000'000) {
      ws_.send(WebSocketClient::Ping, nullptr, 0);
      last_ws_ping_ = now;
    }
    if (now - ws_.last_rx_us() > rx_timeout_us) {
      err = "no data from server for " + std::to_string(rx_timeout_us / 1000) + " ms (link dead)";
      break;
    }
    std::lock_guard lk(mu_);
    if (server_gen_ != gen) {
      err = "server changed";
      break;
    }
  }
  connected_ = false;
  ws_.close();
  clock_.on_nt_disconnected();
  if (on_link_) on_link_("");
  log::warn("nt: disconnected from {}:{}: {}", host, port, err);
  std::lock_guard lk(mu_);
  status_.last_error = err;
  status_.connected_host.clear();
  status_.connected_address.clear();
  if (gen == server_gen_ && cand < cand_.size()) cand_[cand].last_error = "session ended: " + err;
}

// One connect round over every candidate at once (WPILib's client also retries its whole
// SetServerTeam list on every reconnect; connecting to all in parallel means one dead address,
// e.g. a black-holed 10.TE.AM.2 on a USB-tethered robot, never delays a live one). Host names are
// resolved on background threads and never block this loop. Returns true if a session ran.
bool Nt4Client::attempt_cycle() {
  std::vector<discovery::Target> targets;
  std::vector<int64_t> penalty;
  uint64_t gen;
  {
    std::lock_guard lk(mu_);
    gen = server_gen_;
    targets = targets_;
    penalty = penalty_until_;
  }
  auto& resolver = discovery::Resolver::instance();
  const int64_t now = mono_us();
  std::vector<std::string> resolve_err(targets.size());
  std::vector<std::vector<std::string>> addrs(targets.size());
  for (size_t i = 0; i < targets.size(); ++i) {
    auto r = resolver.lookup(targets[i].host, 0);   // never waits: a hung name just stays pending
    if (r.state == discovery::Resolver::Result::Ok) addrs[i] = r.addrs;
    else resolve_err[i] = r.error;
  }
  std::vector<ConnectAttempt> attempts;
  for (const auto& p : discovery::plan_round(targets, addrs, penalty, now))
    attempts.push_back({p.addr, p.port, int(p.cand), ""});
  int winner = -1;
  int fd = attempts.empty() ? -1 : parallel_connect(attempts, connect_timeout_ms, winner, &stop_);
  {
    std::lock_guard lk(mu_);
    if (targets != targets_) {   // changed meanwhile
      if (fd >= 0) ::close(fd);
      return false;
    }
    for (size_t i = 0; i < cand_.size(); ++i) {
      if (!resolve_err[i].empty()) {
        cand_[i].last_error = resolve_err[i];
        cand_[i].last_attempt_us = now;
      }
      if (!addrs[i].empty()) cand_[i].address = addrs[i].front();
    }
    for (const auto& a : attempts) {
      auto& c = cand_[size_t(a.tag)];
      c.last_attempt_us = now;
      if (!a.error.empty()) c.last_error = a.error + " (" + a.addr + ")";
    }
    if (fd < 0) {
      status_.last_error = attempts.empty() ? (targets.size() == 1 ? resolve_err[0] : "no candidate resolved yet")
                                            : (targets.size() == 1 ? attempts[0].error : "no candidate answered");
    }
  }
  if (fd < 0) {
    if (attempts.empty())   // nothing to connect to yet (names still resolving): don't spin
      for (int w = 0; w < 200 && !stop_; w += 20) usleep(20000);
    return false;
  }
  const auto& a = attempts[size_t(winner)];
  const size_t cand = size_t(a.tag);
  session(fd, cand, targets[cand].host, targets[cand].port, a.addr, gen);
  return true;
}

void Nt4Client::run() {
  set_thread_name("hy-nt4");
  pin_current_thread(background_cpus(available_cpus()));
  int backoff_ms = 100;
  while (!stop_) {
    bool empty;
    {
      std::lock_guard lk(mu_);
      empty = targets_.empty();
      status_.mode = mode_;
      if (!connected_ && !targets_.empty()) status_.server = targets_.front().str();
      if (targets_.empty()) status_.server.clear();
    }
    if (empty) {
      usleep(100000);
      continue;
    }
    const int64_t t0 = mono_us();
    attempt_cycle();
    if (mono_us() - t0 > 5'000'000) backoff_ms = 100;   // was a real session: retry quickly
    for (int waited = 0; waited < backoff_ms && !stop_; waited += 20) usleep(20000);
    backoff_ms = std::min(backoff_ms * 2, 1000);
  }
}

}  // namespace orion
