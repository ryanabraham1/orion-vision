#include "nt/discovery.h"

#include <arpa/inet.h>
#include <netdb.h>
#include <netinet/in.h>
#include <sys/socket.h>

#include <algorithm>
#include <cctype>
#include <condition_variable>
#include <map>
#include <mutex>
#include <thread>

#include "core/time.h"

namespace hyperion::discovery {

std::string Target::str() const {
  if (host.find(':') != std::string::npos) return "[" + host + "]:" + std::to_string(port);
  return host + ":" + std::to_string(port);
}

std::string team_to_address(int team) {
  if (team < 1 || team > 25599) return "";
  return "10." + std::to_string(team / 100) + "." + std::to_string(team % 100) + ".2";
}

std::vector<Target> team_targets(int team, int port) {
  if (team < 1 || team > 25599) return {};
  const std::string t = std::to_string(team);   // no leading zeros
  std::vector<Target> out;
  // WPILib 2026.2.2, nt::SetServerTeam (ntcore_cpp.cpp; read from the string table and the call
  // order in .deps/wpilib/linux/x86-64/shared/libntcore.so): "10.{}.{}.2", "172.22.11.2" (roboRIO
  // USB), "roboRIO-{}-FRC.local", "roboRIO-{}-FRC.lan", "roboRIO-{}-FRC.frc-field.local".
  out.push_back({team_to_address(team), port});
  out.push_back({"172.22.11.2", port});
  out.push_back({"roboRIO-" + t + "-FRC.local", port});
  out.push_back({"roboRIO-" + t + "-FRC.lan", port});
  out.push_back({"roboRIO-" + t + "-FRC.frc-field.local", port});
  // WPILib 2027.0.0-alpha-6, wpi::nt::SetServerTeam (disassembled from
  // .deps/wpilib2027/linux/x86-64/shared/libntcore.so: five entries, in this order):
  // "10.{}.{}.2" (already listed), "172.26.0.1", "172.27.0.1", "172.30.0.1", "robot.local"
  // (SystemCore; it has no roboRIO-style team host name).
  out.push_back({"172.26.0.1", port});
  out.push_back({"172.27.0.1", port});
  out.push_back({"172.30.0.1", port});
  out.push_back({"robot.local", port});
  return out;
}

std::optional<std::string> parse_ipv4(std::string_view s) {
  int parts[4];
  size_t i = 0;
  for (int k = 0; k < 4; ++k) {
    if (k > 0) {
      if (i >= s.size() || s[i] != '.') return std::nullopt;
      ++i;
    }
    size_t start = i;
    int v = 0;
    while (i < s.size() && std::isdigit(static_cast<unsigned char>(s[i])) && i - start < 3) v = v * 10 + (s[i++] - '0');
    if (i == start || i - start > 3 || v > 255) return std::nullopt;
    if (i < s.size() && std::isdigit(static_cast<unsigned char>(s[i]))) return std::nullopt;   // > 3 digits
    parts[k] = v;
  }
  if (i != s.size()) return std::nullopt;
  return std::to_string(parts[0]) + "." + std::to_string(parts[1]) + "." + std::to_string(parts[2]) + "." +
         std::to_string(parts[3]);
}

bool is_ip_literal(const std::string& host) {
  in_addr a4;
  in6_addr a6;
  return inet_pton(AF_INET, host.c_str(), &a4) == 1 || inet_pton(AF_INET6, host.c_str(), &a6) == 1;
}

std::vector<PlannedAttempt> plan_round(const std::vector<Target>& targets,
                                       const std::vector<std::vector<std::string>>& addrs,
                                       const std::vector<int64_t>& penalty_until_us, int64_t now_us) {
  auto penalised = [&](size_t i) { return i < penalty_until_us.size() && penalty_until_us[i] > now_us; };
  bool any_free = false;
  for (size_t i = 0; i < targets.size() && i < addrs.size(); ++i)
    if (!addrs[i].empty() && !penalised(i)) any_free = true;
  std::vector<PlannedAttempt> out;
  for (size_t i = 0; i < targets.size() && i < addrs.size(); ++i) {
    if (addrs[i].empty() || (penalised(i) && any_free)) continue;
    for (const auto& a : addrs[i]) out.push_back({i, a, targets[i].port});
  }
  return out;
}

static bool valid_hostname(std::string_view h, std::string& err) {
  if (h.empty()) {
    err = "empty host";
    return false;
  }
  if (h.size() > 253) {
    err = "host name longer than 253 characters";
    return false;
  }
  if (h.back() == '.') h.remove_suffix(1);   // fully qualified "robot.local."
  size_t start = 0;
  while (start <= h.size()) {
    size_t dot = h.find('.', start);
    std::string_view label = h.substr(start, dot == std::string_view::npos ? std::string_view::npos : dot - start);
    if (label.empty() || label.size() > 63) {
      err = "invalid host name '" + std::string(h) + "' (empty or over-long label)";
      return false;
    }
    if (label.front() == '-' || label.back() == '-') {
      err = "invalid host name '" + std::string(h) + "' (label starts or ends with '-')";
      return false;
    }
    for (char c : label)
      if (!(std::isalnum(static_cast<unsigned char>(c)) || c == '-' || c == '_')) {
        err = "invalid character '" + std::string(1, c) + "' in host name";
        return false;
      }
    if (dot == std::string_view::npos) break;
    start = dot + 1;
  }
  return true;
}

std::optional<Target> parse_server(std::string_view s, std::string& err) {
  while (!s.empty() && std::isspace(static_cast<unsigned char>(s.front()))) s.remove_prefix(1);
  while (!s.empty() && std::isspace(static_cast<unsigned char>(s.back()))) s.remove_suffix(1);
  if (s.empty()) {
    err = "empty server address";
    return std::nullopt;
  }
  Target t;
  std::string_view host = s, port;
  if (s.front() == '[') {   // [v6] or [v6]:port
    auto e = s.find(']');
    if (e == std::string_view::npos) {
      err = "missing ']' in IPv6 address";
      return std::nullopt;
    }
    host = s.substr(1, e - 1);
    std::string_view rest = s.substr(e + 1);
    if (!rest.empty()) {
      if (rest.front() != ':') {
        err = "expected ':port' after ']'";
        return std::nullopt;
      }
      port = rest.substr(1);
      if (port.empty()) {
        err = "empty port";
        return std::nullopt;
      }
    }
    in6_addr a6;
    std::string h(host);
    if (inet_pton(AF_INET6, h.c_str(), &a6) != 1) {
      err = "invalid IPv6 address '" + h + "'";
      return std::nullopt;
    }
    t.host = h;
  } else {
    auto c = s.find(':');
    if (c != std::string_view::npos) {
      if (s.find(':', c + 1) != std::string_view::npos) {
        err = "IPv6 addresses must be written in brackets: [addr]:port";
        return std::nullopt;
      }
      host = s.substr(0, c);
      port = s.substr(c + 1);
      if (port.empty()) {
        err = "empty port";
        return std::nullopt;
      }
    }
    bool numeric = !host.empty();
    for (char ch : host) numeric = numeric && (std::isdigit(static_cast<unsigned char>(ch)) || ch == '.');
    if (numeric) {
      auto v4 = parse_ipv4(host);
      if (!v4) {
        err = "invalid IPv4 address '" + std::string(host) + "' (expected four numbers 0-255 separated by dots)";
        return std::nullopt;
      }
      t.host = *v4;
    } else {
      if (!valid_hostname(host, err)) return std::nullopt;
      t.host = std::string(host);
    }
  }
  if (!port.empty()) {
    int p = 0;
    for (char ch : port) {
      if (!std::isdigit(static_cast<unsigned char>(ch)) || p > 65535) {
        err = "invalid port '" + std::string(port) + "'";
        return std::nullopt;
      }
      p = p * 10 + (ch - '0');
    }
    if (p < 1 || p > 65535) {
      err = "port must be in [1, 65535]";
      return std::nullopt;
    }
    t.port = p;
  }
  return t;
}

std::string format_server(const Target& t) {
  std::string h = t.host.find(':') != std::string::npos ? "[" + t.host + "]" : t.host;
  return t.port == kNtPort ? h : h + ":" + std::to_string(t.port);
}

// ---- resolver ----------------------------------------------------------------------------------

struct Resolver::State {
  struct Entry {
    Result r;               // last completed result (state Pending if none yet)
    int64_t expires_us = 0;
    bool inflight = false;
  };
  std::mutex mu;
  std::condition_variable cv;
  std::map<std::string, Entry> cache;
  Override override_fn;
};

Resolver::Resolver() : st_(std::make_shared<State>()) {}

Resolver& Resolver::instance() {
  static Resolver r;
  return r;
}

void Resolver::set_override(Override o) {
  std::lock_guard lk(st_->mu);
  st_->override_fn = std::move(o);
  st_->cache.clear();
}

void Resolver::clear_cache() {
  std::lock_guard lk(st_->mu);
  for (auto it = st_->cache.begin(); it != st_->cache.end();)
    if (it->second.inflight) ++it;   // keep the in-flight marker; its result lands later
    else it = st_->cache.erase(it);
}

static Resolver::Result system_resolve(const std::string& host) {
  Resolver::Result r;
  addrinfo hints{};
  hints.ai_family = AF_UNSPEC;
  hints.ai_socktype = SOCK_STREAM;
  addrinfo* res = nullptr;
  int g = getaddrinfo(host.c_str(), nullptr, &hints, &res);
  if (g != 0) {
    r.state = Resolver::Result::Failed;
    r.error = std::string("resolve: ") + gai_strerror(g);
    return r;
  }
  std::vector<std::string> v4, v6;
  for (addrinfo* ai = res; ai; ai = ai->ai_next) {
    char buf[INET6_ADDRSTRLEN] = {};
    if (ai->ai_family == AF_INET)
      inet_ntop(AF_INET, &reinterpret_cast<sockaddr_in*>(ai->ai_addr)->sin_addr, buf, sizeof buf);
    else if (ai->ai_family == AF_INET6)
      inet_ntop(AF_INET6, &reinterpret_cast<sockaddr_in6*>(ai->ai_addr)->sin6_addr, buf, sizeof buf);
    else
      continue;
    auto& dst = ai->ai_family == AF_INET ? v4 : v6;
    if (std::find(dst.begin(), dst.end(), buf) == dst.end()) dst.push_back(buf);
  }
  freeaddrinfo(res);
  r.addrs = v4;
  r.addrs.insert(r.addrs.end(), v6.begin(), v6.end());
  r.state = r.addrs.empty() ? Resolver::Result::Failed : Resolver::Result::Ok;
  if (r.addrs.empty()) r.error = "resolve: no addresses";
  return r;
}

Resolver::Result Resolver::lookup(const std::string& host, int wait_ms) {
  if (is_ip_literal(host)) {
    Result r;
    r.state = Result::Ok;
    r.addrs = {host};
    return r;
  }
  std::shared_ptr<State> st = st_;
  std::unique_lock lk(st->mu);
  auto& e = st->cache[host];
  const int64_t now = mono_us();
  if (!e.inflight && (e.r.state == Result::Pending || now >= e.expires_us)) {
    e.inflight = true;
    Override ov = st->override_fn;
    // Detached on purpose: getaddrinfo cannot be cancelled. The thread owns a reference to the
    // shared state, so it may safely finish after the caller (or the daemon) has moved on.
    std::thread([st, host, ov] {
      Result r;
      std::optional<Result> o;
      if (ov) o = ov(host);
      r = o ? *o : system_resolve(host);
      std::lock_guard lk2(st->mu);
      auto& en = st->cache[host];
      en.inflight = false;
      // Keep a previous success if the refresh failed transiently? No: report what the network
      // says now, a stale address would hide a moved robot. Failures are retried after 3 s.
      en.r = r;
      en.expires_us = mono_us() + (r.state == Result::Ok ? 30'000'000 : 3'000'000);
      st->cv.notify_all();
    }).detach();
  }
  if (wait_ms > 0 && e.inflight) {
    st->cv.wait_for(lk, std::chrono::milliseconds(wait_ms), [&] { return !st->cache[host].inflight; });
  }
  const State::Entry& cur = st->cache[host];
  Result r = cur.r;
  if (r.state == Result::Pending) r.error = "resolving (no answer yet)";
  return r;
}

}  // namespace hyperion::discovery
