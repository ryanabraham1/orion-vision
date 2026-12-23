#include "doctest.h"

#include <arpa/inet.h>
#include <netinet/in.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <atomic>
#include <chrono>
#include <thread>

#include "core/time.h"
#include "nt/clock_sync.h"
#include "nt/discovery.h"
#include "nt/msgpack.h"
#include "nt/nt4_client.h"
#include "nt/orion_nt.h"
#include "nt/websocket.h"

using namespace orion;
using namespace orion::discovery;

TEST_CASE("discovery: team number -> 10.TE.AM.2") {
  CHECK(team_to_address(5) == "10.0.5.2");
  CHECK(team_to_address(254) == "10.2.54.2");
  CHECK(team_to_address(3256) == "10.32.56.2");
  CHECK(team_to_address(12345) == "10.123.45.2");
  CHECK(team_to_address(1) == "10.0.1.2");
  CHECK(team_to_address(25599) == "10.255.99.2");
  CHECK(team_to_address(0) == "");
  CHECK(team_to_address(25600) == "");
  CHECK(team_to_address(-3) == "");
}

TEST_CASE("discovery: team candidate list = WPILib 2026 list + 2027-only entries, in order") {
  auto t = team_targets(254);
  std::vector<std::string> hosts;
  for (const auto& x : t) {
    CHECK(x.port == 5810);
    hosts.push_back(x.host);
  }
  CHECK(hosts == std::vector<std::string>{"10.2.54.2", "172.22.11.2", "roboRIO-254-FRC.local", "roboRIO-254-FRC.lan",
                                          "roboRIO-254-FRC.frc-field.local", "172.26.0.1", "172.27.0.1", "172.30.0.1",
                                          "robot.local"});
  CHECK(team_targets(5)[2].host == "roboRIO-5-FRC.local");   // no zero padding in host names
  CHECK(team_targets(0).empty());
  CHECK(team_targets(25600).empty());
  CHECK(team_targets(254, 5811)[0].port == 5811);
}

TEST_CASE("discovery: strict IPv4 parsing, leading zeros are decimal") {
  CHECK(parse_ipv4("10.02.54.2") == std::optional<std::string>("10.2.54.2"));
  CHECK(parse_ipv4("010.000.005.002") == std::optional<std::string>("10.0.5.2"));   // not octal 8.0.5.2
  CHECK(parse_ipv4("0.0.0.0") == std::optional<std::string>("0.0.0.0"));
  CHECK(parse_ipv4("255.255.255.255") == std::optional<std::string>("255.255.255.255"));
  CHECK_FALSE(parse_ipv4("256.1.1.1"));
  CHECK_FALSE(parse_ipv4("1.2.3"));
  CHECK_FALSE(parse_ipv4("1.2.3.4.5"));
  CHECK_FALSE(parse_ipv4("1..3.4"));
  CHECK_FALSE(parse_ipv4("0010.1.1.1"));   // > 3 digits
  CHECK_FALSE(parse_ipv4("1.2.3.4 "));
  CHECK_FALSE(parse_ipv4("1.2.3.-4"));
  CHECK_FALSE(parse_ipv4(""));
}

TEST_CASE("discovery: NT server setting parsing and normalisation") {
  std::string err;
  auto ok = [&](const char* s) {
    err.clear();
    auto t = parse_server(s, err);
    INFO(s << " -> " << err);
    REQUIRE(t);
    return *t;
  };
  auto bad = [&](const char* s) {
    err.clear();
    auto t = parse_server(s, err);
    INFO(s);
    CHECK_FALSE(t);
    CHECK_FALSE(err.empty());
    return err;
  };
  CHECK(ok("10.02.54.2") == Target{"10.2.54.2", 5810});
  CHECK(ok(" 10.2.54.2:5811 ") == Target{"10.2.54.2", 5811});
  CHECK(ok("roboRIO-254-FRC.local") == Target{"roboRIO-254-FRC.local", 5810});
  CHECK(ok("robot.local.") == Target{"robot.local.", 5810});
  CHECK(ok("localhost:1") == Target{"localhost", 1});
  CHECK(ok("[::1]") == Target{"::1", 5810});
  CHECK(ok("[fe80::1]:65535") == Target{"fe80::1", 65535});
  CHECK(format_server(ok("010.002.054.002:5810")) == "10.2.54.2");
  CHECK(format_server(ok("[::1]:5811")) == "[::1]:5811");
  CHECK(format_server(ok("host:5811")) == "host:5811");
  CHECK(Target{"::1", 5810}.str() == "[::1]:5810");

  CHECK(bad("10.2.54").find("IPv4") != std::string::npos);
  CHECK(bad("10.2.54.256").find("IPv4") != std::string::npos);
  CHECK(bad("1.2.3.4:0").find("port") != std::string::npos);
  CHECK(bad("1.2.3.4:65536").find("port") != std::string::npos);
  CHECK(bad("1.2.3.4:99999999999").find("port") != std::string::npos);
  CHECK(bad("1.2.3.4:").find("port") != std::string::npos);
  CHECK(bad("host:12a").find("port") != std::string::npos);
  CHECK(bad("::1").find("brackets") != std::string::npos);
  CHECK(bad("[::1").find("]") != std::string::npos);
  CHECK(bad("[nope]").find("IPv6") != std::string::npos);
  CHECK(bad("[::1]x").find("port") != std::string::npos);
  bad("-robot.local");
  bad("robot-.local");
  bad("robot..local");
  bad("robot local");
  bad("http://robot.local");
  bad("robot/local");
  bad("");
  bad("   ");
  bad(std::string(64, 'a').c_str());   // label > 63
}

TEST_CASE("discovery: every reconnect round tries all resolved candidates; penalised ones go last") {
  std::vector<Target> t = {{"10.0.5.2", 5810}, {"172.22.11.2", 5810}, {"roboRIO-5-FRC.local", 5810}, {"robot.local", 5811}};
  std::vector<std::vector<std::string>> addrs = {{"10.0.5.2"}, {"172.22.11.2"}, {}, {"192.168.1.9", "fd00::9"}};
  auto cands = [](const std::vector<PlannedAttempt>& p) {
    std::vector<size_t> c;
    for (const auto& a : p) c.push_back(a.cand);
    return c;
  };
  // Round 1: everything resolved is attempted, unresolved (pending mDNS) is skipped, all addresses
  // of a multi-homed name are attempted, with their own port.
  auto r = plan_round(t, addrs, {0, 0, 0, 0}, 1000);
  CHECK(cands(r) == std::vector<size_t>{0, 1, 3, 3});
  CHECK(r[3].addr == "fd00::9");
  CHECK(r[3].port == 5811);
  // The name resolves later: it joins the next round.
  addrs[2] = {"10.0.5.2"};
  CHECK(cands(plan_round(t, addrs, {0, 0, 0, 0}, 2000)) == std::vector<size_t>{0, 1, 2, 3, 3});
  // Candidate 1 answered TCP but failed the WebSocket upgrade (not an NT server): left out while
  // its penalty runs and others exist, back once it expires.
  CHECK(cands(plan_round(t, addrs, {0, 5000, 0, 0}, 3000)) == std::vector<size_t>{0, 2, 3, 3});
  CHECK(cands(plan_round(t, addrs, {0, 5000, 0, 0}, 6000)) == std::vector<size_t>{0, 1, 2, 3, 3});
  // All penalised: still try them all rather than nothing.
  CHECK(cands(plan_round(t, addrs, {9000, 9000, 9000, 9000}, 7000)) == std::vector<size_t>{0, 1, 2, 3, 3});
  // Nothing resolved: nothing to do.
  CHECK(plan_round(t, {{}, {}, {}, {}}, {}, 0).empty());
}

TEST_CASE("discovery: resolver never blocks the caller and caches results") {
  static std::atomic<bool> release{false};
  static std::atomic<int> calls{0};
  release = false;
  calls = 0;
  Resolver r;
  r.set_override([](const std::string& h) -> std::optional<Resolver::Result> {
    ++calls;
    Resolver::Result res;
    if (h == "hang.local") {
      while (!release) std::this_thread::sleep_for(std::chrono::milliseconds(5));
      res.state = Resolver::Result::Failed;
      res.error = "resolve: released";
      return res;
    }
    if (h == "bad.local") {
      res.state = Resolver::Result::Failed;
      res.error = "resolve: no such name";
      return res;
    }
    res.state = Resolver::Result::Ok;
    res.addrs = {"10.9.9.9"};
    return res;
  });
  int64_t t0 = mono_us();
  auto a = r.lookup("hang.local", 0);
  CHECK(a.state == Resolver::Result::Pending);
  CHECK_FALSE(a.error.empty());
  a = r.lookup("hang.local", 100);   // bounded wait
  CHECK(a.state == Resolver::Result::Pending);
  CHECK(mono_us() - t0 < 600'000);
  CHECK(calls.load() == 1);   // one worker per name, not one per lookup

  auto b = r.lookup("ok.local", 2000);
  CHECK(b.state == Resolver::Result::Ok);
  CHECK(b.addrs == std::vector<std::string>{"10.9.9.9"});
  const int c = calls.load();
  CHECK(r.lookup("ok.local", 0).state == Resolver::Result::Ok);   // cached
  CHECK(calls.load() == c);

  auto f = r.lookup("bad.local", 2000);
  CHECK(f.state == Resolver::Result::Failed);
  CHECK(f.error == "resolve: no such name");

  auto lit = r.lookup("10.1.2.3", 0);   // IP literals never touch the resolver
  CHECK(lit.state == Resolver::Result::Ok);
  CHECK(lit.addrs == std::vector<std::string>{"10.1.2.3"});
  CHECK(calls.load() == c + 1);

  release = true;
  auto h = r.lookup("hang.local", 2000);
  CHECK(h.state == Resolver::Result::Failed);
  r.set_override(nullptr);
}

namespace {
int listener(int& port) {
  int fd = ::socket(AF_INET, SOCK_STREAM | SOCK_CLOEXEC, 0);
  sockaddr_in sa{};
  sa.sin_family = AF_INET;
  sa.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  REQUIRE(::bind(fd, reinterpret_cast<sockaddr*>(&sa), sizeof sa) == 0);
  REQUIRE(::listen(fd, 4) == 0);
  socklen_t l = sizeof sa;
  getsockname(fd, reinterpret_cast<sockaddr*>(&sa), &l);
  port = ntohs(sa.sin_port);
  return fd;
}
}  // namespace

TEST_CASE("discovery: a black-holed candidate does not delay a live one") {
  int live_port = 0, closed_port = 0;
  int lfd = listener(live_port);
  int cfd = listener(closed_port);
  ::close(cfd);   // nothing listens there now: refused
  // 192.0.2.1 (TEST-NET-1) and 10.255.255.1 are not answered: either a timeout or an immediate
  // "network unreachable", depending on the machine's routes. Neither may hold up the live one.
  std::vector<ConnectAttempt> a = {{"192.0.2.1", 5810, 0, ""},
                                   {"10.255.255.1", 5810, 1, ""},
                                   {"127.0.0.1", closed_port, 2, ""},
                                   {"127.0.0.1", live_port, 3, ""}};
  int winner = -1;
  const int64_t t0 = mono_us();
  int fd = parallel_connect(a, 500, winner, nullptr);
  const int64_t dt = mono_us() - t0;
  REQUIRE(fd >= 0);
  CHECK(winner == 3);
  CHECK(dt < 300'000);
  CHECK(a[2].error.find("refused") != std::string::npos);
  ::close(fd);

  // With no live candidate the round ends at the timeout and says why per attempt.
  std::vector<ConnectAttempt> d = {{"192.0.2.1", 5810, 0, ""}, {"127.0.0.1", closed_port, 1, ""}};
  const int64_t t1 = mono_us();
  CHECK(parallel_connect(d, 300, winner, nullptr) < 0);
  CHECK(mono_us() - t1 < 700'000);
  CHECK(winner == -1);
  CHECK_FALSE(d[0].error.empty());
  CHECK(d[1].error.find("refused") != std::string::npos);

  // A stop request ends the round promptly.
  std::atomic<bool> stop{true};
  std::vector<ConnectAttempt> s = {{"192.0.2.1", 5810, 0, ""}};
  const int64_t t2 = mono_us();
  CHECK(parallel_connect(s, 5000, winner, &stop) < 0);
  CHECK(mono_us() - t2 < 200'000);
  ::close(lfd);
}

TEST_CASE("nt4 client: a server set during the WebSocket handshake is used right away") {
  int port_a = 0, port_b = 0;
  const int la = listener(port_a), lb = listener(port_b);
  auto accept_within = [](int lfd, int ms) {
    pollfd p{lfd, POLLIN, 0};
    return ::poll(&p, 1, ms) == 1 ? ::accept(lfd, nullptr, nullptr) : -1;
  };
  ClockSync clock;
  Nt4Client nt(clock, "test");
  nt.rx_timeout_us = 60'000'000;   // the first server stays silent; that must not be what ends it
  nt.set_server("127.0.0.1:" + std::to_string(port_a));
  nt.start();
  const int a = accept_within(la, 3000);
  REQUIRE(a >= 0);
  std::string req;
  char buf[2048];
  while (req.find("\r\n\r\n") == std::string::npos) {
    const ssize_t n = ::recv(a, buf, sizeof buf, 0);
    REQUIRE(n > 0);
    req.append(buf, size_t(n));
  }
  nt.set_server("127.0.0.1:" + std::to_string(port_b));   // settings saved at this moment
  const size_t k = req.find("Sec-WebSocket-Key: ") + 19;
  const std::string key = req.substr(k, req.find("\r\n", k) - k);
  const std::string resp = "HTTP/1.1 101 Switching Protocols\r\nUpgrade: websocket\r\nConnection: Upgrade\r\n"
                           "Sec-WebSocket-Protocol: v4.1.networktables.first.wpi.edu\r\nSec-WebSocket-Accept: " +
                           sha1_base64(key + "258EAFA5-E914-47DA-95CA-C5AB0DC85B11") + "\r\n\r\n";
  REQUIRE(::send(a, resp.data(), resp.size(), MSG_NOSIGNAL) == ssize_t(resp.size()));
  const int b = accept_within(lb, 3000);
  CHECK(b >= 0);
  if (b >= 0) ::close(b);
  nt.stop();
  ::close(a);
  ::close(la);
  ::close(lb);
}

namespace {
/// The next WebSocket frame a client sends (unmasked), or false after `ms` without one.
bool client_frame(int fd, int ms, uint8_t& op, std::vector<uint8_t>& body) {
  pollfd p{fd, POLLIN, 0};
  if (::poll(&p, 1, ms) != 1) return false;
  auto read = [&](uint8_t* to, size_t n) { return n == 0 || ::recv(fd, to, n, MSG_WAITALL) == ssize_t(n); };
  uint8_t h[2], ext[8], mask[4];
  if (!read(h, 2)) return false;
  op = h[0] & 0x0f;
  uint64_t len = h[1] & 0x7f;
  const size_t more = len == 126 ? 2 : len == 127 ? 8 : 0;
  if (!read(ext, more)) return false;
  if (more) len = 0;
  for (size_t i = 0; i < more; ++i) len = len << 8 | ext[i];
  body.resize(size_t(len));
  if (!read(mask, 4) || !read(body.data(), body.size())) return false;
  for (size_t i = 0; i < body.size(); ++i) body[i] ^= mask[i % 4];
  return true;
}
}  // namespace

TEST_CASE("nt4 client: no value carries the clock of the robot program that ran before") {
  // ntcore drops a value older than its topic's newest, so one frame stamped with the old (larger)
  // clock would silence the topic until the restarted robot's clock catches up.
  int port = 0;
  const int l = listener(port);
  ClockSync clock;
  const int64_t old_offset = 3'600'000'000;
  for (int i = 0; i < 12; ++i) {   // an hour up, synchronised, and gone a moment ago
    const int64_t t = mono_us();
    clock.on_udp_sample({t, t + 100, t + old_offset}, 1);
  }
  Nt4Client nt(clock, "test");
  OrionNt orion(nt, clock);
  orion.setup("1", "dev");
  nt.set_server("127.0.0.1:" + std::to_string(port));
  nt.start();
  pollfd p{l, POLLIN, 0};
  REQUIRE(::poll(&p, 1, 3000) == 1);
  const int fd = ::accept(l, nullptr, nullptr);
  std::string req;
  char buf[2048];
  while (req.find("\r\n\r\n") == std::string::npos) {
    const ssize_t n = ::recv(fd, buf, sizeof buf, 0);
    REQUIRE(n > 0);
    req.append(buf, size_t(n));
  }
  const size_t k = req.find("Sec-WebSocket-Key: ") + 19;
  const std::string resp = "HTTP/1.1 101 Switching Protocols\r\nUpgrade: websocket\r\nConnection: Upgrade\r\n"
                           "Sec-WebSocket-Protocol: v4.1.networktables.first.wpi.edu\r\nSec-WebSocket-Accept: " +
                           sha1_base64(req.substr(k, req.find("\r\n", k) - k) + "258EAFA5-E914-47DA-95CA-C5AB0DC85B11") +
                           "\r\n\r\n";
  REQUIRE(::send(fd, resp.data(), resp.size(), MSG_NOSIGNAL) == ssize_t(resp.size()));

  int64_t ping = 0, newest = 0;
  int timed = 0, untimed = 0;
  auto read_for = [&](int ms) {
    const int64_t until = mono_us() + int64_t(ms) * 1000;
    uint8_t op;
    std::vector<uint8_t> body;
    while (mono_us() < until) {
      if (!client_frame(fd, 10, op, body) || op != 2) continue;
      msgpack::Reader r(body.data(), body.size());
      while (!r.done() && r.ok()) {
        uint32_t len;
        int64_t id, ts, type;
        REQUIRE((r.read_array(len) && len == 4 && r.read_int(id) && r.read_int(ts) && r.read_int(type)));
        if (id == -1) {
          REQUIRE(r.read_int(ping));
          continue;
        }
        REQUIRE(r.skip());
        ts == 0 ? ++untimed : ++timed;
        newest = std::max(newest, ts);
      }
    }
  };
  for (int i = 0; i < 100 && !nt.connected(); ++i) usleep(10'000);
  REQUIRE(nt.connected());
  orion.publish_status(50);
  read_for(100);
  CHECK(ping > 0);
  CHECK(untimed == 5);   // the schemas and the version: the server stamps these itself
  CHECK(timed == 0);

  // The first answer to a ping: this robot program has been up for 5 s.
  std::vector<uint8_t> pong;
  msgpack::Writer w(pong);
  w.array(4);
  w.integer(-1);
  w.integer(5'000'000);
  w.integer(int(NtType::Int));
  w.integer(ping);
  std::vector<uint8_t> frame = {0x82, uint8_t(pong.size())};
  frame.insert(frame.end(), pong.begin(), pong.end());
  REQUIRE(::send(fd, frame.data(), frame.size(), MSG_NOSIGNAL) == ssize_t(frame.size()));
  for (int i = 0; i < 100 && !clock.state().synced; ++i) usleep(5'000);
  usleep(20'000);
  orion.publish_status(50);
  read_for(100);
  CHECK(timed == 3);
  CHECK(newest >= 5'000'000);
  CHECK(newest < 10'000'000);
  nt.stop();
  ::close(fd);
  ::close(l);
}
