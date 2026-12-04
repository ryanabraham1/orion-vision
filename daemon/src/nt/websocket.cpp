#include "nt/websocket.h"

#include "net/traffic.h"

#include <arpa/inet.h>
#include <fcntl.h>
#include <netdb.h>
#include <netinet/in.h>
#include <netinet/tcp.h>
#include <poll.h>
#include <sys/socket.h>
#include <unistd.h>

#include <cerrno>
#include <cstring>
#include <random>

#include "core/time.h"

namespace orion {

// ---- SHA-1 (only for Sec-WebSocket-Accept) --------------------------------------------------
static void sha1(const uint8_t* data, size_t len, uint8_t out[20]) {
  uint32_t h[5] = {0x67452301, 0xEFCDAB89, 0x98BADCFE, 0x10325476, 0xC3D2E1F0};
  std::vector<uint8_t> m(data, data + len);
  uint64_t bits = uint64_t(len) * 8;
  m.push_back(0x80);
  while (m.size() % 64 != 56) m.push_back(0);
  for (int i = 7; i >= 0; --i) m.push_back(uint8_t(bits >> (8 * i)));
  auto rol = [](uint32_t x, int n) { return (x << n) | (x >> (32 - n)); };
  for (size_t off = 0; off < m.size(); off += 64) {
    uint32_t w[80];
    for (int i = 0; i < 16; ++i)
      w[i] = uint32_t(m[off + 4 * i]) << 24 | uint32_t(m[off + 4 * i + 1]) << 16 | uint32_t(m[off + 4 * i + 2]) << 8 |
             m[off + 4 * i + 3];
    for (int i = 16; i < 80; ++i) w[i] = rol(w[i - 3] ^ w[i - 8] ^ w[i - 14] ^ w[i - 16], 1);
    uint32_t a = h[0], b = h[1], c = h[2], d = h[3], e = h[4];
    for (int i = 0; i < 80; ++i) {
      uint32_t f, k;
      if (i < 20) { f = (b & c) | (~b & d); k = 0x5A827999; }
      else if (i < 40) { f = b ^ c ^ d; k = 0x6ED9EBA1; }
      else if (i < 60) { f = (b & c) | (b & d) | (c & d); k = 0x8F1BBCDC; }
      else { f = b ^ c ^ d; k = 0xCA62C1D6; }
      uint32_t t = rol(a, 5) + f + e + k + w[i];
      e = d; d = c; c = rol(b, 30); b = a; a = t;
    }
    h[0] += a; h[1] += b; h[2] += c; h[3] += d; h[4] += e;
  }
  for (int i = 0; i < 5; ++i)
    for (int j = 0; j < 4; ++j) out[4 * i + j] = uint8_t(h[i] >> (24 - 8 * j));
}

std::string base64_encode(const uint8_t* p, size_t n) {
  static const char* tbl = "ABCDEFGHIJKLMNOPQRSTUVWXYZabcdefghijklmnopqrstuvwxyz0123456789+/";
  std::string out;
  for (size_t i = 0; i < n; i += 3) {
    uint32_t v = uint32_t(p[i]) << 16 | (i + 1 < n ? uint32_t(p[i + 1]) << 8 : 0) | (i + 2 < n ? p[i + 2] : 0);
    out.push_back(tbl[(v >> 18) & 63]);
    out.push_back(tbl[(v >> 12) & 63]);
    out.push_back(i + 1 < n ? tbl[(v >> 6) & 63] : '=');
    out.push_back(i + 2 < n ? tbl[v & 63] : '=');
  }
  return out;
}

std::string sha1_base64(const std::string& s) {
  uint8_t d[20];
  sha1(reinterpret_cast<const uint8_t*>(s.data()), s.size(), d);
  return base64_encode(d, 20);
}

// ---- connection ------------------------------------------------------------------------------

static void tune_socket(int fd) {
  int one = 1;
  setsockopt(fd, IPPROTO_TCP, TCP_NODELAY, &one, sizeof one);
  // Detect a black-holed peer: TCP keepalive + bounded unacknowledged data time.
  setsockopt(fd, SOL_SOCKET, SO_KEEPALIVE, &one, sizeof one);
  int idle = 2, intvl = 1, cnt = 3;
  setsockopt(fd, IPPROTO_TCP, TCP_KEEPIDLE, &idle, sizeof idle);
  setsockopt(fd, IPPROTO_TCP, TCP_KEEPINTVL, &intvl, sizeof intvl);
  setsockopt(fd, IPPROTO_TCP, TCP_KEEPCNT, &cnt, sizeof cnt);
  unsigned int user_timeout = 3000;
  setsockopt(fd, IPPROTO_TCP, TCP_USER_TIMEOUT, &user_timeout, sizeof user_timeout);
}

static bool make_sockaddr(const std::string& addr, int port, sockaddr_storage& ss, socklen_t& len) {
  std::memset(&ss, 0, sizeof ss);
  auto* a4 = reinterpret_cast<sockaddr_in*>(&ss);
  auto* a6 = reinterpret_cast<sockaddr_in6*>(&ss);
  if (inet_pton(AF_INET, addr.c_str(), &a4->sin_addr) == 1) {
    a4->sin_family = AF_INET;
    a4->sin_port = htons(uint16_t(port));
    len = sizeof *a4;
    return true;
  }
  if (inet_pton(AF_INET6, addr.c_str(), &a6->sin6_addr) == 1) {
    a6->sin6_family = AF_INET6;
    a6->sin6_port = htons(uint16_t(port));
    len = sizeof *a6;
    return true;
  }
  return false;
}

int parallel_connect(std::vector<ConnectAttempt>& a, int timeout_ms, int& winner, const std::atomic<bool>* stop) {
  winner = -1;
  std::vector<int> fds(a.size(), -1);
  auto finish = [&](int keep) {
    for (size_t i = 0; i < fds.size(); ++i)
      if (fds[i] >= 0 && int(i) != keep) ::close(fds[i]);
    if (keep >= 0) {
      winner = keep;
      tune_socket(fds[size_t(keep)]);
      return fds[size_t(keep)];
    }
    return -1;
  };
  for (size_t i = 0; i < a.size(); ++i) {
    sockaddr_storage ss;
    socklen_t len = 0;
    if (!make_sockaddr(a[i].addr, a[i].port, ss, len)) {
      a[i].error = "not a numeric address";
      continue;
    }
    int fd = ::socket(ss.ss_family, SOCK_STREAM | SOCK_NONBLOCK | SOCK_CLOEXEC, 0);
    if (fd < 0) {
      a[i].error = std::string("socket: ") + std::strerror(errno);
      continue;
    }
    if (::connect(fd, reinterpret_cast<sockaddr*>(&ss), len) == 0) {
      fds[i] = fd;
      return finish(int(i));
    }
    if (errno != EINPROGRESS) {
      a[i].error = std::string("connect: ") + std::strerror(errno);
      ::close(fd);
      continue;
    }
    fds[i] = fd;
  }
  const int64_t deadline = mono_us() + int64_t(timeout_ms) * 1000;
  for (;;) {
    std::vector<pollfd> p;
    std::vector<size_t> idx;
    for (size_t i = 0; i < fds.size(); ++i)
      if (fds[i] >= 0) {
        p.push_back({fds[i], POLLOUT, 0});
        idx.push_back(i);
      }
    if (p.empty()) return finish(-1);
    int64_t left = (deadline - mono_us()) / 1000;
    if (left <= 0 || (stop && stop->load())) break;
    int pr = ::poll(p.data(), p.size(), int(std::min<int64_t>(left, 50)));
    if (pr <= 0) continue;
    int best = -1;
    for (size_t k = 0; k < p.size(); ++k) {
      if (!p[k].revents) continue;
      size_t i = idx[k];
      int soerr = 0;
      socklen_t sl = sizeof soerr;
      if (getsockopt(fds[i], SOL_SOCKET, SO_ERROR, &soerr, &sl) == 0 && soerr == 0) {
        if (best < 0 || a[i].tag < a[size_t(best)].tag) best = int(i);
      } else {
        a[i].error = std::string("connect: ") + std::strerror(soerr ? soerr : errno);
        ::close(fds[i]);
        fds[i] = -1;
      }
    }
    if (best >= 0) return finish(best);
  }
  for (size_t i = 0; i < fds.size(); ++i)
    if (fds[i] >= 0 && a[i].error.empty()) a[i].error = "connect timeout (no answer in " + std::to_string(timeout_ms) + " ms)";
  return finish(-1);
}

static int connect_with_timeout(const std::string& host, int port, int timeout_ms, std::string& err) {
  addrinfo hints{};
  hints.ai_family = AF_UNSPEC;
  hints.ai_socktype = SOCK_STREAM;
  addrinfo* res = nullptr;
  int g = getaddrinfo(host.c_str(), std::to_string(port).c_str(), &hints, &res);
  if (g != 0) {
    err = "resolve " + host + ": " + gai_strerror(g);
    return -1;
  }
  int fd = -1;
  for (addrinfo* ai = res; ai; ai = ai->ai_next) {
    fd = ::socket(ai->ai_family, ai->ai_socktype | SOCK_NONBLOCK | SOCK_CLOEXEC, ai->ai_protocol);
    if (fd < 0) continue;
    int r = ::connect(fd, ai->ai_addr, ai->ai_addrlen);
    if (r == 0) break;
    if (errno == EINPROGRESS) {
      pollfd p{fd, POLLOUT, 0};
      int pr = ::poll(&p, 1, timeout_ms);
      int soerr = 0;
      socklen_t sl = sizeof soerr;
      if (pr == 1 && getsockopt(fd, SOL_SOCKET, SO_ERROR, &soerr, &sl) == 0 && soerr == 0) break;
      err = pr == 0 ? "connect timeout" : std::string("connect: ") + std::strerror(soerr ? soerr : errno);
    } else {
      err = std::string("connect: ") + std::strerror(errno);
    }
    ::close(fd);
    fd = -1;
  }
  freeaddrinfo(res);
  if (fd >= 0) tune_socket(fd);
  return fd;
}

bool WebSocketClient::connect(const std::string& host, int port, const std::string& path,
                              const std::vector<std::string>& protocols, int timeout_ms, std::string& chosen,
                              std::string& err) {
  close();
  int fd = connect_with_timeout(host, port, timeout_ms, err);
  if (fd < 0) return false;
  return connect_fd(fd, host, port, path, protocols, timeout_ms, chosen, err);
}

bool WebSocketClient::connect_fd(int fd, const std::string& host, int port, const std::string& path,
                                 const std::vector<std::string>& protocols, int timeout_ms, std::string& chosen,
                                 std::string& err) {
  close();
  std::random_device rd;
  uint8_t key_raw[16];
  for (auto& b : key_raw) b = uint8_t(rd());
  mask_state_ = rd() | 1;
  std::string key = base64_encode(key_raw, 16);
  std::string req = "GET " + path + " HTTP/1.1\r\nHost: " + host + ":" + std::to_string(port) +
                    "\r\nUpgrade: websocket\r\nConnection: Upgrade\r\nSec-WebSocket-Key: " + key +
                    "\r\nSec-WebSocket-Version: 13\r\nSec-WebSocket-Protocol: ";
  for (size_t i = 0; i < protocols.size(); ++i) req += (i ? ", " : "") + protocols[i];
  req += "\r\n\r\n";
  // Blocking-style handshake with deadline.
  const int64_t deadline = mono_us() + int64_t(timeout_ms) * 1000;
  size_t off = 0;
  while (off < req.size()) {
    ssize_t n = ::send(fd, req.data() + off, req.size() - off, MSG_NOSIGNAL);
    if (n > 0) { off += size_t(n); continue; }
    if (n < 0 && errno != EAGAIN && errno != EINTR) { err = "handshake send failed"; ::close(fd); return false; }
    pollfd p{fd, POLLOUT, 0};
    if (::poll(&p, 1, 100) < 0 || mono_us() > deadline) { err = "handshake timeout"; ::close(fd); return false; }
  }
  std::string resp;
  in_.clear();
  for (;;) {
    auto pos = resp.find("\r\n\r\n");
    if (pos != std::string::npos) {
      in_.assign(resp.begin() + long(pos) + 4, resp.end());   // early frames after the headers
      resp.resize(pos + 2);
      break;
    }
    if (resp.size() > 16384) { err = "handshake response too large"; ::close(fd); return false; }
    int64_t left = (deadline - mono_us()) / 1000;
    if (left <= 0) { err = "handshake timeout"; ::close(fd); return false; }
    pollfd p{fd, POLLIN, 0};
    int pr = ::poll(&p, 1, int(left));
    if (pr <= 0) { err = "handshake timeout"; ::close(fd); return false; }
    char buf[4096];
    ssize_t n = ::recv(fd, buf, sizeof buf, 0);
    if (n <= 0) {
      if (n < 0 && (errno == EAGAIN || errno == EINTR)) continue;
      err = "connection closed during handshake";
      ::close(fd);
      return false;
    }
    resp.append(buf, size_t(n));
  }
  if (resp.compare(0, 12, "HTTP/1.1 101") != 0) {
    err = "upgrade rejected: " + resp.substr(0, resp.find("\r\n"));
    ::close(fd);
    return false;
  }
  auto header = [&](const std::string& name) -> std::string {
    std::string lower = resp;
    for (auto& c : lower) c = char(std::tolower(static_cast<unsigned char>(c)));
    std::string n = "\r\n" + name + ":";
    auto p = lower.find(n);
    if (p == std::string::npos) return "";
    auto s = p + n.size();
    auto e = resp.find("\r\n", s);
    std::string v = resp.substr(s, e - s);
    while (!v.empty() && v.front() == ' ') v.erase(v.begin());
    while (!v.empty() && (v.back() == ' ' || v.back() == '\r')) v.pop_back();
    return v;
  };
  if (header("sec-websocket-accept") != sha1_base64(key + "258EAFA5-E914-47DA-95CA-C5AB0DC85B11")) {
    err = "bad Sec-WebSocket-Accept";
    ::close(fd);
    return false;
  }
  chosen = header("sec-websocket-protocol");
  {
    std::lock_guard lk(mu_);
    fd_ = fd;
    broken_ = false;
    out_.clear();
  }
  msg_.clear();
  in_fragment_ = false;
  last_rx_us_ = mono_us();
  return true;
}

void WebSocketClient::close() {
  std::lock_guard lk(mu_);
  if (fd_ >= 0) {
    ::shutdown(fd_, SHUT_RDWR);
    ::close(fd_);
  }
  fd_ = -1;
  broken_ = false;
  out_.clear();
}

size_t WebSocketClient::queued_bytes() {
  std::lock_guard lk(mu_);
  return out_.size();
}

bool WebSocketClient::flush_locked() {
  while (!out_.empty()) {
    ssize_t n = ::send(fd_, out_.data(), out_.size(), MSG_NOSIGNAL | MSG_DONTWAIT);
    if (n > 0) {
      out_.erase(out_.begin(), out_.begin() + n);
      net::Traffic::instance().add(net::Cat::Nt, size_t(n));   // Status network.usage.ntMbps
      continue;
    }
    if (n < 0 && (errno == EAGAIN || errno == EWOULDBLOCK || errno == EINTR)) return true;
    broken_ = true;
    return false;
  }
  return true;
}

bool WebSocketClient::send(Op op, const uint8_t* data, size_t n) {
  // Frame header (max 14 bytes) + masked payload, built straight into the queue tail.
  std::lock_guard lk(mu_);
  if (fd_ < 0 || broken_) return false;
  if (out_.size() + n + 14 > kMaxQueue) {
    broken_ = true;   // peer not reading: give up on this connection, the client reconnects
    return false;
  }
  size_t start = out_.size();
  out_.push_back(uint8_t(0x80 | op));
  if (n < 126) {
    out_.push_back(uint8_t(0x80 | n));
  } else if (n <= 0xffff) {
    out_.push_back(0x80 | 126);
    out_.push_back(uint8_t(n >> 8));
    out_.push_back(uint8_t(n));
  } else {
    out_.push_back(0x80 | 127);
    for (int i = 7; i >= 0; --i) out_.push_back(uint8_t(uint64_t(n) >> (8 * i)));
  }
  // xorshift mask key
  mask_state_ ^= mask_state_ << 13;
  mask_state_ ^= mask_state_ >> 17;
  mask_state_ ^= mask_state_ << 5;
  uint8_t mk[4] = {uint8_t(mask_state_), uint8_t(mask_state_ >> 8), uint8_t(mask_state_ >> 16), uint8_t(mask_state_ >> 24)};
  out_.insert(out_.end(), mk, mk + 4);
  size_t p0 = out_.size();
  out_.resize(p0 + n);
  for (size_t i = 0; i < n; ++i) out_[p0 + i] = data[i] ^ mk[i & 3];
  (void)start;
  return flush_locked();
}

bool WebSocketClient::parse(const Handler& h, std::string& err) {
  size_t pos = 0;
  while (true) {
    if (in_.size() - pos < 2) break;
    const uint8_t* b = in_.data() + pos;
    bool fin = b[0] & 0x80;
    uint8_t op = b[0] & 0x0f;
    bool masked = b[1] & 0x80;
    uint64_t len = b[1] & 0x7f;
    size_t hdr = 2;
    if (len == 126) {
      if (in_.size() - pos < 4) break;
      len = uint64_t(b[2]) << 8 | b[3];
      hdr = 4;
    } else if (len == 127) {
      if (in_.size() - pos < 10) break;
      len = 0;
      for (int i = 0; i < 8; ++i) len = len << 8 | b[2 + i];
      hdr = 10;
    }
    if (len > kMaxMessage) {
      err = "server frame too large";
      return false;
    }
    if (masked) hdr += 4;
    if (in_.size() - pos < hdr + len) break;
    const uint8_t* payload = b + hdr;
    std::vector<uint8_t> unmasked;
    if (masked) {
      unmasked.assign(payload, payload + len);
      const uint8_t* mk = b + hdr - 4;
      for (size_t i = 0; i < len; ++i) unmasked[i] ^= mk[i & 3];
      payload = unmasked.data();
    }
    if (op == Ping) {
      send(Pong, payload, size_t(len));
    } else if (op == Pong) {
      // keepalive reply: nothing to do (last_rx_us_ already updated)
    } else if (op == Close) {
      err = "server closed the connection";
      return false;
    } else if (op == Text || op == Binary) {
      if (in_fragment_) {
        err = "protocol error: new message inside fragmented message";
        return false;
      }
      if (fin) {
        h(Op(op), payload, size_t(len));
      } else {
        msg_.assign(payload, payload + len);
        msg_op_ = Op(op);
        in_fragment_ = true;
      }
    } else if (op == Cont) {
      if (!in_fragment_) {
        err = "protocol error: unexpected continuation";
        return false;
      }
      if (msg_.size() + len > kMaxMessage) {
        err = "server message too large";
        return false;
      }
      msg_.insert(msg_.end(), payload, payload + len);
      if (fin) {
        in_fragment_ = false;
        h(msg_op_, msg_.data(), msg_.size());
        msg_.clear();
      }
    } else {
      err = "protocol error: unknown opcode " + std::to_string(op);
      return false;
    }
    pos += hdr + size_t(len);
  }
  if (pos) in_.erase(in_.begin(), in_.begin() + long(pos));
  return true;
}

bool WebSocketClient::poll(int timeout_ms, const Handler& h, std::string& err) {
  int fd;
  bool want_out;
  {
    std::lock_guard lk(mu_);
    if (fd_ < 0 || broken_) {
      err = "connection broken";
      return false;
    }
    fd = fd_;
    want_out = !out_.empty();
  }
  // Frames that arrived together with the handshake response.
  if (!in_.empty() && !parse(h, err)) return false;
  pollfd p{fd, short(POLLIN | (want_out ? POLLOUT : 0)), 0};
  int r = ::poll(&p, 1, timeout_ms);
  if (r < 0) {
    if (errno == EINTR) return true;
    err = std::string("poll: ") + std::strerror(errno);
    return false;
  }
  if (r == 0) return true;
  if (p.revents & POLLOUT) {
    std::lock_guard lk(mu_);
    if (!flush_locked()) {
      err = "send failed";
      return false;
    }
  }
  if (p.revents & (POLLIN | POLLHUP | POLLERR)) {
    uint8_t buf[65536];
    for (;;) {
      ssize_t n = ::recv(fd, buf, sizeof buf, MSG_DONTWAIT);
      if (n > 0) {
        in_.insert(in_.end(), buf, buf + n);
        last_rx_us_ = mono_us();
        if (in_.size() > kMaxMessage + 16) break;
        continue;
      }
      if (n == 0) {
        err = "connection closed by server";
        return false;
      }
      if (errno == EAGAIN || errno == EWOULDBLOCK) break;
      if (errno == EINTR) continue;
      err = std::string("recv: ") + std::strerror(errno);
      return false;
    }
    if (!parse(h, err)) return false;
  }
  {
    std::lock_guard lk(mu_);
    if (broken_) {
      err = "send failed or queue overflow";
      return false;
    }
  }
  return true;
}

}  // namespace orion
