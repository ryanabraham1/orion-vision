#include "core/log.h"

#include <atomic>
#include <cstdio>
#include <deque>
#include <mutex>

#include "core/time.h"

namespace hyperion {

const char* log_level_name(LogLevel l) {
  switch (l) {
    case LogLevel::Debug: return "debug";
    case LogLevel::Info: return "info";
    case LogLevel::Warn: return "warn";
    case LogLevel::Error: return "error";
  }
  return "info";
}

bool parse_log_level(const std::string& s, LogLevel& out) {
  if (s == "debug") out = LogLevel::Debug;
  else if (s == "info") out = LogLevel::Info;
  else if (s == "warn" || s == "warning") out = LogLevel::Warn;
  else if (s == "error") out = LogLevel::Error;
  else return false;
  return true;
}

namespace log {
namespace {
constexpr size_t kRing = 2000;
std::atomic<LogLevel> g_level{LogLevel::Info};
std::mutex g_mu;
std::deque<LogLine> g_ring;
int64_t g_seq = 0;
}  // namespace

void set_level(LogLevel l) { g_level.store(l); }
LogLevel level() { return g_level.load(std::memory_order_relaxed); }

void write(LogLevel l, std::string msg) {
  const int64_t now = wall_ms();
  {
    time_t secs = now / 1000;
    struct tm tmv;
    localtime_r(&secs, &tmv);
    char tbuf[32];
    strftime(tbuf, sizeof tbuf, "%H:%M:%S", &tmv);
    std::fprintf(stderr, "%s.%03d %-5s %s\n", tbuf, int(now % 1000), log_level_name(l), msg.c_str());
  }
  std::lock_guard lk(g_mu);
  LogLine line;
  line.ts_ms = now;
  line.seq = ++g_seq;
  line.level = l;
  line.msg = std::move(msg);
  g_ring.push_back(std::move(line));
  while (g_ring.size() > kRing) g_ring.pop_front();
}

std::vector<LogLine> recent(size_t limit) {
  std::lock_guard lk(g_mu);
  size_t n = std::min(limit, g_ring.size());
  return std::vector<LogLine>(g_ring.end() - long(n), g_ring.end());
}

std::vector<LogLine> since(int64_t after_seq, size_t limit) {
  std::lock_guard lk(g_mu);
  std::vector<LogLine> out;
  for (const auto& l : g_ring) {
    if (l.seq > after_seq) {
      out.push_back(l);
      if (out.size() >= limit) break;
    }
  }
  return out;
}

int64_t last_seq() {
  std::lock_guard lk(g_mu);
  return g_seq;
}

}  // namespace log
}  // namespace hyperion
