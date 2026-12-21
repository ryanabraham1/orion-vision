#include "core/log.h"

#include <fcntl.h>
#include <sys/stat.h>
#include <unistd.h>

#include <atomic>
#include <condition_variable>
#include <cstdio>
#include <deque>
#include <memory>
#include <mutex>
#include <thread>

#include "core/time.h"

namespace orion {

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

namespace {

struct FileSink {
  std::string dir;
  size_t max_bytes = 0;
  int count = 0;
  int fd = -1;
  size_t size = 0;
  int64_t seq = 0;   // last line written
  std::thread th;
  std::mutex mu;
  std::condition_variable cv;
  bool stop = false;

  std::string name(int n) const { return dir + (n == 0 ? "/oriond.log" : "/oriond." + std::to_string(n) + ".log"); }

  void open() {
    fd = ::open(name(0).c_str(), O_WRONLY | O_CREAT | O_APPEND | O_CLOEXEC, 0644);
    struct stat st {};
    size = fd >= 0 && ::fstat(fd, &st) == 0 ? size_t(st.st_size) : 0;
  }
  void close() {
    if (fd >= 0) ::close(fd);
    fd = -1;
  }
  void rotate() {
    close();
    for (int n = count - 1; n > 0; --n) std::rename(name(n - 1).c_str(), name(n).c_str());
    open();
  }
  // Returns true if an error line was among them (sync now).
  bool write_pending() {
    bool urgent = false;
    for (;;) {
      auto lines = since(seq, 256);
      if (lines.empty()) return urgent;
      std::string out;
      if (seq > 0 && lines.front().seq > seq + 1)
        out += "... " + std::to_string(lines.front().seq - seq - 1) + " lines not saved\n";
      for (const auto& l : lines) {
        time_t secs = l.ts_ms / 1000;
        struct tm tmv;
        localtime_r(&secs, &tmv);
        char t[32];
        strftime(t, sizeof t, "%Y-%m-%d %H:%M:%S", &tmv);
        out += std::format("{}.{:03} {:<5} {}\n", t, int(l.ts_ms % 1000), log_level_name(l.level), l.msg);
        urgent |= l.level == LogLevel::Error;
      }
      seq = lines.back().seq;
      if (size + out.size() > max_bytes && size > 0) rotate();
      if (fd < 0) open();   // e.g. the disk was full or read-only: keep trying
      if (fd < 0) return false;
      const ssize_t n = ::write(fd, out.data(), out.size());
      if (n > 0) size += size_t(n);
    }
  }
  void run() {
    int64_t last_sync = mono_us();
    bool dirty = false;
    std::unique_lock lk(mu);
    do {
      cv.wait_for(lk, std::chrono::seconds(1), [&] { return stop; });
      const int64_t before = seq;
      const bool urgent = write_pending();
      dirty |= seq != before;
      if (fd >= 0 && dirty && (urgent || stop || mono_us() - last_sync > 10'000'000)) {
        ::fdatasync(fd);
        last_sync = mono_us();
        dirty = false;
      }
    } while (!stop);
  }
};
std::unique_ptr<FileSink> g_sink;   // start_files / stop_files / files: main thread start and stop
std::mutex g_sink_mu;
int64_t g_saved_seq = 0;   // so that starting again does not write the same lines twice

}  // namespace

void start_files(const std::string& dir, size_t max_bytes, int count) {
  stop_files();
  std::lock_guard lk(g_sink_mu);
  g_sink = std::make_unique<FileSink>();
  g_sink->dir = dir;
  g_sink->max_bytes = max_bytes;
  g_sink->count = std::max(1, count);
  g_sink->seq = g_saved_seq;
  g_sink->open();
  g_sink->th = std::thread([s = g_sink.get()] { s->run(); });
}

void stop_files() {
  std::lock_guard lk(g_sink_mu);
  if (!g_sink) return;
  {
    std::lock_guard l2(g_sink->mu);
    g_sink->stop = true;
  }
  g_sink->cv.notify_all();
  g_sink->th.join();
  g_saved_seq = g_sink->seq;
  g_sink->close();
  g_sink.reset();
}

std::vector<std::string> files() {
  std::lock_guard lk(g_sink_mu);
  std::vector<std::string> out;
  if (!g_sink) return out;
  for (int n = g_sink->count - 1; n >= 0; --n)
    if (::access(g_sink->name(n).c_str(), R_OK) == 0) out.push_back(g_sink->name(n));
  return out;
}

}  // namespace log
}  // namespace orion
