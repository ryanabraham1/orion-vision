// Structured logging: stderr + an in-memory ring served by GET /logs and the SSE `log` event.
#pragma once

#include <cstdint>
#include <format>
#include <functional>
#include <string>
#include <vector>

namespace hyperion {

enum class LogLevel : uint8_t { Debug = 0, Info = 1, Warn = 2, Error = 3 };

const char* log_level_name(LogLevel l);
bool parse_log_level(const std::string& s, LogLevel& out);

struct LogLine {
  int64_t ts_ms = 0;   // wall clock ms (display only)
  int64_t seq = 0;     // monotonically increasing line number
  LogLevel level = LogLevel::Info;
  std::string msg;
};

namespace log {

void set_level(LogLevel l);
LogLevel level();
void write(LogLevel l, std::string msg);
/// Most recent `limit` lines, oldest first.
std::vector<LogLine> recent(size_t limit);
/// Lines with seq > after_seq (for SSE), at most `limit`.
std::vector<LogLine> since(int64_t after_seq, size_t limit);
int64_t last_seq();

template <class... A>
void debug(std::format_string<A...> f, A&&... a) {
  if (level() <= LogLevel::Debug) write(LogLevel::Debug, std::format(f, std::forward<A>(a)...));
}
template <class... A>
void info(std::format_string<A...> f, A&&... a) {
  if (level() <= LogLevel::Info) write(LogLevel::Info, std::format(f, std::forward<A>(a)...));
}
template <class... A>
void warn(std::format_string<A...> f, A&&... a) {
  if (level() <= LogLevel::Warn) write(LogLevel::Warn, std::format(f, std::forward<A>(a)...));
}
template <class... A>
void error(std::format_string<A...> f, A&&... a) {
  write(LogLevel::Error, std::format(f, std::forward<A>(a)...));
}

}  // namespace log
}  // namespace hyperion
