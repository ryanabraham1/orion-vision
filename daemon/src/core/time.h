// All internal time is CLOCK_MONOTONIC microseconds (see docs/ARCHITECTURE.md "Time synchronisation").
#pragma once

#include <cstdint>
#include <ctime>

namespace hyperion {

inline int64_t mono_us() {
  timespec ts;
  clock_gettime(CLOCK_MONOTONIC, &ts);
  return int64_t(ts.tv_sec) * 1000000 + ts.tv_nsec / 1000;
}

inline int64_t mono_ns() {
  timespec ts;
  clock_gettime(CLOCK_MONOTONIC, &ts);
  return int64_t(ts.tv_sec) * 1000000000 + ts.tv_nsec;
}

/// Wall-clock milliseconds since the Unix epoch (only for log display / file names; never for
/// anything that has to be correct — the Pi has no RTC).
inline int64_t wall_ms() {
  timespec ts;
  clock_gettime(CLOCK_REALTIME, &ts);
  return int64_t(ts.tv_sec) * 1000 + ts.tv_nsec / 1000000;
}

/// Sleep until an absolute CLOCK_MONOTONIC instant (microseconds).
inline void sleep_until_mono_us(int64_t t_us) {
  timespec ts;
  ts.tv_sec = t_us / 1000000;
  ts.tv_nsec = (t_us % 1000000) * 1000;
  while (clock_nanosleep(CLOCK_MONOTONIC, TIMER_ABSTIME, &ts, nullptr) != 0) {
  }
}

}  // namespace hyperion
