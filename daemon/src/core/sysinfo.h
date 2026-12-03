#pragma once

#include <optional>
#include <string>
#include <vector>

namespace hyperion {

struct SystemInfo {
  std::optional<double> cpu_temp_c;
  std::vector<double> cpu_load;      // per core 0..1 since previous sample
  std::vector<double> cpu_freq_mhz;
  double mem_used_mb = 0, mem_total_mb = 0;
  double disk_free_mb = 0, disk_total_mb = 0;
  bool throttled = false;
};

/// Samples /proc and /sys. Keeps the previous /proc/stat sample for load deltas (thread-safe).
class SystemMonitor {
 public:
  SystemInfo sample(const std::string& data_dir);

 private:
  struct Times {
    unsigned long long idle = 0, total = 0;
  };
  std::vector<Times> prev_;
  std::vector<double> last_load_;
  long long prev_t_ms_ = 0;
};

std::string hostname();
long rss_kb();
int open_fd_count();

}  // namespace hyperion
