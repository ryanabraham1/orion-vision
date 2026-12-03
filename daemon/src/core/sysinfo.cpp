#include "core/sysinfo.h"

#include <unistd.h>

#include <algorithm>
#include <cstdio>
#include <cstring>
#include <fstream>
#include <mutex>
#include <sstream>

#include "core/fs.h"
#include "core/time.h"

namespace hyperion {

static std::optional<double> read_number(const std::string& path) {
  std::ifstream f(path);
  double v;
  if (f >> v) return v;
  return std::nullopt;
}

static std::mutex g_sys_mu;

SystemInfo SystemMonitor::sample(const std::string& data_dir) {
  std::lock_guard lk(g_sys_mu);
  SystemInfo s;
  // Temperature: highest thermal zone (RK3588 exposes several: soc, bigcore0/1, littlecore...).
  double best = -1e9;
  for (int z = 0; z < 16; ++z) {
    auto v = read_number("/sys/class/thermal/thermal_zone" + std::to_string(z) + "/temp");
    if (!v) continue;
    best = std::max(best, *v / 1000.0);
  }
  if (best > -1e8) s.cpu_temp_c = best;

  // Per-core load from /proc/stat deltas; reuse the last result if sampled again within 200 ms.
  long long now = wall_ms();
  std::ifstream st("/proc/stat");
  std::string line;
  std::vector<Times> cur;
  while (std::getline(st, line)) {
    if (line.rfind("cpu", 0) != 0 || line.size() < 4 || line[3] == ' ') continue;
    std::istringstream is(line.substr(line.find(' ')));
    unsigned long long v[10] = {};
    for (int i = 0; i < 10 && (is >> v[i]); ++i) {
    }
    Times t;
    t.idle = v[3] + v[4];
    for (int i = 0; i < 8; ++i) t.total += v[i];
    cur.push_back(t);
  }
  if (!prev_.empty() && prev_.size() == cur.size() && now - prev_t_ms_ >= 200) {
    last_load_.assign(cur.size(), 0.0);
    for (size_t i = 0; i < cur.size(); ++i) {
      double dt = double(cur[i].total - prev_[i].total);
      double di = double(cur[i].idle - prev_[i].idle);
      last_load_[i] = dt > 0 ? std::clamp(1.0 - di / dt, 0.0, 1.0) : 0.0;
    }
    prev_ = cur;
    prev_t_ms_ = now;
  } else if (prev_.empty() || prev_.size() != cur.size()) {
    prev_ = cur;
    prev_t_ms_ = now;
    last_load_.assign(cur.size(), 0.0);
  }
  s.cpu_load = last_load_;

  for (size_t c = 0; c < cur.size(); ++c) {
    auto f = read_number("/sys/devices/system/cpu/cpu" + std::to_string(c) + "/cpufreq/scaling_cur_freq");
    s.cpu_freq_mhz.push_back(f ? *f / 1000.0 : 0.0);
  }
  // Throttling: current max freq below hardware max on any core.
  for (size_t c = 0; c < cur.size(); ++c) {
    auto mx = read_number("/sys/devices/system/cpu/cpu" + std::to_string(c) + "/cpufreq/scaling_max_freq");
    auto hw = read_number("/sys/devices/system/cpu/cpu" + std::to_string(c) + "/cpufreq/cpuinfo_max_freq");
    if (mx && hw && *mx < *hw * 0.95 && s.cpu_temp_c && *s.cpu_temp_c > 80) s.throttled = true;
  }

  std::ifstream mi("/proc/meminfo");
  double total = 0, avail = 0;
  while (std::getline(mi, line)) {
    if (line.rfind("MemTotal:", 0) == 0) total = std::stod(line.substr(9));
    else if (line.rfind("MemAvailable:", 0) == 0) avail = std::stod(line.substr(13));
  }
  s.mem_total_mb = total / 1024.0;
  s.mem_used_mb = (total - avail) / 1024.0;

  auto d = fs::disk_space(data_dir);
  s.disk_free_mb = double(d.free_bytes) / 1048576.0;
  s.disk_total_mb = double(d.total_bytes) / 1048576.0;
  return s;
}

std::string hostname() {
  char buf[256] = {};
  if (gethostname(buf, sizeof buf - 1) != 0) return "hyperion";
  return buf;
}

long rss_kb() {
  std::ifstream f("/proc/self/status");
  std::string line;
  while (std::getline(f, line))
    if (line.rfind("VmRSS:", 0) == 0) return std::stol(line.substr(6));
  return 0;
}

int open_fd_count() { return int(fs::list_dir("/proc/self/fd").size()); }

}  // namespace hyperion
