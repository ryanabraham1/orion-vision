#pragma once

#include <optional>
#include <string>
#include <vector>

namespace hyperion {

struct NetInterface {
  std::string name, mac, operstate;        // operstate: "up" | "down" | "unknown" …
  std::optional<int> speed_mbps;           // link speed; absent for Wi-Fi / virtual / link down
  std::vector<std::string> ipv4, ipv6;     // "10.12.34.11/24"
};

struct ThermalTrip {
  std::string zone;                        // e.g. "thermal_zone0"
  std::string zone_type;                   // e.g. "soc-thermal"
  std::string type;                        // "passive" | "active" | "hot" | "critical"
  double temp_c = 0;
};

struct SystemInfo {
  std::optional<double> cpu_temp_c;
  std::vector<double> cpu_load;      // per core 0..1 since previous sample
  std::vector<double> cpu_freq_mhz;
  double mem_used_mb = 0, mem_total_mb = 0;
  double disk_free_mb = 0, disk_total_mb = 0;
  bool throttled = false;
  /// Temperature from which the kernel throttles: the lowest "passive" trip point of any thermal
  /// zone; absent if the kernel exposes none.
  std::optional<double> throttle_temp_c;
  /// `throttled` = a core's max frequency is capped while the hottest zone is at or above this
  /// (throttle_temp_c - 5 °C, or 80 °C when no passive trip is known).
  double throttled_above_c = 80;
  std::optional<double> critical_temp_c;   // lowest "critical" trip (shutdown)
  std::vector<ThermalTrip> trips;
  std::vector<NetInterface> net;           // non-loopback interfaces
  std::string device_model;                // /proc/device-tree/model, "" if not a device-tree system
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
