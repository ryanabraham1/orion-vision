// Other Orion Vision coprocessors on the same robot. Every oriond announces itself under
// /orion/devices/<id>/ (docs/NT_SCHEMA.md); this table collects the others and finds names that
// are used twice, which makes two cameras write to the same topics.
#pragma once

#include <cstdint>
#include <map>
#include <mutex>
#include <string>
#include <vector>

#include "core/sysinfo.h"

namespace orion {

struct NtValue;

struct DeviceEntry {
  std::string id;                      // MAC address without separators
  std::string name;                    // Settings.hostname
  std::string version;
  std::vector<std::string> cameras;    // nicknames of its enabled cameras
};

class DeviceTable {
 public:
  static constexpr const char* kPrefix = "/orion/devices/";
  /// A device whose heartbeat has not changed for this long is gone.
  static constexpr int64_t kGoneUs = 5'000'000;

  void on_value(const std::string& topic, const NtValue& v, int64_t now_us);
  void clear();
  /// Devices alive now, without `self_id`.
  std::vector<DeviceEntry> others(const std::string& self_id, int64_t now_us) const;

 private:
  struct Seen {
    DeviceEntry e;
    int64_t heartbeat = -1;
    int64_t last_us = -kGoneUs;
  };
  mutable std::mutex mu_;
  std::map<std::string, Seen> seen_;
};

/// One message per clash of device name or camera nickname.
std::vector<std::string> device_conflicts(const DeviceEntry& self, const std::vector<DeviceEntry>& others);

/// Stable id of this device: $ORION_DEVICE_ID (tests), the MAC address of the first Ethernet port
/// (else any other physical interface), else the machine id, else "unknown".
std::string device_id(const std::vector<NetInterface>& net);

/// Camera nicknames that would collide with Orion's own topics (/orion/<name>/...).
bool reserved_nickname(const std::string& nickname);

}  // namespace orion
