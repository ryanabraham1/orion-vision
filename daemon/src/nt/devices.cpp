#include "nt/devices.h"

#include <algorithm>
#include <cctype>
#include <cstdlib>

#include "core/fs.h"
#include "nt/nt4_client.h"

namespace orion {

void DeviceTable::on_value(const std::string& topic, const NtValue& v, int64_t now_us) {
  const std::string prefix = kPrefix;
  if (topic.rfind(prefix, 0) != 0) return;
  const auto slash = topic.find('/', prefix.size());
  if (slash == std::string::npos) return;
  const std::string id = topic.substr(prefix.size(), slash - prefix.size());
  const std::string key = topic.substr(slash + 1);
  std::lock_guard lk(mu_);
  if (!seen_.count(id) && seen_.size() >= 64) return;
  Seen& s = seen_[id];
  s.e.id = id;
  if (key == "heartbeat" && v.type == NtType::Int) {
    if (v.i != s.heartbeat) s.last_us = now_us;
    s.heartbeat = v.i;
  } else if (key == "name" && v.type == NtType::String) {
    s.e.name = v.s.substr(0, 64);
  } else if (key == "version" && v.type == NtType::String) {
    s.e.version = v.s.substr(0, 64);
  } else if (key == "cameras" && v.type == NtType::StringArray) {
    s.e.cameras = v.sa;
    if (s.e.cameras.size() > 64) s.e.cameras.resize(64);
  }
}

void DeviceTable::clear() {
  std::lock_guard lk(mu_);
  seen_.clear();
}

std::vector<DeviceEntry> DeviceTable::others(const std::string& self_id, int64_t now_us) const {
  std::lock_guard lk(mu_);
  std::vector<DeviceEntry> out;
  for (const auto& [id, s] : seen_)
    if (id != self_id && now_us - s.last_us < kGoneUs) out.push_back(s.e);
  return out;
}

std::vector<std::string> device_conflicts(const DeviceEntry& self, const std::vector<DeviceEntry>& others) {
  std::vector<std::string> out;
  for (const auto& o : others) {
    if (!o.name.empty() && o.name == self.name)
      out.push_back("Two coprocessors are named '" + self.name + "' (this one is " + self.id + ", the other " + o.id +
                    "): give one another device name in Settings");
    for (const auto& c : self.cameras)
      if (std::find(o.cameras.begin(), o.cameras.end(), c) != o.cameras.end())
        out.push_back("Camera name '" + c + "' is also used on coprocessor '" + o.name + "' (" + o.id +
                      "): both write to the same NetworkTables topics, so robot code gets a mix of the two. Rename one");
  }
  return out;
}

std::string device_id(const std::vector<NetInterface>& net) {
  if (const char* e = std::getenv("ORION_DEVICE_ID"); e && *e) return e;
  std::string best, best_name;
  auto rank = [](const std::string& n) { return n[0] == 'e' ? 0 : n[0] == 'w' ? 1 : 2; };
  for (const auto& i : net) {
    if (i.name.empty() || i.mac.empty() || i.mac.find_first_not_of("0:") == std::string::npos) continue;
    if (!best_name.empty() && std::pair(rank(best_name), best_name) <= std::pair(rank(i.name), i.name)) continue;
    best_name = i.name;
    best = i.mac;
  }
  if (best.empty())
    if (auto m = fs::read_file("/etc/machine-id", 256)) best = m->substr(0, 12);
  std::string out;
  for (char c : best)
    if (std::isalnum(static_cast<unsigned char>(c))) out += char(std::tolower(static_cast<unsigned char>(c)));
  return out.empty() ? "unknown" : out;
}

bool reserved_nickname(const std::string& n) {
  return n == "status" || n == "robot" || n == "control" || n == "sim" || n == "devices";
}

}  // namespace orion
