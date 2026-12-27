// Orion Vision robot library — tells the drivers what is wrong with the vision system.
//
//   orion::OrionCamera m_front{"front"}, m_rear{"rear"};
//   orion::OrionAlerts m_alerts{{&m_front, &m_rear}};
//
//   void Robot::RobotPeriodic() { m_alerts.Update(); }
//
// Publishes the format of WPILib's Alerts on /SmartDashboard/Orion, so Elastic, AdvantageScope
// and every other dashboard with an "Alerts" widget show it. Reported:
//   error    no coprocessor on the network; a camera that delivers no frames; a camera name that no
//            coprocessor has (with the names that do exist); library and coprocessor too different
//   warning  no time sync (measurements are ignored then); everything the coprocessor itself warns
//            about: missing calibration, two coprocessors with the same name, another field layout ...
#pragma once

#include <algorithm>
#include <cstdint>
#include <initializer_list>
#include <map>
#include <string>
#include <string_view>
#include <vector>

#include "orion/OrionCamera.h"
#include "orion/OrionVersion.h"
#include "orion/WpilibCompat.h"

namespace orion {

/// One coprocessor, as it describes itself under /orion/devices/<id>.
struct OrionDevice {
  std::string id;
  std::string name;     ///< hostname set on the dashboard
  std::string version;  ///< e.g. "0.5.0"
  int protocol = 0;     ///< compare with kProtocolVersion
  std::vector<std::string> cameras;
  std::vector<std::string> warnings;
};

class OrionAlerts {
 public:
  /// A problem must last this long before it is shown, so short hiccups do not flicker.
  static constexpr int64_t kDebounceUs = 1'000'000;
  /// Clock synchronisation takes a few seconds after the coprocessor connects.
  static constexpr int64_t kSyncDebounceUs = 5'000'000;
  /// A coprocessor counts as gone when its heartbeat (1 Hz) stood still this long.
  static constexpr int64_t kDeviceTimeoutUs = 3'500'000;

  /// The cameras must outlive this object.
  explicit OrionAlerts(std::initializer_list<const OrionCamera*> cameras = {})
      : OrionAlerts{ntc::NetworkTableInstance::GetDefault(), cameras} {}

  /// @param group name of the dashboard entry: /SmartDashboard/<group>
  OrionAlerts(ntc::NetworkTableInstance inst, std::initializer_list<const OrionCamera*> cameras = {},
              std::string_view group = "Orion")
      : m_inst{inst}, m_cameras{cameras} {
    const std::string_view prefix = "/orion/devices/";
    m_devicesSub = ntc::MultiSubscriber{inst, {&prefix, 1}};
    auto table = inst.GetTable("SmartDashboard")->GetSubTable(group);
    m_typePub = table->GetStringTopic(".type").Publish();
    m_typePub.Set("Alerts");
    m_errorsPub = table->GetStringArrayTopic("errors").Publish();
    m_warningsPub = table->GetStringArrayTopic("warnings").Publish();
    m_infosPub = table->GetStringArrayTopic("infos").Publish();
    m_errorsPub.Set({});
    m_warningsPub.Set({});
    m_infosPub.Set({});
  }

  /// Watches one more camera; it must outlive this object.
  void AddCamera(const OrionCamera& camera) { m_cameras.push_back(&camera); }

  /// Call every robot loop, also while disabled. Does its work four times a second.
  void Update() { Update(NowMicros()); }
  void Update(int64_t nowMicros) {
    if (m_updated && nowMicros - m_lastUpdateUs < 250'000 && nowMicros >= m_lastUpdateUs) return;
    m_updated = true;
    m_lastUpdateUs = nowMicros;
    ReadDevices(nowMicros);
    m_seen.clear();
    std::vector<std::string> errors, warnings;
    Check(nowMicros, errors, warnings);
    std::erase_if(m_since, [this](const auto& e) { return !m_seen.count(e.first); });
    if (errors != m_errors) m_errorsPub.Set(m_errors = errors);
    if (warnings != m_warnings) m_warningsPub.Set(m_warnings = warnings);
  }

  const std::vector<std::string>& GetErrors() const { return m_errors; }
  const std::vector<std::string>& GetWarnings() const { return m_warnings; }
  /// The coprocessors that are alive, by id (as of the last Update).
  const std::vector<OrionDevice>& GetDevices() const { return m_devices; }

 private:
  struct Entry {
    ntc::StringSubscriber name, version;
    ntc::IntegerSubscriber protocol, heartbeat;
    ntc::StringArraySubscriber cameras, warnings;
    int64_t lastBeat = 0;
    int64_t beatUs = 0;
  };

  void ReadDevices(int64_t now) {
    auto root = m_inst.GetTable("orion/devices");
    for (const auto& id : root->GetSubTables()) {
      if (m_entries.count(id) || m_entries.size() >= 32) continue;
      auto t = root->GetSubTable(id);
      Entry& e = m_entries[id];
      e.name = t->GetStringTopic("name").Subscribe("");
      e.version = t->GetStringTopic("version").Subscribe("");
      e.protocol = t->GetIntegerTopic("protocol").Subscribe(0);
      e.heartbeat = t->GetIntegerTopic("heartbeat").Subscribe(0);
      e.cameras = t->GetStringArrayTopic("cameras").Subscribe({});
      e.warnings = t->GetStringArrayTopic("warnings").Subscribe({});
    }
    m_devices.clear();
    for (auto& [id, e] : m_entries) {
      if (const int64_t beat = e.heartbeat.Get(); beat != e.lastBeat) {
        e.lastBeat = beat;
        e.beatUs = now;
      }
      if (e.lastBeat == 0 || now - e.beatUs > kDeviceTimeoutUs) continue;
      m_devices.push_back({id, e.name.Get(), e.version.Get(), static_cast<int>(e.protocol.Get()),
                           e.cameras.Get(), e.warnings.Get()});
    }
  }

  // True once `text` has been reported in every check for `debounce`. Numbers are ignored: a warning
  // that counts something ("corrupt frames (57 total)") is the same problem while the count changes.
  // Digits in a name ("cam1", "rear-2") are kept: another camera is another problem.
  bool Lasting(const std::string& text, int64_t now, int64_t debounce) {
    std::string key;
    bool name = false;  // inside a word that began with a letter
    for (char c : text) {
      const bool digit = c >= '0' && c <= '9';
      const bool letter = (c >= 'a' && c <= 'z') || (c >= 'A' && c <= 'Z');
      name = letter || (name && (digit || c == '_' || c == '-'));
      if (!digit || name) key += c;
    }
    m_seen[key] = true;
    return now - m_since.try_emplace(std::move(key), now).first->second >= debounce;
  }

  void Check(int64_t now, std::vector<std::string>& errors, std::vector<std::string>& warnings) {
    auto report = [&](std::vector<std::string>& to, std::string text, int64_t debounce = kDebounceUs) {
      if (Lasting(text, now, debounce)) to.push_back(std::move(text));
    };
    const bool anyConnected =
        std::any_of(m_cameras.begin(), m_cameras.end(), [](const auto* c) { return c->IsConnected(); });
    if (m_devices.empty() && !anyConnected) {
      report(errors, "No Orion coprocessor is connected");
      return;
    }
    std::string names;
    for (const auto& d : m_devices)
      for (const auto& c : d.cameras) names += (names.empty() ? "" : ", ") + c;
    for (const auto* c : m_cameras) {
      const std::string label = "Camera '" + c->GetName() + "'";
      const bool listed = std::any_of(m_devices.begin(), m_devices.end(), [&](const auto& d) {
        return std::find(d.cameras.begin(), d.cameras.end(), c->GetName()) != d.cameras.end();
      });
      if (c->IsConnected()) {
        if (!listed)
          report(warnings, label + ": its coprocessor runs an older Orion Vision than this robot library", kSyncDebounceUs);
        if (!c->IsTimeSynced())
          report(warnings, label + ": clock not synchronised with the robot, measurements are ignored", kSyncDebounceUs);
      } else if (!c->IsEnabled()) {
        continue;  // paused by robot code
      } else if (listed) {
        report(errors, label + " is not delivering frames");
      } else {
        report(errors, "No camera is named '" + c->GetName() + "' (found: " + (names.empty() ? "none" : names) + ")");
      }
    }
    for (const auto& d : m_devices) {
      const std::string label = d.name.empty() ? d.id : d.name;
      if (d.protocol != kProtocolVersion)
        report(errors, "Coprocessor '" + label + "' (Orion " + d.version + ") does not match this robot library: update " +
                           (d.protocol > kProtocolVersion ? "the library" : "the coprocessor"));
      for (const auto& w : d.warnings) report(warnings, label + ": " + w);
    }
  }

  ntc::NetworkTableInstance m_inst;
  std::vector<const OrionCamera*> m_cameras;
  ntc::MultiSubscriber m_devicesSub;
  ntc::StringPublisher m_typePub;
  ntc::StringArrayPublisher m_errorsPub, m_warningsPub, m_infosPub;
  std::map<std::string, Entry, std::less<>> m_entries;
  std::vector<OrionDevice> m_devices;
  std::map<std::string, int64_t> m_since;  // problem (without its numbers) → first check that saw it
  std::map<std::string, bool> m_seen;      // problems of the current check
  std::vector<std::string> m_errors, m_warnings;
  bool m_updated = false;
  int64_t m_lastUpdateUs = 0;
};

}  // namespace orion
