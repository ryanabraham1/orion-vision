#include "config/config_store.h"

#include <algorithm>
#include <cstdio>

#include "core/fs.h"
#include "core/log.h"

namespace orion {

ConfigStore::ConfigStore(std::string path) : path_(std::move(path)) {}

namespace {

std::string free_name(const std::string& base) {
  std::string name;
  for (int n = 1; n < 1000; ++n) {
    name = base + std::to_string(n);
    if (!fs::exists(name)) break;
  }
  return name;
}

// Tries the value alone first ({"a": {"b": v}} for path a.b): fields validate independently, so
// what is rejected alone is what has to go.
void drop_invalid_at(json& obj, const std::string& path, const std::function<void(const json&)>& check,
                     std::vector<std::string>& dropped) {
  std::vector<std::string> keys;
  for (auto it = obj.begin(); it != obj.end(); ++it) keys.push_back(it.key());
  for (const auto& k : keys) {
    std::string why;
    try {
      check(json{{k, obj[k]}});
      continue;
    } catch (const std::exception& e) {
      why = e.what();
    }
    const std::string full = path.empty() ? k : path + "." + k;
    if (obj[k].is_object()) {
      const size_t before = dropped.size();
      drop_invalid_at(obj[k], full, [&](const json& inner) { check(json{{k, inner}}); }, dropped);
      try {
        check(json{{k, obj[k]}});
        if (dropped.size() > before) continue;
      } catch (const std::exception& e) {
        why = e.what();
      }
    }
    obj.erase(k);
    dropped.push_back(full + " (" + why + ")");
  }
}

}  // namespace

std::vector<std::string> drop_invalid(json& j, const std::function<void(const json&)>& validate) {
  std::vector<std::string> dropped;
  if (!j.is_object()) {
    dropped.push_back("everything (not an object)");
    j = json::object();
    return dropped;
  }
  try {
    validate(j);
    return dropped;
  } catch (const std::exception&) {
  }
  drop_invalid_at(j, "", validate, dropped);
  try {
    validate(j);
  } catch (const std::exception& e) {   // values that are only wrong together
    dropped.push_back(std::string("everything (") + e.what() + ")");
    j = json::object();
  }
  return dropped;
}

void migrate_config(json& j, int from) {
  // One step per schema version, oldest first; each step turns version v into v + 1. There is only
  // version 1 so far; a file without a schemaVersion (0) has the same layout.
  if (from < ConfigStore::kSchemaVersion) j["schemaVersion"] = ConfigStore::kSchemaVersion;
}

std::vector<std::string> ConfigStore::load_lenient(json j) {
  std::vector<std::string> lost;
  json sj = j.contains("settings") ? j["settings"] : json::object();
  for (auto& d : drop_invalid(sj, [](const json& v) { settings_from_json(v); })) lost.push_back("settings: " + d);
  settings_ = settings_from_json(sj);
  if (!j.contains("cameras")) return lost;
  if (!j["cameras"].is_object()) {
    lost.push_back("cameras (not an object)");
    return lost;
  }
  for (auto it = j["cameras"].begin(); it != j["cameras"].end(); ++it) {
    if (!valid_camera_id(it.key())) {
      lost.push_back("camera '" + it.key().substr(0, 64) + "' (bad id)");
      continue;
    }
    json cj = it.value();
    auto dropped = drop_invalid(cj, [](const json& v) { camera_config_from_json(v); });
    for (auto& d : dropped) lost.push_back("camera " + it.key() + ": " + d);
    // Without this it would become "cam0", which another camera may have.
    if (!dropped.empty() && !cj.contains("nickname")) cj["nickname"] = "restored" + std::to_string(cameras_.size());
    cameras_[it.key()] = camera_config_from_json(cj);
  }
  return lost;
}

void ConfigStore::rotate_backups(const std::string& text) {
  auto name = [&](int n) { return path_ + ".bak-" + std::to_string(n); };
  auto newest = fs::read_file(name(1));
  if (newest && *newest == text) return;
  for (int n = kBackups; n > 1; --n) std::rename(name(n - 1).c_str(), name(n).c_str());
  std::string err;
  if (!fs::atomic_write(name(1), text, &err)) log::warn("cannot back up the configuration: {}", err);
}

void ConfigStore::load() {
  std::lock_guard lk(mu_);
  auto dir = path_.substr(0, path_.find_last_of('/'));
  fs::cleanup_temp_files(dir);
  settings_ = Settings{};
  cameras_.clear();
  load_warning_.clear();
  auto text = fs::read_file(path_);
  if (!text) {
    if (fs::exists(path_)) load_warning_ = "config.json unreadable; using defaults";
    else log::info("no config at {}, starting from defaults", path_);
    if (!load_warning_.empty()) log::error("{}", load_warning_);
    return;
  }
  json j = json::parse(*text, nullptr, false);
  if (!j.is_object()) {   // also when the parse failed: truncated, garbage, empty
    const std::string backup = free_name(path_ + ".corrupt-");
    std::rename(path_.c_str(), backup.c_str());
    load_warning_ = "config.json was not readable JSON; moved to " + backup;
    for (int n = 1; n <= kBackups; ++n) {
      const std::string bak = path_ + ".bak-" + std::to_string(n);
      auto bt = fs::read_file(bak);
      if (!bt) continue;
      json bj = json::parse(*bt, nullptr, false);
      if (!bj.is_object()) continue;
      load_lenient(std::move(bj));
      load_warning_ += " and the backup " + bak + " was loaded: changes made since it was written are lost";
      log::error("{}", load_warning_);
      save_locked(nullptr);
      return;
    }
    load_warning_ += " and started from defaults (no usable backup)";
    log::error("{}", load_warning_);
    return;
  }
  const json ver = j.contains("schemaVersion") ? j["schemaVersion"] : json(0);
  const int version = ver.is_number_integer() ? int(std::clamp<int64_t>(ver.get<int64_t>(), 0, 1'000'000)) : 0;
  if (version > kSchemaVersion) {
    const std::string keep = path_ + ".v" + std::to_string(version);
    fs::atomic_write(keep, *text);
    load_warning_ = "config.json was written by a newer Orion Vision (schema " + std::to_string(version) + ", this is " +
                    std::to_string(kSchemaVersion) + "); settings this version does not know are ignored, original kept as " +
                    keep;
  } else {
    if (version < kSchemaVersion) log::info("migrating config.json from schema {} to {}", version, kSchemaVersion);
    migrate_config(j, version);
  }
  const auto lost = load_lenient(std::move(j));
  if (!lost.empty()) {
    const std::string backup = free_name(path_ + ".corrupt-");
    fs::atomic_write(backup, *text);
    std::string list;
    for (size_t i = 0; i < lost.size() && i < 8; ++i) list += (i ? "; " : "") + lost[i];
    if (lost.size() > 8) list += "; and " + std::to_string(lost.size() - 8) + " more";
    load_warning_ += (load_warning_.empty() ? "" : ". ") + std::string("config.json had invalid values, reset to their defaults: ") +
                     list + ". Check these settings; the original file is " + backup;
  }
  if (!load_warning_.empty()) log::error("{}", load_warning_);
  if (!lost.empty() || version != kSchemaVersion) save_locked(nullptr);
  else rotate_backups(*text);
  log::info("loaded config {} ({} cameras)", path_, cameras_.size());
}

std::string ConfigStore::load_warning() const {
  std::lock_guard lk(mu_);
  return load_warning_;
}

Settings ConfigStore::settings() const {
  std::lock_guard lk(mu_);
  return settings_;
}

std::map<std::string, CameraConfig> ConfigStore::cameras() const {
  std::lock_guard lk(mu_);
  return cameras_;
}

std::optional<CameraConfig> ConfigStore::camera(const std::string& id) const {
  std::lock_guard lk(mu_);
  auto it = cameras_.find(id);
  if (it == cameras_.end()) return std::nullopt;
  return it->second;
}

json ConfigStore::serialize() const {
  json cams = json::object();
  for (const auto& [id, c] : cameras_) cams[id] = to_json(c);
  return {{"schemaVersion", kSchemaVersion}, {"settings", to_json(settings_)}, {"cameras", cams}};
}

json ConfigStore::to_json_locked_copy() const {
  std::lock_guard lk(mu_);
  return serialize();
}

bool ConfigStore::save_locked(std::string* err) {
  std::string e;
  bool ok = fs::atomic_write(path_, serialize().dump(2) + "\n", &e);
  if (!ok) {
    last_save_error_ = e;
    log::error("saving {} failed: {}", path_, e);
    if (err) *err = e;
  } else {
    last_save_error_.clear();
  }
  return ok;
}

bool ConfigStore::save(std::string* err) {
  std::lock_guard lk(mu_);
  return save_locked(err);
}

std::string ConfigStore::last_save_error() const {
  std::lock_guard lk(mu_);
  return last_save_error_;
}

bool ConfigStore::set_settings(const Settings& s, std::string* err) {
  std::lock_guard lk(mu_);
  settings_ = s;
  return save_locked(err);
}

bool ConfigStore::set_camera(const std::string& id, const CameraConfig& c, std::string* err) {
  std::lock_guard lk(mu_);
  cameras_[id] = c;
  return save_locked(err);
}

bool ConfigStore::remove_camera(const std::string& id, std::string* err) {
  std::lock_guard lk(mu_);
  cameras_.erase(id);
  return save_locked(err);
}

bool ConfigStore::update_camera(const std::string& id, const std::function<bool(CameraConfig&)>& fn,
                                std::string* err) {
  std::lock_guard lk(mu_);
  auto it = cameras_.find(id);
  if (it == cameras_.end()) return true;
  CameraConfig c = it->second;
  if (!fn(c)) return true;
  it->second = std::move(c);
  return save_locked(err);
}

std::pair<Settings, std::map<std::string, CameraConfig>> ConfigStore::parse_all(const json& j) {
  if (!j.is_object() || !j.contains("schemaVersion") || !j["schemaVersion"].is_number_integer() ||
      j["schemaVersion"] != kSchemaVersion)
    throw ConfigError("config: missing or unsupported schemaVersion");
  Settings s = settings_from_json(j.value("settings", json::object()));
  std::map<std::string, CameraConfig> cams;
  if (j.contains("cameras")) {
    if (!j["cameras"].is_object()) throw ConfigError("cameras must be an object");
    for (auto it = j["cameras"].begin(); it != j["cameras"].end(); ++it) {
      if (!valid_camera_id(it.key())) throw ConfigError("bad camera id " + it.key());
      cams[it.key()] = camera_config_from_json(it.value());
    }
  }
  return {std::move(s), std::move(cams)};
}

bool ConfigStore::replace_all(const json& j, std::string* err) {
  auto [s, cams] = parse_all(j);   // fully, before touching anything
  std::lock_guard lk(mu_);
  settings_ = std::move(s);
  cameras_ = std::move(cams);
  load_warning_.clear();   // whatever was lost at startup is replaced now
  return save_locked(err);
}

}  // namespace orion
