#include "config/config_store.h"

#include <cstdio>

#include "core/fs.h"
#include "core/log.h"

namespace orion {

ConfigStore::ConfigStore(std::string path) : path_(std::move(path)) {}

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
  try {
    json j = json::parse(*text);
    if (!j.is_object()) throw ConfigError("root must be an object");
    int ver = j.value("schemaVersion", 0);
    if (ver != kSchemaVersion)
      throw ConfigError("unsupported schemaVersion " + std::to_string(ver));
    Settings s = settings_from_json(j.value("settings", json::object()));
    std::map<std::string, CameraConfig> cams;
    if (j.contains("cameras")) {
      if (!j["cameras"].is_object()) throw ConfigError("cameras must be an object");
      for (auto it = j["cameras"].begin(); it != j["cameras"].end(); ++it) {
        if (!valid_camera_id(it.key())) throw ConfigError("bad camera id " + it.key());
        cams[it.key()] = camera_config_from_json(it.value());
      }
    }
    settings_ = std::move(s);
    cameras_ = std::move(cams);
    log::info("loaded config {} ({} cameras)", path_, cameras_.size());
  } catch (const std::exception& e) {
    std::string backup;
    for (int n = 1; n < 1000; ++n) {
      backup = path_ + ".corrupt-" + std::to_string(n);
      if (!fs::exists(backup)) break;
    }
    std::rename(path_.c_str(), backup.c_str());
    load_warning_ = std::string("config.json was invalid (") + e.what() + "); moved to " + backup +
                    " and started from defaults";
    log::error("{}", load_warning_);
    settings_ = Settings{};
    cameras_.clear();
  }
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

bool ConfigStore::replace_all(const json& j, std::string* err) {
  // Validate fully before touching anything.
  if (!j.is_object() || j.value("schemaVersion", 0) != kSchemaVersion)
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
  std::lock_guard lk(mu_);
  settings_ = std::move(s);
  cameras_ = std::move(cams);
  return save_locked(err);
}

}  // namespace orion
