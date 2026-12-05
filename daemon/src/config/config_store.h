// config.json: schema-versioned, written atomically, survives corruption (backs up the bad file and
// starts from defaults).
#pragma once

#include <functional>
#include <map>
#include <mutex>
#include <string>

#include "config/types.h"

namespace orion {

class ConfigStore {
 public:
  static constexpr int kSchemaVersion = 1;

  explicit ConfigStore(std::string path);

  /// Load from disk. Never fails: a missing file gives defaults, a corrupt or unreadable one is
  /// renamed to `config.json.corrupt-<n>` and defaults are used (load_warning() says so).
  void load();
  const std::string& load_warning() const { return load_warning_; }

  Settings settings() const;
  std::map<std::string, CameraConfig> cameras() const;
  std::optional<CameraConfig> camera(const std::string& id) const;

  /// Mutations persist immediately. On a write failure the in-memory state is still updated,
  /// the previous file on disk stays intact, and false is returned with `err` set.
  bool set_settings(const Settings& s, std::string* err = nullptr);
  bool set_camera(const std::string& id, const CameraConfig& c, std::string* err = nullptr);
  bool remove_camera(const std::string& id, std::string* err = nullptr);
  /// Read-modify-write of one camera under the store lock, for background updates (the device
  /// identity a pipeline learns when it opens) that must neither undo a concurrent set_camera nor
  /// bring back a camera removed meanwhile. `fn` returns whether it changed anything; nothing is
  /// written when it did not or when the camera does not exist (both return true).
  bool update_camera(const std::string& id, const std::function<bool(CameraConfig&)>& fn, std::string* err = nullptr);
  bool replace_all(const json& whole, std::string* err = nullptr);   // import

  json to_json_locked_copy() const;
  bool save(std::string* err = nullptr);
  const std::string& path() const { return path_; }
  std::string last_save_error() const;

 private:
  json serialize() const;
  bool save_locked(std::string* err);

  std::string path_;
  mutable std::mutex mu_;
  Settings settings_;
  std::map<std::string, CameraConfig> cameras_;
  std::string load_warning_;
  std::string last_save_error_;
};

}  // namespace orion
