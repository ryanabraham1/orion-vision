// config.json: schema-versioned, written atomically, survives corruption: a bad value costs only
// itself, a file that is not JSON at all is replaced by the newest backup that still loads.
#pragma once

#include <functional>
#include <map>
#include <mutex>
#include <string>
#include <vector>

#include "config/types.h"

namespace orion {

/// Removes from `j` every value `validate` (which throws ConfigError) rejects, as deep as possible:
/// a bad "recording.maxFps" costs only that key, not "recording". Returns the dropped paths with
/// the reason. `j` validates afterwards (an object that cannot be saved becomes {}).
std::vector<std::string> drop_invalid(json& j, const std::function<void(const json&)>& validate);

/// Brings a config.json of schema `from` (>= 0) up to ConfigStore::kSchemaVersion in place.
void migrate_config(json& j, int from);

class ConfigStore {
 public:
  static constexpr int kSchemaVersion = 1;

  explicit ConfigStore(std::string path);

  /// Backups of good configurations: config.json.bak-1 (newest) .. bak-<kBackups>. Rotated when a
  /// file that loaded cleanly differs from bak-1, so there is at most one per start.
  static constexpr int kBackups = 3;

  /// Load from disk. Never fails; load_warning() says what was lost, if anything:
  ///  - a value that does not validate is dropped (its default applies) and everything else is
  ///    kept; the original file is copied to `config.json.corrupt-<n>`;
  ///  - a file that is not a JSON object is moved to `config.json.corrupt-<n>` and the newest
  ///    backup that loads is used, else defaults;
  ///  - a file of another schema version is migrated (older) or read as far as it is understood
  ///    (newer, after a downgrade; the original is copied to `config.json.v<version>`).
  void load();
  std::string load_warning() const;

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
  /// Throws ConfigError when replace_all() would refuse `whole`.
  static void check(const json& whole) { parse_all(whole); }

  json to_json_locked_copy() const;
  bool save(std::string* err = nullptr);
  const std::string& path() const { return path_; }
  std::string last_save_error() const;

 private:
  static std::pair<Settings, std::map<std::string, CameraConfig>> parse_all(const json& whole);
  json serialize() const;
  bool save_locked(std::string* err);
  /// Reads `j` into settings_ / cameras_, dropping what does not validate; one line per loss.
  std::vector<std::string> load_lenient(json j);
  void rotate_backups(const std::string& text);

  std::string path_;
  mutable std::mutex mu_;
  Settings settings_;
  std::map<std::string, CameraConfig> cameras_;
  std::string load_warning_;
  std::string last_save_error_;
};

}  // namespace orion
