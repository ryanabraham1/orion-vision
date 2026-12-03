// WPILib AprilTagFieldLayout JSON (builtin 2025/2026 layouts are embedded in the binary).
#pragma once

#include <map>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include "config/types.h"
#include "pose/geometry.h"

namespace hyperion {

struct FieldTag {
  int id;
  Pose3 pose;   // field -> tag (WPILib tag frame)
  Quat q;       // original quaternion (for re-serialisation)
};

struct FieldLayout {
  std::string name;
  bool builtin = false;
  double length_m = 0, width_m = 0;
  std::vector<FieldTag> tags;
  std::map<int, size_t> index;   // id -> tags[i]
  const FieldTag* find(int id) const {
    auto it = index.find(id);
    return it == index.end() ? nullptr : &tags[it->second];
  }
};

/// Parse WPILib AprilTagFieldLayout JSON ({"tags":[{"ID":..,"pose":{"translation":{..},
/// "rotation":{"quaternion":{"W","X","Y","Z"}}}}],"field":{"length":..,"width":..}}). Throws ConfigError.
FieldLayout parse_field_layout(const json& j, const std::string& name);
json field_layout_to_wpilib_json(const FieldLayout& f);
/// API FieldLayout object (docs/API.md).
json field_layout_to_api_json(const FieldLayout& f, bool with_tags);

/// Builtin + custom layouts. Custom layouts are stored in <data>/fields/<name>.json.
class FieldLayoutStore {
 public:
  explicit FieldLayoutStore(std::string dir);
  void load();
  std::vector<std::string> names() const;
  std::optional<FieldLayout> get(const std::string& name) const;
  bool is_builtin(const std::string& name) const;
  /// Store a custom layout (throws ConfigError on invalid input / builtin name collision).
  FieldLayout put(const std::string& name, const std::string& body);
  bool remove(const std::string& name, std::string& err);
  static constexpr const char* kDefault = "2026-rebuilt-welded";

 private:
  std::string dir_;
  mutable std::mutex mu_;
  std::map<std::string, FieldLayout> layouts_;
};

}  // namespace hyperion
