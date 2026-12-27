// WPILib field layout JSON (builtin 2025/2026 layouts are embedded in the binary).
#pragma once

#include <map>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include "config/types.h"
#include "pose/geometry.h"

namespace orion {

struct FieldTag {
  int id;
  Pose3 pose;   // field -> tag (WPILib tag frame)
  Quat q;       // original quaternion (for re-serialisation)
};

struct FieldLayout {
  std::string name;
  bool builtin = false;
  double length_m = 0, width_m = 0;
  /// The origin is the field centre, +x toward the blue wall (WPILib 2027's default), not the
  /// blue-side corner with +x toward the red wall.
  bool centered = false;
  std::vector<FieldTag> tags;
  std::map<int, size_t> index;   // id -> tags[i]
  const FieldTag* find(int id) const {
    auto it = index.find(id);
    return it == index.end() ? nullptr : &tags[it->second];
  }
  double min_x() const { return centered ? -length_m / 2 : 0; }
  double min_y() const { return centered ? -width_m / 2 : 0; }
};

/// Parse WPILib AprilTagFieldLayout JSON ({"tags":[{"ID":..,"pose":{"translation":{..},
/// "rotation":{"quaternion":{"W","X","Y","Z"}}}}],"field":{"length":..,"width":..}}), or a WPILib 2027
/// field ("field-tags" and "field-dimensions", with the origin at the field centre). Throws ConfigError.
FieldLayout parse_field_layout(const json& j, const std::string& name);
/// In the format of the WPILib version whose origin the layout uses, so that it parses to the same layout.
json field_layout_to_wpilib_json(const FieldLayout& f);
/// The same tags measured from the other origin.
FieldLayout with_other_origin(const FieldLayout& f);
/// API FieldLayout object (docs/API.md).
json field_layout_to_api_json(const FieldLayout& f, bool with_tags);

/// How a layout sent by robot code (/orion/robot/field_layout: length, width, then per tag id, x, y,
/// z, qw, qx, qy, qz) differs from `active`; "" when every tag agrees within 5 mm and 0.5 degrees.
std::string field_layout_difference(const FieldLayout& active, const std::vector<double>& robot);

/// Builtin + custom layouts. Every builtin layout also exists as "<name>-centered". Custom layouts are stored in <data>/fields/<name>.json.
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

}  // namespace orion
