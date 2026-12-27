#include "pose/field_layout.h"

#include <unistd.h>

#include <cmath>

#include "core/fs.h"
#include "core/log.h"
#include "http/assets.h"

namespace orion {

static double jnum(const json& j, const char* k, const std::string& ctx) {
  auto it = j.find(k);
  if (it == j.end() || !it->is_number()) throw ConfigError(ctx + k + " must be a number");
  double v = it->get<double>();
  if (!std::isfinite(v) || std::fabs(v) > 1000) throw ConfigError(ctx + k + " out of range");
  return v;
}

FieldLayout parse_field_layout(const json& j, const std::string& name) {
  if (!j.is_object()) throw ConfigError("layout must be a JSON object");
  FieldLayout f;
  f.name = name;
  // WPILib 2027 renamed both keys when it moved the origin to the field centre.
  f.centered = j.contains("field-dimensions");
  const std::string tags = f.centered ? "field-tags" : "tags", field = f.centered ? "field-dimensions" : "field";
  if (!j.contains(tags) || !j[tags].is_array()) throw ConfigError("layout." + tags + " must be an array");
  if (j[tags].size() > 1024) throw ConfigError("layout has too many tags");
  if (!j.contains(field) || !j[field].is_object()) throw ConfigError("layout." + field + " must be an object");
  f.length_m = jnum(j[field], "length", field + ".");
  f.width_m = jnum(j[field], "width", field + ".");
  for (const auto& t : j[tags]) {
    if (!t.is_object() || !t.contains("ID") || !t["ID"].is_number_integer())
      throw ConfigError("each tag needs an integer ID");
    int id = t["ID"].get<int>();
    if (id < 0 || id > 4095) throw ConfigError("tag ID out of range");
    if (!t.contains("pose") || !t["pose"].is_object()) throw ConfigError("tag pose missing");
    const auto& p = t["pose"];
    if (!p.contains("translation") || !p.contains("rotation") || !p["rotation"].is_object() ||
        !p["rotation"].contains("quaternion"))
      throw ConfigError("tag pose needs translation and rotation.quaternion");
    const auto& tr = p["translation"];
    const auto& q = p["rotation"]["quaternion"];
    if (!tr.is_object() || !q.is_object()) throw ConfigError("bad tag pose");
    FieldTag ft;
    ft.id = id;
    ft.pose.t = {jnum(tr, "x", "translation."), jnum(tr, "y", "translation."), jnum(tr, "z", "translation.")};
    ft.q = {jnum(q, "W", "quaternion."), jnum(q, "X", "quaternion."), jnum(q, "Y", "quaternion."),
            jnum(q, "Z", "quaternion.")};
    double n = std::sqrt(ft.q.w * ft.q.w + ft.q.x * ft.q.x + ft.q.y * ft.q.y + ft.q.z * ft.q.z);
    if (n < 1e-6) throw ConfigError("zero quaternion for tag " + std::to_string(id));
    ft.pose.R = rot_from_quat(ft.q);
    if (f.index.count(id)) throw ConfigError("duplicate tag ID " + std::to_string(id));
    f.index[id] = f.tags.size();
    f.tags.push_back(ft);
  }
  return f;
}

json field_layout_to_wpilib_json(const FieldLayout& f) {
  json tags = json::array();
  for (const auto& t : f.tags)
    tags.push_back({{"ID", t.id},
                    {"pose",
                     {{"translation", {{"x", t.pose.t.x}, {"y", t.pose.t.y}, {"z", t.pose.t.z}}},
                      {"rotation", {{"quaternion", {{"W", t.q.w}, {"X", t.q.x}, {"Y", t.q.y}, {"Z", t.q.z}}}}}}}});
  const json size = {{"length", f.length_m}, {"width", f.width_m}};
  // WPILib 2027's reader requires the descriptive keys as well.
  if (f.centered)
    return {{"name", f.name}, {"season", ""}, {"game", ""}, {"program", "frc"}, {"field-dimensions", size}, {"field-tags", tags}};
  return {{"tags", tags}, {"field", size}};
}

FieldLayout with_other_origin(const FieldLayout& f) {
  // Half a turn about the vertical axis through the field centre: the same step in both directions.
  FieldLayout out = f;
  out.centered = !f.centered;
  for (auto& t : out.tags) {
    t.pose.t.x = f.length_m / 2 - t.pose.t.x;
    t.pose.t.y = f.width_m / 2 - t.pose.t.y;
    t.q = {-t.q.z, -t.q.y, t.q.x, t.q.w};   // (0, 0, 0, 1) * q
    t.pose.R = rot_from_quat(t.q);
  }
  return out;
}

json field_layout_to_api_json(const FieldLayout& f, bool with_tags) {
  json j = {{"name", f.name}, {"builtin", f.builtin}, {"fieldLengthM", f.length_m}, {"fieldWidthM", f.width_m},
            {"origin", f.centered ? "center" : "blue-corner"}, {"numTags", f.tags.size()}};
  if (with_tags) {
    json tags = json::array();
    for (const auto& t : f.tags) {
      double r, p, y;
      rpy_from_rot(t.pose.R, r, p, y);
      tags.push_back({{"id", t.id},
                      {"pose",
                       {{"x", t.pose.t.x}, {"y", t.pose.t.y}, {"z", t.pose.t.z}, {"rollDeg", rad2deg(r)},
                        {"pitchDeg", rad2deg(p)}, {"yawDeg", rad2deg(y)}}}});
    }
    j["tags"] = tags;
  }
  return j;
}

FieldLayoutStore::FieldLayoutStore(std::string dir) : dir_(std::move(dir)) {}

void FieldLayoutStore::load() {
  std::lock_guard lk(mu_);
  layouts_.clear();
  for (const auto& path : assets::list("fields/")) {
    std::string name = path.substr(7);
    if (name.size() > 5) name.resize(name.size() - 5);   // strip .json
    try {
      auto* data = assets::find(path);
      FieldLayout f = parse_field_layout(json::parse(*data), name);
      f.builtin = true;
      FieldLayout c = with_other_origin(f);
      c.name = name + "-centered";
      layouts_[c.name] = std::move(c);
      layouts_[name] = std::move(f);
    } catch (const std::exception& e) {
      log::error("builtin layout {} invalid: {}", name, e.what());
    }
  }
  fs::mkdirs(dir_);
  fs::cleanup_temp_files(dir_);
  for (const auto& n : fs::list_dir(dir_)) {
    if (n.size() < 6 || n.compare(n.size() - 5, 5, ".json") != 0) continue;
    std::string name = n.substr(0, n.size() - 5);
    if (layouts_.count(name)) continue;
    auto text = fs::read_file(dir_ + "/" + n, 4 << 20);
    try {
      if (!text) throw ConfigError("unreadable");
      layouts_[name] = parse_field_layout(json::parse(*text), name);
    } catch (const std::exception& e) {
      log::error("custom field layout {} ignored: {}", n, e.what());
    }
  }
}

std::vector<std::string> FieldLayoutStore::names() const {
  std::lock_guard lk(mu_);
  std::vector<std::string> out;
  for (const auto& [k, v] : layouts_) out.push_back(k);
  return out;
}

std::optional<FieldLayout> FieldLayoutStore::get(const std::string& name) const {
  std::lock_guard lk(mu_);
  auto it = layouts_.find(name);
  if (it == layouts_.end()) return std::nullopt;
  return it->second;
}

bool FieldLayoutStore::is_builtin(const std::string& name) const {
  std::lock_guard lk(mu_);
  auto it = layouts_.find(name);
  return it != layouts_.end() && it->second.builtin;
}

FieldLayout FieldLayoutStore::put(const std::string& name, const std::string& body) {
  if (!fs::safe_component(name) || name.size() > 100) throw ConfigError("invalid layout name");
  json j;
  try {
    j = json::parse(body);
  } catch (const std::exception& e) {
    throw ConfigError(std::string("invalid JSON: ") + e.what());
  }
  FieldLayout f = parse_field_layout(j, name);
  {
    std::lock_guard lk(mu_);
    auto it = layouts_.find(name);
    if (it != layouts_.end() && it->second.builtin) throw ConfigError("cannot overwrite builtin layout " + name +
                                                                                 (f.centered && !it->second.centered && layouts_.count(name + "-centered")
                                                                                      ? "; select " + name + "-centered, or rename the file"
                                                                                      : ""));
  }
  std::string err;
  if (!fs::atomic_write(dir_ + "/" + name + ".json", field_layout_to_wpilib_json(f).dump(2), &err))
    throw std::runtime_error("cannot save layout: " + err);
  std::lock_guard lk(mu_);
  layouts_[name] = f;
  return f;
}

bool FieldLayoutStore::remove(const std::string& name, std::string& err) {
  std::lock_guard lk(mu_);
  auto it = layouts_.find(name);
  if (it == layouts_.end()) {
    err = "not found";
    return false;
  }
  if (it->second.builtin) {
    err = "builtin";
    return false;
  }
  ::unlink((dir_ + "/" + name + ".json").c_str());
  layouts_.erase(it);
  return true;
}

static std::string tag_difference(const FieldLayout& active, const std::vector<double>& robot) {
  if (robot.size() < 2 || (robot.size() - 2) % 8 != 0) return "the layout sent by robot code is malformed";
  std::map<int, const double*> theirs;
  for (size_t i = 2; i < robot.size(); i += 8) theirs[int(robot[i])] = &robot[i];
  std::vector<std::string> diffs;
  for (const auto& t : active.tags) {
    auto it = theirs.find(t.id);
    if (it == theirs.end()) {
      diffs.push_back("tag " + std::to_string(t.id) + " is missing in robot code");
      continue;
    }
    const double* v = it->second;
    const double d = std::hypot(v[1] - t.pose.t.x, v[2] - t.pose.t.y, v[3] - t.pose.t.z);
    const double n = std::sqrt((v[4] * v[4] + v[5] * v[5] + v[6] * v[6] + v[7] * v[7]) *
                               (t.q.w * t.q.w + t.q.x * t.q.x + t.q.y * t.q.y + t.q.z * t.q.z));
    const double dot = n > 0 ? std::fabs(v[4] * t.q.w + v[5] * t.q.x + v[6] * t.q.y + v[7] * t.q.z) / n : 0;
    const double angle = rad2deg(2 * std::acos(std::min(1.0, dot)));
    // Written so that NaN counts as different.
    if (!(d <= 0.005)) diffs.push_back("tag " + std::to_string(t.id) + " is " + std::to_string(std::lround(d * 1000)) + " mm apart");
    else if (!(angle <= 0.5)) diffs.push_back("tag " + std::to_string(t.id) + " is turned by " + std::to_string(std::lround(angle)) + " degrees");
    theirs.erase(it);
  }
  for (const auto& [id, v] : theirs)
    if (!active.find(id)) diffs.push_back("tag " + std::to_string(id) + " is only in robot code");
  if (diffs.empty()) return "";
  std::string out = diffs[0];
  if (diffs.size() > 1) out += ", " + diffs[1];
  if (diffs.size() > 2) out += " and " + std::to_string(diffs.size() - 2) + " more";
  return out;
}

std::string field_layout_difference(const FieldLayout& active, const std::vector<double>& robot) {
  const std::string diff = tag_difference(active, robot);
  if (diff.empty() || active.tags.empty() || !tag_difference(with_other_origin(active), robot).empty()) return diff;
  return active.centered ? "robot code measures from the blue-side corner, this layout from the field centre"
                         : "robot code measures from the field centre (WPILib 2027), this layout from the blue-side corner";
}

}  // namespace orion
