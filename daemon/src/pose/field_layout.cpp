#include "pose/field_layout.h"

#include <unistd.h>

#include <cmath>

#include "core/fs.h"
#include "core/log.h"
#include "http/assets.h"

namespace hyperion {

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
  if (!j.contains("tags") || !j["tags"].is_array()) throw ConfigError("layout.tags must be an array");
  if (j["tags"].size() > 1024) throw ConfigError("layout has too many tags");
  if (!j.contains("field") || !j["field"].is_object()) throw ConfigError("layout.field must be an object");
  f.length_m = jnum(j["field"], "length", "field.");
  f.width_m = jnum(j["field"], "width", "field.");
  for (const auto& t : j["tags"]) {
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
  return {{"tags", tags}, {"field", {{"length", f.length_m}, {"width", f.width_m}}}};
}

json field_layout_to_api_json(const FieldLayout& f, bool with_tags) {
  json j = {{"name", f.name}, {"builtin", f.builtin}, {"fieldLengthM", f.length_m}, {"fieldWidthM", f.width_m},
            {"numTags", f.tags.size()}};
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
    if (it != layouts_.end() && it->second.builtin) throw ConfigError("cannot overwrite builtin layout " + name);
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

}  // namespace hyperion
