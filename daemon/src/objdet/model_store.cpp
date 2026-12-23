#include "objdet/model_store.h"

#include <sys/stat.h>
#include <unistd.h>

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstring>
#include <map>

#include "config/types.h"
#include "core/fs.h"

namespace orion::objdet {

namespace {

std::string lower(std::string s) {
  for (char& c : s) c = char(std::tolower(static_cast<unsigned char>(c)));
  return s;
}

bool all_digits(const std::string& s) {
  return !s.empty() && std::all_of(s.begin(), s.end(), [](unsigned char c) { return std::isdigit(c); });
}

std::vector<std::string> split(const std::string& s, char sep) {
  std::vector<std::string> out;
  size_t p = 0;
  for (;;) {
    size_t e = s.find(sep, p);
    if (e == std::string::npos) {
      out.push_back(s.substr(p));
      return out;
    }
    out.push_back(s.substr(p, e - p));
    p = e + 1;
  }
}

std::string trim(const std::string& s) {
  size_t a = 0, b = s.size();
  while (a < b && std::isspace(static_cast<unsigned char>(s[a]))) ++a;
  while (b > a && std::isspace(static_cast<unsigned char>(s[b - 1]))) --b;
  return s.substr(a, b - a);
}

bool valid_label(const std::string& l) {
  if (l.empty() || l.size() > 64) return false;
  for (unsigned char c : l)
    if (c < 0x20 || c == 0x7f) return false;
  return true;
}

json geometry_json(const ClassGeometry& g) {
  auto v = [](const std::optional<double>& o) { return o ? json(*o) : json(nullptr); };
  return {{"widthM", v(g.width_m)}, {"heightM", v(g.height_m)}, {"centerHeightM", v(g.center_height_m)}};
}

std::optional<double> geometry_field(const json& j, const char* key, bool allow_zero, const std::string& ctx) {
  auto it = j.find(key);
  if (it == j.end() || it->is_null()) return std::nullopt;
  if (!it->is_number()) throw ModelError(400, "invalid", ctx + key + ": must be a number or null");
  const double d = it->get<double>();
  if (!std::isfinite(d) || d < 0 || d > 10 || (!allow_zero && d == 0))
    throw ModelError(400, "invalid", ctx + key + (allow_zero ? ": must be in [0, 10] metres" : ": must be in (0, 10] metres"));
  return d;
}

ClassGeometry geometry_from_json(const json& j, const std::string& ctx) {
  if (!j.is_object()) throw ModelError(400, "invalid", ctx.substr(0, ctx.size() - 1) + ": must be an object");
  for (auto it = j.begin(); it != j.end(); ++it)
    if (it.key() != "widthM" && it.key() != "heightM" && it.key() != "centerHeightM")
      throw ModelError(400, "invalid", ctx + it.key() + ": unknown field");
  ClassGeometry g;
  g.width_m = geometry_field(j, "widthM", false, ctx);
  g.height_m = geometry_field(j, "heightM", false, ctx);
  g.center_height_m = geometry_field(j, "centerHeightM", true, ctx);
  return g;
}

uint64_t le64(const std::string& b, size_t at) {
  uint64_t v = 0;
  for (int i = 7; i >= 0; --i) v = (v << 8) | uint8_t(b[at + size_t(i)]);
  return v;
}

}  // namespace

std::string normalize_yolo_version(const std::string& v) {
  std::string s = lower(trim(v));
  if (s.rfind("yolo", 0) != 0) return "";
  s = s.substr(4);
  if (!s.empty() && s[0] == 'v') s = s.substr(1);
  size_t d = 0;
  while (d < s.size() && std::isdigit(static_cast<unsigned char>(s[d]))) ++d;
  const std::string num = s.substr(0, d);
  for (size_t i = d; i < s.size(); ++i)
    if (std::string("nsmlx").find(s[i]) == std::string::npos) return "";
  if (num == "5") return "yolov5";
  if (num == "8") return "yolov8";
  if (num == "11") return "yolo11";
  return "";
}

std::string sanitize_model_id(const std::string& s) {
  std::string out;
  for (unsigned char c : s) {
    if (out.size() >= 64) break;
    out.push_back(std::isalnum(c) || c == '.' || c == '_' || c == '-' ? char(c) : '_');
  }
  while (!out.empty() && out[0] == '.') out.erase(0, 1);
  return out;
}

bool valid_model_id(const std::string& s) {
  if (s.empty() || s.size() > 64 || s[0] == '.') return false;
  for (unsigned char c : s)
    if (!(std::isalnum(c) || c == '.' || c == '_' || c == '-')) return false;
  return true;
}

std::vector<std::string> parse_labels_text(const std::string& text) {
  std::vector<std::string> out;
  for (const auto& line : split(text, '\n')) {
    const std::string l = trim(line);
    if (!l.empty()) out.push_back(l);
  }
  return out;
}

ModelFileName parse_model_filename(const std::string& filename) {
  ModelFileName r;
  std::string name = filename;
  if (size_t s = name.find_last_of("/\\"); s != std::string::npos) name = name.substr(s + 1);
  std::string stem = name;
  if (stem.size() > 5 && lower(stem.substr(stem.size() - 5)) == ".rknn") stem = stem.substr(0, stem.size() - 5);
  r.base = stem;

  // PhotonVision's export: <nickname>-RKNN-<VERSION>-<W>x<H>-<label>_<label>...<random digits>
  const std::string low = lower(stem);
  if (size_t k = low.find("-rknn-"); k != std::string::npos && k > 0) {
    const std::string rest = stem.substr(k + 6);
    const size_t d1 = rest.find('-');
    if (d1 != std::string::npos) {
      const std::string ver = normalize_yolo_version(rest.substr(0, d1));
      const size_t d2 = rest.find('-', d1 + 1);
      const std::string size = rest.substr(d1 + 1, d2 == std::string::npos ? std::string::npos : d2 - d1 - 1);
      const size_t x = lower(size).find('x');
      if (!ver.empty() && x != std::string::npos && all_digits(size.substr(0, x)) && all_digits(size.substr(x + 1)) &&
          size.size() <= 11) {
        r.matched = true;
        r.base = stem.substr(0, k);
        r.version = ver;
        r.width = std::atoi(size.substr(0, x).c_str());
        r.height = std::atoi(size.substr(x + 1).c_str());
        if (d2 != std::string::npos) {
          std::string labels = rest.substr(d2 + 1);
          // Files.createTempFile puts a random number between the name and the extension.
          size_t e = labels.size();
          while (e > 0 && std::isdigit(static_cast<unsigned char>(labels[e - 1]))) --e;
          if (labels.size() - e >= 6) labels.resize(e);
          for (const auto& l : split(labels, '_'))
            if (!l.empty()) r.labels.push_back(l);
        }
        return r;
      }
    }
  }
  // PhotonVision 2025: <name>-<W>-<H>-<yolov8n>
  const auto parts = split(stem, '-');
  if (parts.size() >= 4) {
    const size_t n = parts.size();
    const std::string ver = normalize_yolo_version(parts[n - 1]);
    if (!ver.empty() && all_digits(parts[n - 2]) && all_digits(parts[n - 3]) && parts[n - 2].size() <= 5 &&
        parts[n - 3].size() <= 5) {
      r.matched = true;
      r.version = ver;
      r.width = std::atoi(parts[n - 3].c_str());
      r.height = std::atoi(parts[n - 2].c_str());
      r.base.clear();
      for (size_t i = 0; i + 3 < n; ++i) r.base += (i ? "-" : "") + parts[i];
      return r;
    }
  }
  // Neither convention, but a name such as "fuelV1-yolo11n" still says the version: take it from
  // any '-' / '_' / '.' separated part (the id stays the whole name).
  std::string word;
  for (size_t i = 0; i <= stem.size(); ++i) {
    const char ch = i < stem.size() ? stem[i] : '-';
    if (ch == '-' || ch == '_' || ch == '.') {
      if (const std::string ver = normalize_yolo_version(word); !ver.empty()) r.version = ver;
      word.clear();
    } else {
      word += ch;
    }
  }
  return r;
}

RknnFileInfo inspect_rknn(const std::string& b) {
  RknnFileInfo info;
  if (b.size() < 64 || std::memcmp(b.data(), "RKNN", 4) != 0) return info;
  info.is_rknn = true;
  // 64-byte header: magic, format version (u64 at 8), length of the model blob (u64 at 16). After
  // the blob: u64 length + a JSON description of the graph's tensors (toolkit 1.x and 2.x).
  const uint64_t model_len = le64(b, 16);
  if (model_len > b.size() || 64 + model_len + 8 > b.size()) return info;
  const size_t at = 64 + size_t(model_len);
  const uint64_t json_len = le64(b, at);
  if (json_len == 0 || json_len > b.size() - at - 8) return info;
  const char* js = b.data() + at + 8;
  const json j = json::parse(js, js + json_len, nullptr, false);
  if (j.is_discarded() || !j.is_object()) return info;
  try {
    if (auto tp = j.find("target_platform"); tp != j.end() && tp->is_array() && !tp->empty() && (*tp)[0].is_string())
      info.target_platform = lower((*tp)[0].get<std::string>());
    if (auto v = j.find("version"); v != j.end() && v->is_string()) info.toolkit_version = v->get<std::string>();
    std::map<int, std::vector<int>> sizes;
    for (const auto& t : j.at("norm_tensor")) {
      std::vector<int> dims;
      for (const auto& d : t.at("size")) dims.push_back(d.get<int>());
      sizes[t.at("tensor_id").get<int>()] = dims;
    }
    std::map<int, std::vector<int>> ins, outs;
    for (const auto& g : j.at("graph")) {
      if (g.value("right", "") != "norm_tensor") continue;
      const auto it = sizes.find(g.at("right_tensor_id").get<int>());
      if (it == sizes.end()) continue;
      const std::string left = g.value("left", "");
      if (left == "input") ins[g.at("left_tensor_id").get<int>()] = it->second;
      else if (left == "output") outs[g.at("left_tensor_id").get<int>()] = it->second;
    }
    if (ins.size() != 1 || outs.empty()) return info;
    const auto& in = ins.begin()->second;
    if (in.size() != 4) return info;
    if (in[1] == 1 || in[1] == 3) {
      info.in_c = in[1];
      info.in_h = in[2];
      info.in_w = in[3];
    } else {
      info.in_h = in[1];
      info.in_w = in[2];
      info.in_c = in[3];
    }
    for (const auto& [idx, dims] : outs) info.outputs.push_back(tensor_shape(dims, TensorFormat::NCHW));
    info.described = info.in_w > 0 && info.in_h > 0;
  } catch (const json::exception&) {
    info.outputs.clear();
    info.described = false;
  }
  return info;
}

ModelStore::ModelStore(std::string dir) : dir_(std::move(dir)) {
  fs::mkdirs(dir_);
  fs::cleanup_temp_files(dir_);
}

std::string ModelStore::file_path(const std::string& id) const { return dir_ + "/" + id + ".rknn"; }

uint64_t ModelStore::generation() const {
  std::lock_guard lk(mu_);
  return gen_;
}

std::optional<ModelMeta> ModelStore::load_locked(const std::string& id) const {
  if (!valid_model_id(id)) return std::nullopt;
  struct stat st;
  if (::stat(file_path(id).c_str(), &st) != 0 || !S_ISREG(st.st_mode)) return std::nullopt;
  ModelMeta m;
  m.id = id;
  m.name = id;
  m.size_bytes = int64_t(st.st_size);
  m.file_stamp = (int64_t(st.st_mtim.tv_sec) * 1000000000 + st.st_mtim.tv_nsec) ^ (int64_t(st.st_size) << 40) ^
                 int64_t(st.st_ino);
  if (auto text = fs::read_file(dir_ + "/" + id + ".json", 1u << 20)) {
    const json j = json::parse(*text, nullptr, false);
    if (j.is_object()) {
      try {
        m.name = j.value("name", id);
        m.version = normalize_yolo_version(j.value("version", ""));
        m.width = j.value("width", 0);
        m.height = j.value("height", 0);
        m.revision = j.value("revision", int64_t(0));
        if (auto l = j.find("labels"); l != j.end() && l->is_array())
          for (const auto& e : *l)
            if (e.is_string()) m.labels.push_back(e.get<std::string>());
        if (auto c = j.find("classes"); c != j.end() && c->is_array())
          for (const auto& e : *c) {
            try {
              m.classes.push_back(geometry_from_json(e, "classes."));
            } catch (const ModelError&) {
              m.classes.push_back({});
            }
          }
      } catch (const json::exception&) {
      }
    }
  }
  if (m.version.empty()) {
    // A model file dropped into the directory by hand: go by its name.
    const ModelFileName fn = parse_model_filename(id + ".rknn");
    m.version = fn.version.empty() ? "yolov8" : fn.version;
    if (!m.width) m.width = fn.width;
    if (!m.height) m.height = fn.height;
    if (m.labels.empty()) {
      if (auto t = fs::read_file(dir_ + "/" + id + "-labels.txt", 1u << 20)) m.labels = parse_labels_text(*t);
      else m.labels = fn.labels;
    }
  }
  m.classes.resize(m.labels.size());
  return m;
}

void ModelStore::save_locked(ModelMeta& m) {
  ++m.revision;
  json classes = json::array();
  for (const auto& g : m.classes) classes.push_back(geometry_json(g));
  const json j = {{"id", m.id},         {"name", m.name},     {"version", m.version}, {"width", m.width},
                  {"height", m.height}, {"labels", m.labels}, {"classes", classes},   {"revision", m.revision}};
  std::string err;
  if (!fs::atomic_write(dir_ + "/" + m.id + ".json", dump_json(j, 2) + "\n", &err))
    throw ModelError(507, "storage", "cannot write the model's metadata: " + err);
  ++gen_;
}

std::vector<ModelMeta> ModelStore::list() const {
  std::lock_guard lk(mu_);
  std::vector<ModelMeta> out;
  for (const auto& f : fs::list_dir(dir_)) {
    if (f.size() <= 5 || f.substr(f.size() - 5) != ".rknn") continue;
    if (auto m = load_locked(f.substr(0, f.size() - 5))) out.push_back(std::move(*m));
  }
  return out;
}

std::optional<ModelMeta> ModelStore::get(const std::string& id) const {
  std::lock_guard lk(mu_);
  return load_locked(id);
}

ModelMeta ModelStore::add(const Upload& up, const std::string& data) {
  if (!fs::safe_component(up.filename) || up.filename.size() <= 5 ||
      lower(up.filename.substr(up.filename.size() - 5)) != ".rknn")
    throw ModelError(400, "invalid", "filename must be a file name ending in .rknn");
  const RknnFileInfo info = inspect_rknn(data);
  const bool mock = allow_mock_.load() && data.rfind("MOCKRKNN", 0) == 0;
  if (!info.is_rknn && !mock)
    throw ModelError(400, "invalid",
                     "this is not an RKNN model (the file does not start with the RKNN header). Convert the model "
                     "for RK3588 first, as for PhotonVision (docs/OBJECT_DETECTION.md)");
  if (!info.target_platform.empty() && info.target_platform != "rk3588")
    throw ModelError(400, "invalid",
                     "this model was converted for " + info.target_platform + "; the Orange Pi 5 needs a model "
                     "converted for rk3588");
  const ModelFileName fn = parse_model_filename(up.filename);

  ModelMeta m;
  m.id = sanitize_model_id(fn.base);
  if (!valid_model_id(m.id)) throw ModelError(400, "invalid", "cannot make a model id from the file name");
  m.name = trim(up.name).empty() ? fn.base : trim(up.name);
  if (m.name.size() > 64) throw ModelError(400, "invalid", "name: longer than 64 characters");

  YoloLayout layout;
  std::string layout_err;
  const bool have_layout = info.described && detect_layout(info.outputs, info.in_w, info.in_h, layout, layout_err);
  if (info.described && !have_layout) throw ModelError(400, "invalid", layout_err);
  if (!up.version.empty()) {
    m.version = normalize_yolo_version(up.version);
    if (m.version.empty()) throw ModelError(400, "invalid", "version: must be yolov5, yolov8 or yolo11");
  } else if (!fn.version.empty()) {
    m.version = fn.version;
  } else if (have_layout) {
    m.version = layout.kind == YoloLayout::Kind::V5 ? "yolov5" : "yolov8";
  } else {
    throw ModelError(400, "invalid",
                     "cannot tell the YOLO version from the file name; pass version=yolov5, yolov8 or yolo11");
  }
  m.width = up.width > 0 ? up.width : fn.width > 0 ? fn.width : info.in_w;
  m.height = up.height > 0 ? up.height : fn.height > 0 ? fn.height : info.in_h;
  if (m.width < 0 || m.width > 4096 || m.height < 0 || m.height > 4096)
    throw ModelError(400, "invalid", "width / height: must be in [1, 4096]");
  if (up.has_labels) {
    for (const auto& l : split(up.labels_csv, ',')) {
      const std::string t = trim(l);
      if (!t.empty()) m.labels.push_back(t);
    }
  } else {
    m.labels = fn.labels;
  }
  if (m.labels.size() > 1024) throw ModelError(400, "invalid", "labels: too many");
  for (const auto& l : m.labels)
    if (!valid_label(l)) throw ModelError(400, "invalid", "labels: each must be 1 to 64 printable characters");
  m.classes.resize(m.labels.size());

  std::lock_guard lk(mu_);
  if (auto old = load_locked(m.id)) {
    if (!up.replace)
      throw ModelError(409, "conflict", "a model with the id '" + m.id + "' already exists (replace=1 overwrites it)");
    // Keep the object sizes of labels that are still there.
    for (size_t i = 0; i < m.labels.size(); ++i)
      for (size_t k = 0; k < old->labels.size() && k < old->classes.size(); ++k)
        if (old->labels[k] == m.labels[i]) m.classes[i] = old->classes[k];
    m.revision = old->revision;
  }
  std::string err;
  if (!fs::atomic_write(file_path(m.id), data, &err))
    throw ModelError(507, "storage", "cannot write the model: " + err);
  m.size_bytes = int64_t(data.size());
  save_locked(m);
  return m;
}

ModelMeta ModelStore::update(const std::string& id, const json& patch) {
  if (!patch.is_object()) throw ModelError(400, "invalid", "body: must be an object");
  std::lock_guard lk(mu_);
  auto cur = load_locked(id);
  if (!cur) throw ModelError(404, "not_found", "unknown model");
  ModelMeta m = *cur;
  for (auto it = patch.begin(); it != patch.end(); ++it)
    if (it.key() != "name" && it.key() != "version" && it.key() != "labels" && it.key() != "classes")
      throw ModelError(400, "invalid", it.key() + ": cannot be changed");
  if (auto n = patch.find("name"); n != patch.end()) {
    if (!n->is_string()) throw ModelError(400, "invalid", "name: must be a string");
    m.name = trim(n->get<std::string>());
    if (m.name.empty() || m.name.size() > 64) throw ModelError(400, "invalid", "name: must be 1 to 64 characters");
  }
  if (auto v = patch.find("version"); v != patch.end()) {
    if (!v->is_string()) throw ModelError(400, "invalid", "version: must be a string");
    m.version = normalize_yolo_version(v->get<std::string>());
    if (m.version.empty()) throw ModelError(400, "invalid", "version: must be yolov5, yolov8 or yolo11");
  }
  if (auto l = patch.find("labels"); l != patch.end()) {
    if (!l->is_array() || l->size() > 1024) throw ModelError(400, "invalid", "labels: must be an array of strings");
    std::vector<std::string> labels;
    for (const auto& e : *l) {
      if (!e.is_string() || !valid_label(trim(e.get<std::string>())))
        throw ModelError(400, "invalid", "labels: each must be 1 to 64 printable characters");
      labels.push_back(trim(e.get<std::string>()));
    }
    // Sizes follow their label: by name where it still exists, else by position.
    std::vector<ClassGeometry> classes(labels.size());
    for (size_t i = 0; i < labels.size(); ++i) {
      bool found = false;
      for (size_t k = 0; k < m.labels.size() && !found; ++k)
        if (m.labels[k] == labels[i]) {
          classes[i] = m.classes[k];
          found = true;
        }
      if (!found && i < m.classes.size() && (i >= m.labels.size() ||
                                             std::find(labels.begin(), labels.end(), m.labels[i]) == labels.end()))
        classes[i] = m.classes[i];
    }
    m.labels = std::move(labels);
    m.classes = std::move(classes);
  }
  if (auto c = patch.find("classes"); c != patch.end()) {
    if (!c->is_array() || c->size() != m.labels.size())
      throw ModelError(400, "invalid", "classes: must have one entry per label (" + std::to_string(m.labels.size()) + ")");
    for (size_t i = 0; i < c->size(); ++i)
      m.classes[i] = geometry_from_json((*c)[i], "classes[" + std::to_string(i) + "].");
  }
  save_locked(m);
  return m;
}

void ModelStore::remove(const std::string& id) {
  std::lock_guard lk(mu_);
  if (!load_locked(id)) throw ModelError(404, "not_found", "unknown model");
  ::unlink(file_path(id).c_str());
  ::unlink((dir_ + "/" + id + ".json").c_str());
  ++gen_;
}

json ModelStore::to_json(const ModelMeta& m, const std::vector<std::string>& used_by) {
  json classes = json::array();
  for (const auto& g : m.classes) classes.push_back(geometry_json(g));
  return {{"id", m.id},         {"name", m.name},       {"family", "rknn"},   {"version", m.version},
          {"width", m.width},   {"height", m.height},   {"labels", m.labels}, {"classes", classes},
          {"sizeBytes", m.size_bytes}, {"usedBy", used_by}};
}

}  // namespace orion::objdet
