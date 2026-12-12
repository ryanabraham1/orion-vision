// Object-detection models on disk: <data>/models/<id>.rknn plus <id>.json (docs/API.md Model).
// Understands the file names PhotonVision uses, and reads what it can from the .rknn file itself.
#pragma once

#include <atomic>
#include <cstdint>
#include <mutex>
#include <optional>
#include <stdexcept>
#include <string>
#include <vector>

#include "json.hpp"
#include "objdet/locate.h"
#include "objdet/yolo.h"

namespace orion::objdet {

using json = nlohmann::json;

/// An API error: `code` is the docs/API.md error code ("invalid", "conflict", "not_found",
/// "storage"), `http` its status.
struct ModelError : std::runtime_error {
  ModelError(int http_status, std::string c, const std::string& msg)
      : std::runtime_error(msg), http(http_status), code(std::move(c)) {}
  int http;
  std::string code;
};

struct ModelMeta {
  std::string id, name;
  std::string version;                  // "yolov5" | "yolov8" | "yolo11"
  int width = 0, height = 0;            // declared at upload (0 = unknown)
  std::vector<std::string> labels;
  std::vector<ClassGeometry> classes;   // one per label
  int64_t size_bytes = 0;
  int64_t revision = 0;                 // changes whenever the file or the metadata is written
  int64_t file_stamp = 0;               // identifies the .rknn file's content (mtime ns ^ size)
};

/// What a file name tells (PhotonVision conventions).
struct ModelFileName {
  bool matched = false;
  std::string base;                     // the part before the convention's fields (or the whole stem)
  std::string version;                  // "" = unknown
  int width = 0, height = 0;
  std::vector<std::string> labels;
};
/// `name-640-640-yolov8n.rknn` (PhotonVision 2025) and `name-RKNN-YOLOV8-640x640-a_b<digits>.rknn`
/// (PhotonVision's model export, which appends random digits to the last label).
ModelFileName parse_model_filename(const std::string& filename);
/// "yolov5s" -> "yolov5", "YOLOV11" / "yolo11n" -> "yolo11"; "" if it is none of the three.
std::string normalize_yolo_version(const std::string& v);
/// A model id from any text: characters outside [A-Za-z0-9._-] become '_', at most 64 characters.
std::string sanitize_model_id(const std::string& s);
bool valid_model_id(const std::string& s);
/// Labels file content (one label per line) -> labels.
std::vector<std::string> parse_labels_text(const std::string& text);

/// What the .rknn container says about itself (read without the runtime).
struct RknnFileInfo {
  bool is_rknn = false;                 // has the RKNN header
  bool described = false;               // the trailing description could be read
  std::string target_platform;          // e.g. "rk3588" ("" unknown)
  std::string toolkit_version;          // rknn-toolkit2 version it was converted with
  int in_w = 0, in_h = 0, in_c = 0;
  std::vector<TensorShape> outputs;     // as declared (NCHW)
};
RknnFileInfo inspect_rknn(const std::string& bytes);

class ModelStore {
 public:
  explicit ModelStore(std::string dir);
  const std::string& dir() const { return dir_; }

  std::vector<ModelMeta> list() const;
  std::optional<ModelMeta> get(const std::string& id) const;
  std::string file_path(const std::string& id) const;

  struct Upload {
    std::string filename;               // required, must end in .rknn
    std::string name;                   // optional overrides ("" / 0 / empty = take from the file name)
    std::string version;
    std::string labels_csv;
    bool has_labels = false;
    int width = 0, height = 0;
    bool replace = false;
  };
  /// Validate and store. Throws ModelError.
  ModelMeta add(const Upload& up, const std::string& data);
  /// Partial update { name?, version?, labels?, classes? }. Throws ModelError.
  ModelMeta update(const std::string& id, const json& patch);
  void remove(const std::string& id);   // throws ModelError (not_found)

  /// Bumped on every change (pipelines reload what they use).
  uint64_t generation() const;
  /// Accept the test runtime's text models as well (only when the runtime is the test runtime).
  void set_allow_mock(bool on) { allow_mock_ = on; }

  static json to_json(const ModelMeta& m, const std::vector<std::string>& used_by);

 private:
  std::optional<ModelMeta> load_locked(const std::string& id) const;
  void save_locked(ModelMeta& m);

  std::string dir_;
  mutable std::mutex mu_;
  uint64_t gen_ = 1;
  std::atomic<bool> allow_mock_{false};
};

}  // namespace orion::objdet
