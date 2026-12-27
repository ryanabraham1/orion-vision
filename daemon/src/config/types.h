// Persisted configuration types (docs/API.md CameraConfig / Settings) and their JSON mapping.
#pragma once

#include <cmath>
#include <map>
#include <optional>
#include <string>
#include <vector>

#include "json.hpp"
#include "orion/tracking.h"

namespace orion {

using json = nlohmann::json;

/// j.dump() for text that may hold bytes from outside (NetworkTables strings, device names, program
/// output): invalid UTF-8 becomes U+FFFD, where a plain dump() throws.
inline std::string dump_json(const json& j, int indent = -1) {
  return j.dump(indent, ' ', false, json::error_handler_t::replace);
}

struct Transform3dCfg {
  double x = 0, y = 0, z = 0, roll_deg = 0, pitch_deg = 0, yaw_deg = 0;
};

struct VideoMode {
  int width = 1600, height = 1200;
  double fps = 60;
  std::string format = "MJPG";   // "MJPG" | "YUYV" | "GREY" | "NV12" | "UYVY" | other fourcc
  bool operator==(const VideoMode&) const = default;
};

struct DetectorCfg {
  std::string family = "tag36h11";
  int threads = 2;
  /// 1.0 (full resolution). Tag tracking and map-guided hints need it (their exact window path is
  /// only defined at 1.0), and 1.5 loses small and steep tags: on the 600-frame accuracy set the
  /// 12-20 px bucket falls from 50.3 % to 28.1 % recall, on the "far" scene from 97.7 % to 55.9 %.
  /// With min_white_black_diff 25 the full-resolution detector fits a 60 fps frame comfortably
  /// (real Orange Pi 5 cams measured 0.50 / 1.7 ms on an M5, ~1.4 / 4.6 ms estimated on two A76).
  double quad_decimate = 1.0;
  double quad_sigma = 0.0;
  bool refine_edges = true;
  bool subpixel_refine = true;
  bool fast_quads = false;
  bool pattern_fit = false;
  /// pattern_fit is on and these settings let the detector use it. The camera then scans every
  /// frame in full: that costs no more than tracking does, and new tags appear at once.
  bool pattern_fit_runs() const {
    return pattern_fit && family == "tag36h11" && quad_decimate <= 1.0 && quad_sigma == 0.0;
  }
  double decode_sharpening = 0.25;
  int max_hamming = 1;
  double min_decision_margin = 30.0;
  double min_tag_side_px = 6.0;
  /// Minimum black/white contrast of a tag edge (detector min_white_black_diff). 25 instead of the
  /// upstream 5 (12 with the derived contrast floor): sensor noise and JPEG artifacts stop reaching
  /// segmentation and quad fitting. Measured 2026-12-04: real Orange Pi 5 camera frames detect
  /// 4-6x faster (cam1 3.3 -> 0.50 ms on an M5), and the synthetic accuracy set (600 frames, 2549
  /// tags incl. low_contrast / lighting / defocus) is identical in recall, false positives and
  /// corner error; tags only start to be lost at 50.
  int min_white_black_diff = 25;
  std::vector<int> allowed_ids;
};

struct PoseCfg {
  double tag_size_m = 0.1651;
  bool multi_tag = true;
  std::string heading_constrained = "auto";   // off | auto | always
  double max_ambiguity = 0.2;
  double max_tag_distance_m = 8.0;
  double model_sigma_px = 0.25;      // per-corner model error added in quadrature (px)
  double heading_sigma_deg = 0.5;    // gyro heading uncertainty for the heading-constrained covariance
  bool weighted_solve = true;        // false: the pre-0.3 unweighted solver + distance-heuristic std devs
};

struct StreamCfg {
  double max_fps = 30;
  int scale = 2;
  int quality = 70;
  bool overlay = true;
  std::string preset = "high";   // low | medium | high | full | custom (docs/API.md)
};

/// Values of a named preview preset; false for "custom" / unknown.
bool stream_preset_values(const std::string& preset, double& max_fps, int& scale, int& quality);
/// The preset whose values equal (max_fps, scale, quality), or "custom".
std::string stream_preset_of(double max_fps, int scale, int quality);

/// Temporal tag tracking (docs/API.md CameraConfig.tracking). Defaults are the detector
/// library's (orion::TrackingConfig{}), so they follow it if it changes.
/// A float library default as the double the API shows (0.85f -> 0.85, not 0.8500000238).
inline double lib_default(float v) { return std::round(double(v) * 1e6) / 1e6; }

struct TrackingCfg {
  bool enabled = TrackingConfig{}.enabled;
  int full_scan_interval = TrackingConfig{}.full_scan_interval;
  int scan_bands = TrackingConfig{}.scan_bands;
  int band_overlap_px = TrackingConfig{}.band_overlap_px;
  double roi_margin = lib_default(TrackingConfig{}.roi_margin);
  double velocity_margin = lib_default(TrackingConfig{}.velocity_margin);
  double min_roi_px = lib_default(TrackingConfig{}.min_roi_px);
  int max_rois = TrackingConfig{}.max_rois;
  double max_roi_area_fraction = lib_default(TrackingConfig{}.max_roi_area_fraction);
  double max_frame_work = lib_default(TrackingConfig{}.max_frame_work);
  bool strict_rerun = TrackingConfig{}.strict_rerun;
  double lost_search_px = lib_default(TrackingConfig{}.lost_search_px);
  int64_t max_frame_gap_us = TrackingConfig{}.max_frame_gap_us;
  int max_missed_frames = TrackingConfig{}.max_missed_frames;
  // Map-guided detection (hints from the field layout + a pose estimate).
  bool map_guided = TrackingConfig{}.use_hints;
  double hint_motion_margin = lib_default(TrackingConfig{}.hint_motion_margin);
  double max_hint_work = lib_default(TrackingConfig{}.max_hint_work);
  int hinted_scan_bands = TrackingConfig{}.hinted_scan_bands;
  int hint_suspend_frames = TrackingConfig{}.hint_suspend_frames;
  double map_pos_sigma_m = 0.10;     // assumed error of /orion/robot/pose (hint window size)
  double map_yaw_sigma_deg = 1.5;
  // Map-trusted mode (experimental, default off; only effective with map_guided): skip the scan
  // bands while the hints hold, safety full scan every trusted_full_scan_interval frames.
  bool map_trusted = TrackingConfig{}.trust_hints;
  int trusted_full_scan_interval = TrackingConfig{}.trusted_full_scan_interval;
  bool operator==(const TrackingCfg&) const = default;
  TrackingConfig to_library() const;
};

/// Object detection on the NPU (docs/API.md CameraConfig.objectDetection).
struct ObjectDetectionCfg {
  bool enabled = false;
  std::string model;                  // Model.id; "" = none
  double confidence = 0.5;
  double nms = 0.45;
  int max_detections = 20;
  double max_fps = 0;                 // 0 = every frame the NPU can take
  int parallelism = 0;                // 0 = auto; model instances, one per NPU core
  std::string color = "auto";         // auto | color | gray
  std::vector<int> classes;           // class ids to keep; empty = all
  std::string solve = "auto";         // auto | ground | size | off
  bool operator==(const ObjectDetectionCfg&) const = default;
};
json to_json(const ObjectDetectionCfg& o);

struct CameraConfig {
  std::string nickname = "cam0";
  bool enabled = true;
  std::string source;                 // "v4l2:<by-path>" | "file:<path>" | "synthetic:<scene>"
  VideoMode mode;
  std::map<std::string, double> controls;
  Transform3dCfg robot_to_camera;
  double sensor_latency_ms = 0.7;     // camera-internal delay (end of exposure -> first USB packet)
  double transfer_time_ms = 15.5;     // frame readout + USB transfer (used for EOF / dequeue stamps)
  // Identity last seen for this camera (model name + USB port), to warn on swaps.
  std::string last_device_name;
  std::string last_usb_path;
  std::vector<int> cpu_affinity;
  // parallel (both of the camera's cores, libjpeg-turbo behind it; docs/PARALLEL_JPEG.md) | turbo
  std::string jpeg_decoder = "parallel";
  DetectorCfg detector;
  PoseCfg pose;
  StreamCfg stream;
  TrackingCfg tracking;
  ObjectDetectionCfg object_detection;
};

struct RecordingSettings {
  bool auto_record_on_enable = false;
  double max_disk_use_mb = 20000;
  double reserve_free_mb = 1000;
  int raw_jpeg_quality = 85;
  /// Recorded frame rate cap (0 = every frame). Below the camera rate so a typical SD card keeps
  /// up with two 1600x1304 MJPEG cameras; the recorder also backs off on its own when it falls behind.
  double max_fps = 30;
  std::vector<std::string> cameras;
};

struct NetworkSettings {
  std::string field_mode = "auto";                 // auto | on | off
  double competition_budget_mbps = 4.0;
  std::optional<double> home_budget_mbps;          // nullopt = unlimited
  double sse_frame_hz = 10;
  std::optional<double> nt_convenience_hz;         // nullopt = every frame, 0 = off
};

struct Settings {
  std::optional<int> team_number;
  std::optional<std::string> nt_server;
  std::string hostname = "orion";
  std::string field_layout = "2026-rebuilt-welded";
  RecordingSettings recording;
  NetworkSettings network;
};

// JSON <-> struct. from_json validates strictly (types and ranges) and throws ConfigError with a
// human message naming the offending field.
struct ConfigError : std::runtime_error {
  using std::runtime_error::runtime_error;
};

json to_json(const Transform3dCfg& t);
json to_json(const VideoMode& m);
json to_json(const TrackingCfg& t);
json to_json(const CameraConfig& c);
json to_json(const Settings& s);
Transform3dCfg transform_from_json(const json& j);
VideoMode mode_from_json(const json& j);
CameraConfig camera_config_from_json(const json& j);
Settings settings_from_json(const json& j);

/// RFC 7386-style deep merge (objects merged recursively, everything else replaced; null values
/// are rejected rather than deleting keys).
void deep_merge(json& target, const json& patch);

bool valid_nickname(const std::string& s);
bool valid_camera_id(const std::string& s);

}  // namespace orion
