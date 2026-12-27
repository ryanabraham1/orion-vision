// One camera: capture (+decode) thread -> latest-gray slot -> process thread (detect, pose,
// publish, record). Never queues frames: every hand-off is a latest-value slot.
#pragma once

#include <array>
#include <atomic>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include "camera/quirks.h"
#include "camera/source.h"
#include "config/types.h"
#include "core/frame_pool.h"
#include "core/latest.h"
#include "core/stats.h"
#include "objdet/object_pipeline.h"
#include "orion/detector.h"
#include "orion/tracking.h"
#include "pipeline/calibration_service.h"
#include "pose/pose_solver.h"

namespace orion {

class OrionNt;
class ClockSync;
class Recorder;

/// docs/API.md names of TrackingFrameInfo::trust_break_reason.
inline const char* trust_break_name(TrustBreak r) {
  switch (r) {
    case TrustBreak::None: return "none";
    case TrustBreak::UnhintedTag: return "unhinted_tag";
    case TrustBreak::HintWrong: return "hint_wrong";
    case TrustBreak::NoHints: return "no_hints";
  }
  return "none";
}

/// Latest processed frame, for SSE `frame` events, the snapshot overlay and tests.
struct FrameResultData {
  bool valid = false;
  std::string camera;
  uint32_t seq = 0;
  int64_t capture_us = 0;          // local monotonic
  int64_t capture_server_us = 0;
  bool time_synced = false;
  int width = 0, height = 0;
  std::vector<TagIn> tags;
  std::vector<TagOut> outs;
  RobotPoseOut robot;
  bool calibrated = false;
  uint32_t decode_us = 0, detect_us = 0, pose_us = 0, total_us = 0;
  TrackingMode tracking_mode = TrackingMode::Full;
  float pixel_fraction = 1.0f;
  uint32_t tracking_rois = 0;      // windows searched (count) = rois.size()
  uint32_t lost_tags = 0;          // tracked tags not re-found on this frame
  uint32_t research_rois = 0;      // lost-tag re-search windows (last entries of rois)
  int32_t tracking_band = -1;      // band index, -1 = none
  std::vector<Roi> rois;           // windows searched, full-res pixels, half-open
  bool has_band = false;
  Roi band;
  uint32_t tracking_tracks = 0;
  // Map-guided detection on this frame (docs/API.md FrameResult.mapGuided*).
  const char* map_source = "none";  // "robot_pose" | "vision_gyro" | "none"
  std::vector<TagHint> hints;       // hints passed to the detector (empty if none)
  uint32_t hint_us = 0;             // time spent generating them
  TrackingFrameInfo tinfo;          // detector's per-frame info (hint fields)
};

/// docs/API.md TrackingStatus.
struct TrackingStatusData {
  struct Pct {
    bool has = false;
    double p50 = 0, p99 = 0;
    int n = 0;
  };
  bool available = true;      // false: detector library without a tracking implementation
  bool enabled = false;
  std::string mode;           // "" = no frame yet
  std::string last_reason;    // "" = none yet
  std::optional<double> tracked_fraction, mean_pixel_fraction, full_scans_per_s;
  uint32_t num_tracks = 0;
  uint64_t new_tags = 0, resets = 0;
  uint64_t lost_tags = 0, research_rois = 0;   // totals since start
  std::string last_reset_reason;
  Pct full, tracked, fallback;
  struct MapGuided {
    bool enabled = false;          // = config.tracking.mapGuided (and tracking enabled)
    std::string source = "none";   // latest frame: robot_pose | vision_gyro | none
    uint32_t hints = 0;            // hints sent on the latest frame
    uint32_t hints_accepted = 0;   // of which the detector used (0 while suspended)
    uint32_t hinted_tracks = 0, hint_rois = 0;
    uint64_t hint_new_tags = 0;    // total since start
    std::optional<double> residual_px;
    bool confirmed = false;
    uint32_t suspended = 0;
    std::optional<double> hinted_fraction;   // frames with hints / all frames, last 1 s
    // map-trusted mode (experimental)
    bool trusted = false;            // config: mapGuided && mapTrusted (and tracking enabled)
    bool last_frame_trusted = false;
    std::optional<double> trusted_fraction;  // trusted frames / all frames, last 1 s
    std::string last_break_reason = "none";
    uint64_t trust_breaks = 0;
  } map;
};

/// The camera model and tag size the pose solver uses for the current mode (dashboard 3D overlay:
/// it projects TagObservation.cameraToTag with exactly this model). Absent when not calibrated.
struct PoseModelData {
  int width = 0, height = 0;
  double fx = 0, fy = 0, cx = 0, cy = 0;
  std::array<double, 14> dist{};   // OpenCV order, zero-padded (CameraModel::d)
  double tag_size_m = 0;
  double max_ambiguity = 0;
};

struct CameraStatusData {
  std::string id, nickname;
  bool connected = false, streaming = false;
  std::string error;
  std::optional<VideoMode> mode;
  double fps = 0, capture_fps = 0;
  uint64_t dropped = 0;
  int tags_seen = 0;
  bool pose_valid = false, calibrated = false;
  std::string ts_source = "kernel";        // kernel | dequeue
  std::string ts_detail = "kernel-soe";    // kernel-soe | kernel-eof | dequeue
  double lat_exposure = 0, lat_transfer = 0, lat_decode = 0, lat_detect = 0, lat_pose = 0, lat_publish = 0,
         lat_total = 0, lat_p99 = 0;
  std::vector<std::string> warnings;
  bool paused = false;       // robot code switched the camera off (OrionCamera::SetEnabled)
  double fps_limit = 0;      // set by robot code, 0 = none
  // counters (additive API fields, also used by the fault suite)
  uint64_t frames_captured = 0, frames_processed = 0, corrupt_frames = 0, bad_timestamps = 0, reconnects = 0,
           stalls = 0, published = 0;
  std::string decoder;
  TrackingStatusData tracking;
  std::optional<PoseModelData> pose_model;
  objdet::ObjectStatusData objects;
};

class CameraPipeline {
 public:
  struct Deps {
    OrionNt* nt = nullptr;
    ClockSync* clock = nullptr;
    Recorder* recorder = nullptr;
    CalibrationStore* calibrations = nullptr;
    std::string data_dir;
    /// Called (capture thread) when the device identity was seen, so the app can persist it.
    std::function<void(const std::string& id, const std::string& name, const std::string& usb_path)> on_identity;
    std::function<void()> on_frame;   // after each processed frame (SSE wake-up)
    // Object detection (optional: without a model store the camera has none).
    objdet::ModelStore* models = nullptr;
    const objdet::NpuRuntime* npu = nullptr;
  };

  CameraPipeline(std::string id, int index, Deps deps);
  ~CameraPipeline();
  int index() const { return index_; }   // CPU-plan slot (plan_cpus)
  CameraPipeline(const CameraPipeline&) = delete;
  CameraPipeline& operator=(const CameraPipeline&) = delete;

  const std::string& id() const { return id_; }
  /// Apply a configuration (live). Restarts capture only if source/mode/enabled changed.
  void configure(const CameraConfig& cfg, std::shared_ptr<const FieldLayout> layout);
  void set_layout(std::shared_ptr<const FieldLayout> layout);
  void stop();

  CameraStatusData status() const;
  CameraConfig config() const;
  std::vector<VideoMode> modes() const;
  std::vector<ControlInfo> controls() const;
  DeviceInfo device() const;
  /// Apply controls now (on the open device). Returns per-control errors.
  std::vector<std::string> set_controls(const std::map<std::string, double>& values);

  /// Latest processed frame (copy).
  uint64_t latest_result(FrameResultData& out) const { return results_.read(out); }
  uint64_t wait_result(FrameResultData& out, uint64_t last, std::chrono::milliseconds t) const {
    return results_.wait_read(out, last, t);
  }
  /// Gray frames for preview / snapshots: only retained while someone watches.
  void add_watcher() { watchers_.fetch_add(1); }
  void remove_watcher() { watchers_.fetch_sub(1); }
  uint64_t wait_gray(FrameRef& out, uint64_t last, std::chrono::milliseconds t) const {
    return gray_.wait_read(out, last, t);
  }
  /// Latest object-detection result (copy). `valid` is false until there is one.
  uint64_t latest_objects(objdet::ObjectsResultData& out) const { return objdet_ ? objdet_->latest(out) : 0; }
  /// NPU cores and worker-thread CPUs assigned to this camera's object detection by the app.
  void set_object_resources(const std::vector<int>& npu_cores, const std::vector<int>& cpus) {
    if (objdet_) objdet_->set_resources(npu_cores, cpus);
  }
  /// The model store changed: reload what this camera uses.
  void models_changed() {
    if (objdet_) objdet_->models_changed();
  }
  CalibrationService& calibration() { return *calib_; }
  /// Break temporal tracking continuity: the next frame is a full scan. Thread-safe.
  void request_tracking_reset(const char* reason);

 private:
  struct PipeFrame {
    FrameRef gray;
    FrameRef jpeg;       // MJPEG bytes, kept only while recording
    int64_t t_cap = 0;
    int32_t exposure_us = 0;
    uint32_t seq = 0;
    int64_t t_grab = 0;  // when the capture thread had the frame (for latency budget)
  };
  struct Params;   // immutable snapshot of what the process thread needs

  void capture_loop();
  void process_loop();
  bool open_source(std::string& err);
  void close_source();
  void apply_controls_locked(std::vector<std::string>& errs);
  void read_controls_locked();
  bool write_control_locked(const std::string& id, double value, std::vector<std::string>& errs);
  void step_exposure_kick();
  void publish_disconnected();
  void rebuild_params();
  void set_error(const std::string& e);
  void add_warning(const std::string& key, const std::string& msg);
  void clear_warning(const std::string& key);
  void start_threads();
  void stop_threads();

  std::string id_;
  int index_;
  Deps deps_;

  mutable std::mutex cfg_mu_;
  CameraConfig cfg_;
  std::shared_ptr<const FieldLayout> layout_;
  Pose3 r2c_;                   // for synthetic sources (outlives the source)

  mutable std::mutex src_mu_;   // source_ open/close/controls (capture thread does grab without it)
  std::unique_ptr<FrameSource> source_;
  VideoMode mode_{};
  bool open_ = false;
  DeviceInfo device_;
  std::vector<VideoMode> modes_cache_;
  std::vector<ControlInfo> controls_cache_;
  const v4l2::Quirk* quirk_ = nullptr;
  // Quirk::auto_exposure_kick: 1 = waiting to switch automatic exposure on, 2 = waiting to switch
  // back to the saved manual exposure, 0 = done. Under src_mu_.
  int kick_step_ = 0;
  int64_t kick_at_ = 0;

  std::mutex rebuild_mu_;   // held for all of rebuild_params(): the last one to finish has the newest settings
  mutable std::mutex params_mu_;   // libc++ has no std::atomic<std::shared_ptr>
  std::shared_ptr<const Params> params_;
  std::atomic<uint64_t> params_gen_{0};

  // Pools are never freed while the pipeline lives (HTTP threads may still hold frames from an
  // older, smaller mode); a larger mode allocates a new pool and retires the old one.
  std::vector<std::unique_ptr<FramePool>> pools_;
  // Owned and swapped by the capture thread only (the process thread uses frame->pool).
  FramePool* gray_pool_ = nullptr;
  FramePool* jpeg_pool_ = nullptr;
  FramePool* raw_pool_ = nullptr;   // raw YUV copies for colour object detection
  std::shared_ptr<const FieldLayout> src_layout_;
  LatestSlot<PipeFrame> slot_;
  Snapshot<FrameResultData> results_;
  Snapshot<FrameRef> gray_;
  std::atomic<int> watchers_{0};
  std::unique_ptr<CalibrationService> calib_;
  // Holds frames from the pools above: declared after them, stopped before they are used again.
  std::unique_ptr<objdet::ObjectPipeline> objdet_;

  std::thread cap_th_, proc_th_;
  std::atomic<bool> stop_{true};
  bool started_ = false;   // threads run (configure / stop caller only)
  std::atomic<bool> restart_{false};

  // stats
  RateMeter cap_rate_, proc_rate_;
  RollingStat st_exposure_, st_transfer_, st_decode_, st_detect_, st_pose_, st_publish_, st_total_;
  std::atomic<uint64_t> frames_captured_{0}, frames_processed_{0}, corrupt_{0}, bad_ts_{0}, reconnects_{0},
      stalls_{0}, published_{0}, decode_drops_{0};
  std::atomic<int> tags_seen_{0};
  std::atomic<bool> paused_{false};
  std::atomic<double> fps_limit_{0};
  std::atomic<bool> pose_valid_{false}, calibrated_{false}, connected_{false}, streaming_{false};
  std::atomic<int> ts_detail_{0};   // TsSource actually used for the last frame
  std::atomic<uint64_t> drop_base_{0};

  // temporal tracking stats (process thread writes, status() reads)
  struct TrkRec {
    int64_t t = 0;
    uint32_t detect_us = 0;
    float pixel_fraction = 0;
    TrackingMode mode = TrackingMode::Full;
    bool hinted = false;
    bool trusted = false;
  };
  void note_tracking_reset(const char* reason);
  mutable std::mutex trk_mu_;
  std::vector<TrkRec> trk_ring_ = std::vector<TrkRec>(2048);
  size_t trk_head_ = 0, trk_count_ = 0;
  std::string trk_mode_, trk_last_reason_, trk_reset_reason_;
  uint32_t trk_tracks_ = 0;
  uint64_t trk_new_tags_ = 0, trk_resets_ = 0;
  uint64_t trk_lost_tags_ = 0, trk_research_rois_ = 0;
  uint64_t trk_hint_new_tags_ = 0;
  uint64_t trk_trust_breaks_ = 0;
  TrustBreak trk_last_break_ = TrustBreak::None;   // latest non-None break reason
  std::string trk_map_source_ = "none";
  uint32_t trk_hints_ = 0;
  TrackingFrameInfo trk_last_info_;
  std::atomic<bool> trk_reset_req_{false};
  std::string trk_req_reason_;   // guarded by trk_mu_

  mutable std::mutex st_mu_;
  std::string error_;
  std::vector<std::pair<std::string, std::string>> warnings_;
  std::string decoder_name_;
};

}  // namespace orion
