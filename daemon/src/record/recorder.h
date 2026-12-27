// Match recording: one MKV (V_MJPEG) + <name>.frames.csv + <name>.json per camera, written on
// low-priority threads. MJPEG cameras are recorded as-is (zero re-encode); raw cameras are JPEG
// encoded on the recorder thread. The pipeline never waits: submit() drops when the bounded
// per-camera queue is full. Frames are thinned to recording.maxFps (default 30) and thinned
// further while the writer falls behind (slow SD cards stall for up to ~1 s on fdatasync), so a
// recording loses frames evenly instead of in long gaps.
#pragma once

#include <atomic>
#include <condition_variable>
#include <deque>
#include <functional>
#include <map>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include "core/frame_pool.h"
#include "json.hpp"
#include "record/mkv_writer.h"

namespace orion {

struct RecFrame {
  FrameRef jpeg;            // compressed frame (MJPEG passthrough) — or empty
  FrameRef gray;            // gray frame to encode (raw cameras) — used when jpeg is empty
  uint32_t frame_index = 0; // assigned by submit()
  uint32_t seq = 0;
  int64_t capture_mono_us = 0;
  int64_t capture_server_us = 0;
  bool synced = false;
  int32_t exposure_us = 0;
  int num_tags = 0;
};

struct RecFileState {
  std::string camera, file;
  uint64_t frames = 0, dropped = 0, bytes = 0;
  uint64_t skipped = 0;     // left out on purpose by the frame-rate limit (not an error)
};

/// Decides which frames a recording keeps. Pure logic (no I/O, no clock): unit tested.
///  - `max_fps` > 0 caps the recorded rate; 0 keeps every frame.
///  - Adaptive back-off: while the writer queue is at least half full the kept rate is divided
///    by 2, 3, ... (never below kMinFps); it steps back up after kRecoverUs with an empty queue.
class RecRateLimiter {
 public:
  static constexpr double kMinFps = 5.0;
  static constexpr int64_t kBackoffUs = 250'000;    // at most one back-off step per 250 ms
  static constexpr int64_t kRecoverUs = 2'000'000;  // one step back per 2 s of an empty queue
  static constexpr double kKeepFraction = 0.85;      // keep a frame >= 0.85 cap periods after the last
  /// `t_us`: capture time of the offered frame (monotonic). Returns true to keep it.
  bool accept(int64_t t_us, double max_fps, size_t queue_len, size_t queue_cap);
  int scale() const { return scale_; }
  /// The current target rate in fps (0 = every frame).
  double target_fps(double max_fps) const;
  /// Rate a steady `camera_fps` stream is recorded at under `max_fps` with no back-off (every k-th
  /// frame, k = ceil(0.85 * camera_fps / max_fps)); 0 when the camera rate is unknown and there is no cap.
  static double nominal_fps(double camera_fps, double max_fps);

 private:
  int scale_ = 1;
  int64_t last_keep_ = -1, last_change_ = -1, prev_t_ = -1;
  double interval_us_ = 0;   // smoothed input frame interval
};

struct RecordingState {
  bool active = false;
  std::string label;
  std::optional<int64_t> started_at_us;
  double duration_s = 0;
  std::string trigger;      // manual | nt | auto | ""
  std::vector<RecFileState> files;
  std::string error;
  std::string id;
};

struct RecCameraInfo {
  std::string id, nickname;
  int width = 0, height = 0;
  double fps = 0;           // camera mode frame rate (0 = unknown)
  std::string format;
  nlohmann::json meta;      // mode, calibration, etc. for the sidecar
};

class Recorder {
 public:
  using SyncInfo = std::function<nlohmann::json()>;
  Recorder(std::string dir, SyncInfo sync_info);
  ~Recorder();

  void set_limits(double max_disk_use_mb, double reserve_free_mb, int raw_jpeg_quality, double max_fps = 30);
  /// Start a recording for the given cameras. Returns false (err) if already active or the
  /// disk reserve is already reached.
  bool start(const std::string& label, const std::string& match, const std::string& trigger,
             const std::vector<RecCameraInfo>& cams, std::string& err);
  void stop(const std::string& why = "");
  /// Finish one camera's files now (writer joined, MKV/CSV closed, sidecar complete) and stop
  /// taking its frames; the rest of the recording continues (and stops when no camera is left).
  /// Call before a camera pipeline is destroyed: queued frames point into its frame pools.
  void drop_camera(const std::string& cam_id);
  bool active() const { return active_.load(); }
  bool recording_camera(const std::string& cam_id) const;
  /// Non-blocking. Returns the frame index assigned, or -1 if dropped / not recording.
  int64_t submit(const std::string& cam_id, RecFrame&& f);
  RecordingState state() const;
  std::string current_file(const std::string& cam_id) const;   // basename, "" when idle
  /// Retention pass: delete oldest finished recordings while over the limits.
  void enforce_retention();
  const std::string& dir() const { return dir_; }
  /// Recover recordings interrupted by a crash (write missing sidecar JSON "complete": false).
  void recover();

 private:
  struct Track {
    RecCameraInfo info;
    std::string base;           // file basename without extension
    MkvWriter mkv;
    FILE* csv = nullptr;
    std::deque<RecFrame> q;
    std::mutex mu;
    std::condition_variable cv;
    std::thread th;
    std::atomic<bool> stop{false};
    std::atomic<uint64_t> frames{0}, dropped{0}, bytes{0}, skipped{0};
    RecRateLimiter limiter;     // guarded by mu
    uint32_t next_index = 0;
    int64_t first_mono = -1;
    int64_t first_server = 0;
    bool first_synced = false;
    std::string error;
    ~Track() {
      if (csv) std::fclose(csv);   // only on a failed start(); finish_track() closes it otherwise
    }
  };
  void writer_loop(Track* t);
  void write_meta(Track* t, bool complete);
  RecFileState finish_track(Track* t);       // join the writer, close and finalize the files
  void stop_locked(const std::string& why);  // op_mu_ held
  void enforce_retention_locked();           // op_mu_ held

  std::string dir_;
  SyncInfo sync_info_;
  // Serialises start / stop / drop_camera / retention (whole operations, including the joins and
  // fsyncs that run outside mu_). Lock order: op_mu_ -> mu_ -> Track::mu.
  std::mutex op_mu_;
  mutable std::mutex mu_;
  std::vector<RecFileState> done_files_;   // cameras dropped from the active recording (mu_)
  std::atomic<bool> active_{false};
  std::map<std::string, std::unique_ptr<Track>> tracks_;
  RecordingState st_;
  std::string rec_dir_;
  double max_mb_ = 20000, reserve_mb_ = 1000;
  std::atomic<int> quality_{85};
  std::atomic<double> max_fps_{30};
  int64_t started_mono_ = 0;
  std::thread monitor_;
  std::atomic<bool> monitor_stop_{false};
  std::string pending_error_;
  std::string match_;
  static constexpr size_t kQueue = 12;
};

}  // namespace orion
