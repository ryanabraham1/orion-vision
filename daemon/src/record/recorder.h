// Match recording: one MKV (V_MJPEG) + <name>.frames.csv + <name>.json per camera, written on
// low-priority threads. MJPEG cameras are recorded as-is (zero re-encode); raw cameras are JPEG
// encoded on the recorder thread. The pipeline never waits: submit() drops when the bounded
// per-camera queue is full.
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

namespace hyperion {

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
  std::string format;
  nlohmann::json meta;      // mode, calibration, etc. for the sidecar
};

class Recorder {
 public:
  using SyncInfo = std::function<nlohmann::json()>;
  Recorder(std::string dir, SyncInfo sync_info);
  ~Recorder();

  void set_limits(double max_disk_use_mb, double reserve_free_mb, int raw_jpeg_quality);
  /// Start a recording for the given cameras. Returns false (err) if already active or the
  /// disk reserve is already reached.
  bool start(const std::string& label, const std::string& match, const std::string& trigger,
             const std::vector<RecCameraInfo>& cams, std::string& err);
  void stop(const std::string& why = "");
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
    std::atomic<uint64_t> frames{0}, dropped{0}, bytes{0};
    uint32_t next_index = 0;
    int64_t first_mono = -1;
    int64_t first_server = 0;
    bool first_synced = false;
    std::string error;
  };
  void writer_loop(Track* t);
  void write_meta(Track* t, bool complete);

  std::string dir_;
  SyncInfo sync_info_;
  mutable std::mutex mu_;
  std::atomic<bool> active_{false};
  std::map<std::string, std::unique_ptr<Track>> tracks_;
  RecordingState st_;
  std::string rec_dir_;
  double max_mb_ = 20000, reserve_mb_ = 1000;
  std::atomic<int> quality_{85};
  int64_t started_mono_ = 0;
  std::thread monitor_;
  std::atomic<bool> monitor_stop_{false};
  std::string pending_error_;
  std::string match_;
  static constexpr size_t kQueue = 12;
};

}  // namespace hyperion
