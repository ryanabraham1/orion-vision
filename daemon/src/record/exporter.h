// MP4 export of finished recordings: H.264 in MP4, which plays in browsers, Windows, macOS,
// phones and video editors (the recorded Motion-JPEG MKV does not, outside VLC/ffmpeg).
//
// The work is done by an `ffmpeg` executable (Debian's, in the SD-card image), run as a child
// process so it never shares memory or locks with the daemon. It must not cost the vision
// pipeline anything: the child runs on the background (A55) cores only, at SCHED_IDLE and nice
// 19, and it is stopped (SIGSTOP) while a recording is running and continued afterwards, so the
// SD card is never shared between the recorder and an export. One export job at a time; a job
// may hold several videos (one per camera), done in order.
//
// The MP4 keeps the MKV's true per-frame timestamps (variable frame rate, video time 0 = first
// frame), so the AdvantageScope offset shown for the recording is also right for the MP4.
// Output: `<video without .mkv>.mp4` next to the MKV, written as `*.tmp.export` and renamed when
// complete (the zip download and the temp-file cleanup skip `.tmp.` names).
#pragma once

#include <sys/types.h>

#include <atomic>
#include <condition_variable>
#include <functional>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "json.hpp"

namespace orion {

struct ExportItem {
  std::string video;        // MKV basename inside the recording directory
  std::string output;       // MP4 basename
  std::string camera;
  int width = 0, height = 0;
  int64_t frames = 0;       // from the sidecar, for progress (0 = unknown)
};

struct ExportState {
  std::string state = "idle";   // idle | running | paused | done | failed | canceled
  std::string recording;        // recording id of the current / last job
  std::vector<std::string> outputs;   // MP4 files finished by the current / last job
  std::string video;            // video being converted now
  int index = 0, count = 0;     // position of `video` in the job (0-based) and job size
  int64_t frame = 0, frames = 0;   // progress within `video`
  std::string encoder;          // ffmpeg encoder in use (h264_rkmpp, libx264, ...)
  std::string error;
};

struct ExportSupport {
  bool available = false;
  std::string ffmpeg;                 // path of the ffmpeg executable in use
  std::vector<std::string> encoders;  // usable H.264 encoders, preferred first
  std::string reason;                 // why not available
};

/// ffmpeg arguments for one conversion (pure: unit tested).
std::vector<std::string> export_ffmpeg_args(const std::string& ffmpeg, const std::string& in, const std::string& out,
                                            const std::string& encoder, int width, int height);
/// H.264 encoders found in `ffmpeg -encoders` output, preferred first (pure: unit tested).
std::vector<std::string> parse_h264_encoders(const std::string& encoders_output);
/// MP4 basename for an MKV basename ("front.mkv" -> "front.mp4").
std::string export_output_name(const std::string& video);

nlohmann::json export_state_json(const ExportState& s, const ExportSupport& sup);

class VideoExporter {
 public:
  /// `paused_while`: the export is held (SIGSTOP) while this returns true (a recording runs).
  VideoExporter(std::string recordings_dir, std::function<bool()> paused_while);
  ~VideoExporter();
  VideoExporter(const VideoExporter&) = delete;
  VideoExporter& operator=(const VideoExporter&) = delete;

  /// ffmpeg to use. Default: $ORION_FFMPEG, else `ffmpeg` on PATH. Resets the cached probe.
  void set_ffmpeg(const std::string& path);
  void set_reserve_mb(double reserve_free_mb) { reserve_mb_.store(reserve_free_mb); }
  /// Whether exporting works here (ffmpeg found with an H.264 encoder). Probed once, cached.
  ExportSupport support();

  /// Start converting `items` of recording `id`. Fails (err, http_code) if a job is running,
  /// ffmpeg is missing, or the disk would fall below the reserve.
  bool start(const std::string& id, std::vector<ExportItem> items, std::string& err, int& http_code);
  /// Cancel the running job (only if it belongs to `id`, when given). Returns true if one was cancelled.
  bool cancel(const std::string& id = "");
  ExportState state() const;
  bool busy() const;
  /// Cancel and join (daemon shutdown).
  void stop();

 private:
  enum class Run { Ok, Failed, Fatal, Canceled };   // Failed: another encoder may work; Fatal: do not retry
  ExportSupport support_locked();   // probe_mu_ held
  void job_loop(std::string id, std::vector<ExportItem> items);
  Run convert(const std::string& dir, const ExportItem& item, const std::string& encoder, std::string& err);
  void set(const std::function<void(ExportState&)>& f);

  std::string dir_;
  std::function<bool()> paused_while_;
  std::atomic<double> reserve_mb_{1000};
  std::mutex op_mu_;      // start / stop / thread handle
  std::mutex probe_mu_;   // ffmpeg_, probed_, support_
  mutable std::mutex mu_; // st_
  ExportState st_;
  std::string ffmpeg_;
  bool probed_ = false;
  ExportSupport support_;
  std::thread th_;
  std::atomic<bool> cancel_{false};
  std::atomic<bool> running_{false};
  std::atomic<pid_t> child_{-1};
};

}  // namespace orion
