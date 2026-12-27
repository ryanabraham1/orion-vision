// Calibrations (stored per camera and per resolution) and the live calibration session that runs
// board detection on a background thread, off the detection hot path.
#pragma once

#include <atomic>
#include <functional>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include "config/types.h"
#include "core/frame_pool.h"
#include "core/latest.h"
#include "orion/calib.h"

namespace orion {

struct Calibration {
  std::string camera;
  int width = 0, height = 0;
  std::optional<std::string> created_at;
  std::vector<double> K;        // 9, row-major
  std::vector<double> dist;     // 4, 5, 8, 12 or 14
  double rms = 0;
  std::vector<double> per_view;
  int num_views = 0;
  json board = nullptr;
  std::string source = "orion";   // orion | import
};

/// Why a calibration may be less accurate than it could be: few views, low resolution, high error.
/// Empty for a good one. Imported calibrations without a view count are not judged on it.
std::vector<std::string> calibration_warnings(const Calibration& c);
json calibration_to_json(const Calibration& c);
/// Native (API `Calibration`) JSON. Throws ConfigError on invalid content.
Calibration calibration_from_native(const json& j, const std::string& camera);
/// PUT /calibrations body: native, PhotonVision (CameraCalibrationCoefficients, old and new) or
/// calibdb export, auto-detected. Throws ConfigError.
Calibration parse_calibration_upload(const json& j, const std::string& camera);
/// Sanity checks shared by every import path ("" = ok).
std::string validate_calibration(const Calibration& c);

json board_to_json(const calib::Board& b);
calib::Board board_from_json(const json& j);   // throws ConfigError

class CalibrationStore {
 public:
  explicit CalibrationStore(std::string dir);
  std::vector<Calibration> list(const std::string& camera) const;
  std::optional<Calibration> get(const std::string& camera, int width, int height) const;
  bool put(const Calibration& c, std::string& err);
  bool remove(const std::string& camera, int width, int height);
  void remove_all(const std::string& camera);
  /// Incremented on every change (pipelines reload their camera model when it moves).
  uint64_t generation() const { return gen_.load(); }
  const std::string& dir() const { return dir_; }

 private:
  std::string path_for(const std::string& camera, int w, int h) const;
  std::string dir_;
  mutable std::mutex mu_;
  std::atomic<uint64_t> gen_{1};
};

/// One live calibration session for one camera.
class CalibrationService {
 public:
  CalibrationService(std::string camera_id, CalibrationStore& store);
  ~CalibrationService();

  /// Start (or replace) a session at the camera's current mode.
  void start(const calib::Board& board, bool auto_capture, const VideoMode& mode);
  void cancel();
  bool active() const { return active_.load(); }
  /// True while the session wants gray frames (pipeline checks this every frame).
  bool wants_frames() const { return active_.load() && state_.load() == State::Collecting; }
  /// Non-blocking: newest frame replaces an unprocessed one.
  void feed(const FrameRef& gray, int64_t t_us);
  /// Manual capture of the newest detection. False when the board is not visible.
  bool capture();
  bool remove_capture(int id);
  /// Toggle automatic capture mid-session. False if no session is collecting.
  bool set_auto_capture(bool on);
  /// Start solving on a background thread. False if not enough captures / not collecting.
  bool solve(std::string& err);
  /// Save the solved calibration and end the session.
  std::optional<Calibration> accept(std::string& err);
  json to_json() const;
  /// Called (any thread) whenever the session changed.
  void on_change(std::function<void()> f) { on_change_ = std::move(f); }

 private:
  enum class State { Collecting, Solving, Solved, Failed };
  void worker();
  void notify();
  void cancel_locked();   // op_mu_ held
  std::string id_;
  CalibrationStore& store_;
  // Serialises start / solve / accept / cancel, which start and join the threads below and are
  // called from several HTTP threads and on a camera reconfiguration. Lock order: op_mu_ -> mu_.
  // The threads never take it.
  std::mutex op_mu_;
  mutable std::mutex mu_;
  std::unique_ptr<calib::Session> session_;
  calib::Board board_;
  VideoMode mode_;
  std::atomic<bool> active_{false};
  std::atomic<State> state_{State::Collecting};
  std::optional<Calibration> result_;
  std::string error_;
  struct Item {
    FrameRef gray;
    int64_t t = 0;
  };
  LatestSlot<Item> slot_;
  std::thread worker_, solver_;
  std::atomic<bool> stop_{false};
  std::function<void()> on_change_;
  int64_t last_notify_us_ = 0;
};

}  // namespace orion
