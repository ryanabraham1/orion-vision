// hyperiond application: owns configuration, cameras, NT, time sync, recording and the event bus
// the HTTP layer serves.
#pragma once

#include <atomic>
#include <condition_variable>
#include <deque>
#include <map>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include "config/config_store.h"
#include "core/sysinfo.h"
#include "nt/clock_sync.h"
#include "nt/hyperion_nt.h"
#include "nt/nt4_client.h"
#include "pipeline/calibration_service.h"
#include "pipeline/camera_pipeline.h"
#include "pose/field_layout.h"
#include "record/recorder.h"

namespace hyperion {

struct AppOptions {
  std::string data_dir = "./run";
  int http_port = 5800;
  std::string bind = "0.0.0.0";
  bool fault_injection = false;
  std::vector<std::string> argv;   // for /system/restart
};

/// Server-sent events fan-out: producers post (event, data); every SSE client follows the
/// sequence number. Bounded: a slow client simply misses old events (never back-pressure).
class EventBus {
 public:
  struct Event {
    uint64_t seq;
    std::string name;
    std::string data;   // serialised JSON
  };
  void post(const std::string& name, std::string data);
  /// Events with seq > after (at most 64). Waits up to `timeout` for one if none are pending.
  std::vector<Event> since(uint64_t after, std::chrono::milliseconds timeout);
  uint64_t last_seq() const;
  void wake();   // used for frame events (pipelines -> SSE threads)

 private:
  mutable std::mutex mu_;
  std::condition_variable cv_;
  std::deque<Event> q_;
  uint64_t seq_ = 0;
};

class App {
 public:
  explicit App(AppOptions opt);
  ~App();
  bool start(std::string& err);
  void stop();
  void request_shutdown() { shutdown_requested_ = true; }
  bool shutdown_requested() const { return shutdown_requested_.load(); }
  bool restart_requested() const { return restart_requested_.load(); }
  void request_restart() {
    restart_requested_ = true;
    shutdown_requested_ = true;
  }

  const AppOptions& options() const { return opt_; }
  ConfigStore& config() { return *config_; }
  FieldLayoutStore& layouts() { return *layouts_; }
  CalibrationStore& calibrations() { return *calibs_; }
  Recorder& recorder() { return *recorder_; }
  ClockSync& clock() { return clock_; }
  EventBus& events() { return events_; }

  json status_json();
  json settings_json();
  /// Apply settings after they were stored (NT server, layout, recording limits).
  /// `reload_layout` re-reads the active layout even if its name did not change (custom layout
  /// re-uploaded).
  void apply_settings(bool reload_layout = false);
  /// Create / reconfigure / remove the pipeline for a camera after its config changed.
  void apply_camera(const std::string& id);
  void forget_camera(const std::string& id);
  std::shared_ptr<CameraPipeline> pipeline(const std::string& id);
  std::vector<std::string> camera_ids();   // configured + detected (unconfigured) cameras
  json camera_json(const std::string& id);   // null if unknown
  bool camera_known(const std::string& id);

  bool start_recording(const std::string& label, const std::vector<std::string>& cams, const std::string& trigger,
                       std::string& err);
  void stop_recording(const std::string& why);
  json recordings_json();
  json recording_json(const std::string& id);   // null if missing
  void post_recording_event();
  void post_calibration_event(const std::string& cam);

  /// Re-apply everything after an import.
  void reload_all();
  std::string nt_server_target() const;
  /// Fault injection: replace the team candidate list (nullopt restores WPILib's list).
  void set_test_candidates(std::optional<std::vector<discovery::Target>> c);
  std::shared_ptr<const FieldLayout> active_layout();

 private:
  void status_loop();
  void scan_devices();
  json recording_entry(const std::string& id);

  AppOptions opt_;
  std::unique_ptr<ConfigStore> config_;
  std::unique_ptr<FieldLayoutStore> layouts_;
  std::unique_ptr<CalibrationStore> calibs_;
  std::unique_ptr<Recorder> recorder_;
  ClockSync clock_;
  std::unique_ptr<Nt4Client> nt_;
  std::unique_ptr<HyperionNt> hnt_;
  std::unique_ptr<UdpTimeClient> udp_;
  SystemMonitor sysmon_;
  EventBus events_;

  std::mutex cams_mu_;
  std::map<std::string, std::shared_ptr<CameraPipeline>> pipes_;
  std::map<std::string, std::string> detected_;   // id -> v4l2 by-path (unconfigured devices)
  std::shared_ptr<const FieldLayout> layout_;
  std::string layout_name_;

  std::thread status_th_;
  std::atomic<bool> stop_{false};
  std::atomic<bool> shutdown_requested_{false}, restart_requested_{false};
  int64_t started_us_ = 0;
  std::mutex sys_mu_;
  SystemInfo last_sys_;
  bool last_nt_record_ = false, last_enabled_ = false;
  std::string nt_target_;
  std::optional<std::vector<discovery::Target>> test_candidates_;   // fault injection only
};

/// "10.TE.AM.2" for a team number (1..25599).
std::string team_to_address(int team);   // = discovery::team_to_address

}  // namespace hyperion
