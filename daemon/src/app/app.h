// oriond application: owns configuration, cameras, NT, time sync, recording and the event bus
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

#include "app/updater.h"
#include "config/config_store.h"
#include "net/governor.h"
#include "core/sysinfo.h"
#include "nt/clock_sync.h"
#include "nt/orion_nt.h"
#include "nt/nt4_client.h"
#include "objdet/model_store.h"
#include "objdet/npu_client.h"
#include "pipeline/calibration_service.h"
#include "pipeline/camera_pipeline.h"
#include "pose/field_layout.h"
#include "record/exporter.h"
#include "record/recorder.h"

namespace orion {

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
  VideoExporter& exporter() { return *exporter_; }
  // ---- object detection (docs/API.md Model, NpuStatus) ----
  objdet::ModelStore& models() { return *models_; }
  json models_json();
  json model_json(const std::string& id);   // null if unknown
  /// Camera ids whose objectDetection.model is `id`.
  std::vector<std::string> model_users(const std::string& id);
  /// After the model store changed: cameras reload what they use.
  void models_changed();
  json npu_json();
  /// Export recording `id` to MP4 (all cameras, or only `camera` when non-empty).
  bool start_export(const std::string& id, const std::string& camera, std::string& err, int& http_code);
  Updater& updater() { return *updater_; }
  ClockSync& clock() { return clock_; }
  EventBus& events() { return events_; }

  json status_json();
  /// Problems that do not belong to one camera: lost settings, name clashes with another
  /// coprocessor, a field layout that differs from robot code's, a failed update.
  std::vector<std::string> warnings();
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

  // ---- bandwidth (docs/API.md Settings.network / Status.network) ----
  struct FieldModeState {
    bool active = false;
    std::string setting = "auto";
    std::optional<bool> fms;
    std::string reason;
    std::optional<double> budget_bps;   // nullopt = unlimited
  };
  FieldModeState field_mode();
  bool robot_enabled() const { return hnt_->robot_enabled(); }
  net::PreviewGovernor& governor() { return *governor_; }
  /// Minimum interval between SSE `frame` events per camera and client.
  int64_t sse_frame_period_us() const { return sse_frame_period_us_.load(); }
  /// Fault injection: pretend the robot published fms_attached (nullopt = use NT).
  void set_fms_override(std::optional<bool> v);
  json network_json();

 private:
  void status_loop();
  void scan_devices();
  /// Announces this device to robot code and to other coprocessors (1 Hz).
  void publish_device();
  DeviceEntry self_entry() const;
  /// Share the NPU cores (and the CPUs for the object worker threads) between the cameras that
  /// run object detection. Called whenever a camera's configuration changes.
  void rebalance_objects();
  json recording_entry(const std::string& id);

  AppOptions opt_;
  std::unique_ptr<Updater> updater_;
  std::unique_ptr<ConfigStore> config_;
  std::unique_ptr<FieldLayoutStore> layouts_;
  std::unique_ptr<CalibrationStore> calibs_;
  std::unique_ptr<Recorder> recorder_;
  std::unique_ptr<VideoExporter> exporter_;
  std::unique_ptr<objdet::ModelStore> models_;
  objdet::NpuRuntime npu_;
  ClockSync clock_;
  std::unique_ptr<Nt4Client> nt_;
  std::unique_ptr<OrionNt> hnt_;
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
  std::vector<std::string> logged_warnings_;   // status thread
  std::string nt_target_;
  std::optional<std::vector<discovery::Target>> test_candidates_;   // fault injection only
  std::unique_ptr<net::PreviewGovernor> governor_;
  std::atomic<int64_t> sse_frame_period_us_{100'000};
  std::mutex net_mu_;
  NetworkSettings net_settings_;
  std::optional<bool> fms_override_;
  bool override_set_ = false;
  bool last_field_active_ = false;
};

/// "10.TE.AM.2" for a team number (1..25599).
std::string team_to_address(int team);   // = discovery::team_to_address

}  // namespace orion
