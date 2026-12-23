#include "app/app.h"

#include <unistd.h>

#include <algorithm>
#include <cstdlib>
#include <cmath>

#include "app/json_api.h"
#include "camera/v4l2_logic.h"
#include "core/fs.h"
#include "core/log.h"
#include "core/threads.h"
#include "core/time.h"
#include "net/traffic.h"
#include "orion/detector.h"
#include "orion_version.h"

namespace orion {

// ---- event bus -----------------------------------------------------------------------------------

void EventBus::post(const std::string& name, std::string data) {
  {
    std::lock_guard lk(mu_);
    q_.push_back({++seq_, name, std::move(data)});
    while (q_.size() > 256) q_.pop_front();
  }
  cv_.notify_all();
}

void EventBus::wake() { cv_.notify_all(); }

uint64_t EventBus::last_seq() const {
  std::lock_guard lk(mu_);
  return seq_;
}

std::vector<EventBus::Event> EventBus::since(uint64_t after, std::chrono::milliseconds timeout) {
  std::unique_lock lk(mu_);
  if (seq_ <= after) cv_.wait_for(lk, timeout);
  std::vector<Event> out;
  for (const auto& e : q_)
    if (e.seq > after) {
      out.push_back(e);
      if (out.size() >= 64) break;
    }
  return out;
}

// ---- helpers ---------------------------------------------------------------------------------------

std::string team_to_address(int team) { return discovery::team_to_address(team); }

// ---- app -------------------------------------------------------------------------------------------

App::App(AppOptions opt) : opt_(std::move(opt)) {}

App::~App() { stop(); }

bool App::start(std::string& err) {
  started_us_ = mono_us();
  const std::string& d = opt_.data_dir;
  for (const char* sub : {"", "/calibrations", "/fields", "/recordings", "/logs", "/models"}) fs::mkdirs(d + sub);
  if (!fs::is_dir(d)) {
    err = "data dir " + d + " does not exist and cannot be created";
    return false;
  }
  if (::access(d.c_str(), W_OK) != 0)
    log::error("data dir {} is NOT WRITABLE: configuration changes, calibrations and recordings cannot be saved", d);
  fs::cleanup_temp_files(d);
  log::start_files(d + "/logs");
  updater_ = std::make_unique<Updater>(d);
  config_ = std::make_unique<ConfigStore>(d + "/config.json");
  config_->load();
  layouts_ = std::make_unique<FieldLayoutStore>(d + "/fields");
  layouts_->load();
  calibs_ = std::make_unique<CalibrationStore>(d + "/calibrations");
  recorder_ = std::make_unique<Recorder>(d + "/recordings", [this] {
    ClockState c = clock_.state();
    return json{{"synced", c.synced},
                {"source", c.source == SyncSource::None ? json(nullptr) : json(sync_source_name(c.source))},
                {"offsetUs", c.offset_us},
                {"rttUs", c.rtt_us},
                {"jitterUs", c.jitter_us},
                {"steps", c.steps}};
  });
  recorder_->recover();
  // MP4 export holds still (SIGSTOP) while a recording runs: the SD card belongs to the recorder.
  exporter_ = std::make_unique<VideoExporter>(d + "/recordings", [this] { return recorder_->active(); });

  npu_ = objdet::discover_runtime();
  models_ = std::make_unique<objdet::ModelStore>(d + "/models");
  models_->set_allow_mock(npu_.mock);
  if (npu_.available())
    log::info("object detection: worker {}, runtime {}{}", npu_.worker, npu_.library, npu_.mock ? " (test runtime)" : "");
  else
    log::info("object detection unavailable: {}", npu_.reason);

  Settings s = config_->settings();
  std::string name = "orion-" + (s.hostname.empty() ? hostname() : s.hostname);
  nt_ = std::make_unique<Nt4Client>(clock_, name);
  hnt_ = std::make_unique<OrionNt>(*nt_, clock_);
  hnt_->setup(ORION_VERSION, device_id(sysmon_.sample(opt_.data_dir).net));
  udp_ = std::make_unique<UdpTimeClient>(clock_);
  // UDP time sync follows the host the NT session is connected to.
  nt_->on_link([this](const std::string& addr) { udp_->set_preferred(addr); });
  udp_->start();
  nt_->start();
  governor_ = std::make_unique<net::PreviewGovernor>([this] { return field_mode().budget_bps; });
  governor_->start();
  apply_settings();
  for (const auto& [id, cfg] : config_->cameras()) apply_camera(id);
  {
    SystemInfo si = sysmon_.sample(opt_.data_dir);   // so /status has system info from the start
    std::lock_guard lk(sys_mu_);
    last_sys_ = si;
  }
  status_th_ = std::thread([this] { status_loop(); });
  log::info("oriond {} ({}) started; data dir {}; detector SIMD {}", ORION_VERSION, ORION_GIT_SHA, d,
            Detector::simd_backend());
  return true;
}

void App::stop() {
  if (stop_.exchange(true)) return;
  if (status_th_.joinable()) status_th_.join();
  if (exporter_) exporter_->stop();
  if (recorder_) recorder_->stop("shutdown");
  std::map<std::string, std::shared_ptr<CameraPipeline>> pipes;
  {
    std::lock_guard lk(cams_mu_);
    pipes.swap(pipes_);
  }
  for (auto& [id, p] : pipes) p->stop();
  pipes.clear();
  if (governor_) governor_->stop();
  if (udp_) udp_->stop();
  if (nt_) nt_->stop();
  log::info("oriond stopped");
  log::stop_files();
}

App::FieldModeState App::field_mode() {
  FieldModeState f;
  NetworkSettings ns;
  bool ovr;
  std::optional<bool> ov;
  {
    std::lock_guard lk(net_mu_);
    ns = net_settings_;
    ovr = override_set_;
    ov = fms_override_;
  }
  f.setting = ns.field_mode;
  f.fms = ovr ? ov : (hnt_ ? hnt_->fms_attached() : std::nullopt);
  if (ns.field_mode == "on") {
    f.active = true;
    f.reason = "forced_on";
  } else if (ns.field_mode == "off") {
    f.reason = "forced_off";
  } else if (!f.fms) {
    f.reason = "no_fms_topic";
  } else {
    f.active = *f.fms;
    f.reason = *f.fms ? "fms_attached" : "fms_not_attached";
  }
  if (f.active) f.budget_bps = ns.competition_budget_mbps * 1e6;
  else if (ns.home_budget_mbps) f.budget_bps = *ns.home_budget_mbps * 1e6;
  {
    std::lock_guard lk(net_mu_);
    if (f.active != last_field_active_) {
      last_field_active_ = f.active;
      log::info("field mode {} ({}): HTTP budget {}", f.active ? "ON" : "off", f.reason,
                f.budget_bps ? net::mbit_str(*f.budget_bps) + " Mbit/s" : std::string("unlimited"));
    }
  }
  return f;
}

void App::set_fms_override(std::optional<bool> v) {
  std::lock_guard lk(net_mu_);
  override_set_ = v.has_value();
  fms_override_ = v;
}

json App::network_json() {
  const FieldModeState f = field_mode();
  const auto t = net::Traffic::instance().snapshot();
  auto mb = [&](net::Cat c) { return std::round(t.bps[size_t(c)] / 1e3) / 1e3; };
  const double preview = mb(net::Cat::Preview), sse = mb(net::Cat::Sse), api = mb(net::Cat::Api);
  auto info = governor_ ? governor_->info() : net::PreviewGovernor::Info{};
  json streams = json::array();
  int reduced = 0;
  net::Level worst{1e9, 1, 100};
  for (const auto& si : info.streams) {
    if (!(si.effective == si.requested)) {
      ++reduced;
      worst.fps = std::min(worst.fps, si.effective.fps);
      worst.scale = std::max(worst.scale, si.effective.scale);
      worst.quality = std::min(worst.quality, si.effective.quality);
    }
    streams.push_back({{"camera", si.camera},
                       {"client", si.client},
                       {"loopback", !si.radio},
                       {"requested", {{"fps", si.requested.fps}, {"scale", si.requested.scale}, {"quality", si.requested.quality}}},
                       {"effective", {{"fps", si.effective.fps}, {"scale", si.effective.scale}, {"quality", si.effective.quality}}},
                       {"mbps", std::round(si.bps / 1e3) / 1e3}});
  }
  json reason = nullptr;
  if (info.limited && f.budget_bps) {
    std::string r = "budget " + net::mbit_str(*f.budget_bps) + " Mbit/s (" +
                    (f.active ? "field mode: " + f.reason : std::string("home budget")) + "): " + std::to_string(reduced) +
                    " preview" + (reduced == 1 ? "" : "s") + " reduced (down to " +
                    net::mbit_str(worst.fps * 1e6) + " fps / scale " + std::to_string(worst.scale) +
                    " / quality " + std::to_string(worst.quality) + ")";
    if (info.at_floor)
      r += info.over_at_floor ? "; previews at the floor (about 160x120 @ 2 fps) and still over the budget"
                              : "; previews at the floor (about 160x120 @ 2 fps)";
    if (info.refused_recently > 0)
      r += "; " + std::to_string(info.refused_recently) + " new preview" + (info.refused_recently == 1 ? "" : "s") +
           " refused (503 bandwidth) in the last 10 s";
    reason = r;
  }
  return {{"fieldMode", {{"active", f.active}, {"setting", f.setting}, {"fmsAttached", f.fms ? json(*f.fms) : json(nullptr)},
                         {"reason", f.reason}}},
          {"budgetMbps", f.budget_bps ? json(*f.budget_bps / 1e6) : json(nullptr)},
          {"usage",
           {{"windowS", net::Traffic::kWindowS},
            {"totalMbps", std::round((preview + sse + api) * 1e3) / 1e3},
            {"previewMbps", preview},
            {"sseMbps", sse},
            {"apiMbps", api},
            {"loopbackMbps", mb(net::Cat::Loopback)},
            {"ntMbps", mb(net::Cat::Nt)},
            {"totalBytes",
             {{"preview", t.total[size_t(net::Cat::Preview)]},
              {"sse", t.total[size_t(net::Cat::Sse)]},
              {"api", t.total[size_t(net::Cat::Api)]},
              {"nt", t.total[size_t(net::Cat::Nt)]},
              {"loopback", t.total[size_t(net::Cat::Loopback)]}}}}},
          {"limited", info.limited && f.budget_bps.has_value()},
          {"limitedReason", reason},
          {"streams", streams}};
}

std::string App::nt_server_target() const { return nt_target_; }

void App::set_test_candidates(std::optional<std::vector<discovery::Target>> c) {
  {
    std::lock_guard lk(cams_mu_);
    test_candidates_ = std::move(c);
  }
  apply_settings();
}

void App::apply_settings(bool reload_layout) {
  Settings s = config_->settings();
  // Robot discovery: an explicit ntServer wins; otherwise the team number gives WPILib's
  // candidate list (see nt/discovery.cpp), all tried in parallel on every reconnect attempt.
  std::vector<discovery::Target> targets;
  std::string mode = "none";
  if (s.nt_server && !s.nt_server->empty()) {
    std::string err;
    if (auto t = discovery::parse_server(*s.nt_server, err)) {
      targets = {*t};
      mode = "explicit";
    } else {
      log::error("ntServer '{}' is invalid ({}); not connecting", *s.nt_server, err);
    }
  } else if (s.team_number) {
    targets = discovery::team_targets(*s.team_number);
    mode = "team";
    std::lock_guard lk(cams_mu_);
    if (test_candidates_) {
      targets = *test_candidates_;
      mode = "team-test";
    }
  }
  // settings.hostname is the device name: it sets the NT client identity orion-<name> (applied
  // live, reconnecting). The OS hostname (status.hostname) is not changed: that needs root and
  // belongs to the OS image.
  nt_->set_name("orion-" + (s.hostname.empty() ? hostname() : s.hostname));
  std::string target_key = mode;
  for (const auto& t : targets) target_key += " " + t.str();
  if (target_key != nt_target_) {
    if (targets.empty()) log::info("NT server: (none configured)");
    else if (mode == "explicit") log::info("NT server: {}", targets[0].str());
    else {
      std::string list;
      for (const auto& t : targets) list += (list.empty() ? "" : ", ") + t.host;
      log::info("NT server candidates (team {}): {}", s.team_number ? *s.team_number : 0, list);
    }
    nt_target_ = target_key;
    nt_->set_targets(targets, mode);
    // Test-only override of the UDP time-server port (the spec port is 5809).
    int udp_port = 5809;
    if (const char* e = std::getenv("ORION_TIMESYNC_PORT")) udp_port = std::clamp(std::atoi(e), 1, 65535);
    std::vector<std::string> hosts;
    for (const auto& t : targets) hosts.push_back(t.host);
    udp_->set_hosts(hosts, udp_port);
  }
  {
    std::lock_guard lk(net_mu_);
    net_settings_ = s.network;
  }
  sse_frame_period_us_ = int64_t(1e6 / std::clamp(s.network.sse_frame_hz, 1.0, 30.0));
  if (hnt_)
    hnt_->set_convenience_period_us(!s.network.nt_convenience_hz ? 0
                                    : *s.network.nt_convenience_hz <= 0 ? -1
                                    : int64_t(1e6 / *s.network.nt_convenience_hz));
  recorder_->set_limits(s.recording.max_disk_use_mb, s.recording.reserve_free_mb, s.recording.raw_jpeg_quality,
                        s.recording.max_fps);
  if (exporter_) exporter_->set_reserve_mb(s.recording.reserve_free_mb);
  std::string ln = s.field_layout.empty() ? FieldLayoutStore::kDefault : s.field_layout;
  {
    std::lock_guard lk(cams_mu_);
    if (ln == layout_name_ && layout_ && !reload_layout) return;   // unchanged: keep the same object
  }
  auto lay = layouts_->get(ln);
  if (!lay) {
    log::error("field layout '{}' not found; using {}", ln, FieldLayoutStore::kDefault);
    ln = FieldLayoutStore::kDefault;
    lay = layouts_->get(ln);
  }
  std::shared_ptr<const FieldLayout> nl = lay ? std::make_shared<const FieldLayout>(std::move(*lay)) : nullptr;
  std::vector<std::shared_ptr<CameraPipeline>> ps;
  {
    std::lock_guard lk(cams_mu_);
    layout_ = nl;
    layout_name_ = ln;
    for (auto& [id, p] : pipes_) ps.push_back(p);
  }
  for (auto& p : ps) p->set_layout(nl);
}

std::shared_ptr<const FieldLayout> App::active_layout() {
  std::lock_guard lk(cams_mu_);
  return layout_;
}

void App::apply_camera(const std::string& id) {
  auto cfg = config_->camera(id);
  std::shared_ptr<CameraPipeline> p;
  std::shared_ptr<const FieldLayout> lay;
  if (!cfg) {
    forget_camera(id);
    return;
  }
  {
    std::lock_guard lk(cams_mu_);
    lay = layout_;
    auto it = pipes_.find(id);
    if (it == pipes_.end()) {
      // CPU plan slot: the lowest one no running pipeline uses.
      std::vector<int> used;
      for (const auto& [pid, pp] : pipes_) used.push_back(pp->index());
      const int index = free_pipeline_index(used);
      CameraPipeline::Deps deps;
      deps.nt = hnt_.get();
      deps.clock = &clock_;
      deps.recorder = recorder_.get();
      deps.calibrations = calibs_.get();
      deps.data_dir = opt_.data_dir;
      deps.on_identity = [this](const std::string& cid, const std::string& name, const std::string& usb) {
        // Atomic: a PUT or DELETE of this camera may run concurrently on the HTTP thread.
        std::string e;
        if (!config_->update_camera(cid, [&](CameraConfig& c) {
              if (c.last_device_name == name && c.last_usb_path == usb) return false;
              c.last_device_name = name;
              c.last_usb_path = usb;
              return true;
            }, &e))
          log::warn("cannot persist camera identity: {}", e);
      };
      deps.on_frame = [this] { events_.wake(); };
      deps.models = models_.get();
      deps.npu = &npu_;
      p = std::make_shared<CameraPipeline>(id, index, std::move(deps));
      p->calibration().on_change([this, id] { post_calibration_event(id); });
      pipes_[id] = p;
    } else {
      p = it->second;
    }
    detected_.erase(id);
  }
  p->configure(*cfg, lay);
  rebalance_objects();
}

void App::rebalance_objects() {
  // Which cameras run object detection, in id order (stable across calls).
  struct Want {
    std::shared_ptr<CameraPipeline> pipe;
    int parallelism = 0;
  };
  std::vector<Want> wants;
  std::vector<std::shared_ptr<CameraPipeline>> idle;
  std::vector<int> used_slots;
  std::vector<std::pair<std::string, std::shared_ptr<CameraPipeline>>> pipes;
  {
    std::lock_guard lk(cams_mu_);
    for (const auto& [id, p] : pipes_) {
      used_slots.push_back(p->index());
      pipes.push_back({id, p});
    }
  }
  for (const auto& [id, p] : pipes) {
    auto cfg = config_->camera(id);
    if (cfg && cfg->enabled && cfg->object_detection.enabled && !cfg->object_detection.model.empty())
      wants.push_back({p, cfg->object_detection.parallelism});
    else idle.push_back(p);
  }
  // Worker threads: the A76 pair of a camera slot nobody uses, if there is one (a single-camera
  // setup); otherwise the A55 cores, away from the tag pipelines.
  const std::vector<int> avail = available_cpus();
  std::vector<int> cpus;
  for (int slot = 0; slot < 2; ++slot) {
    if (std::find(used_slots.begin(), used_slots.end(), slot) != used_slots.end()) continue;
    for (int c : plan_cpus(slot, avail).pipeline) cpus.push_back(c);
  }
  if (cpus.empty()) cpus = background_cpus(avail);
  // NPU cores: an explicit `parallelism` is honoured; "auto" cameras share what is left equally
  // (at least one each). With more instances than cores, cores are shared.
  const int cores = std::max(1, npu_.cores);
  int fixed = 0, autos = 0;
  for (const auto& w : wants) {
    if (w.parallelism > 0) fixed += std::min(w.parallelism, cores);
    else ++autos;
  }
  const int left = std::max(0, cores - fixed);
  int next = 0, auto_seen = 0;
  for (const auto& w : wants) {
    int n;
    if (w.parallelism > 0) n = std::min(w.parallelism, cores);
    else n = std::max(1, left / std::max(1, autos) + (auto_seen++ < left % std::max(1, autos) ? 1 : 0));
    std::vector<int> mine;
    for (int k = 0; k < n; ++k) mine.push_back(next++ % cores);
    w.pipe->set_object_resources(mine, cpus);
  }
  for (const auto& p : idle) p->set_object_resources({}, cpus);
}

void App::models_changed() {
  std::vector<std::shared_ptr<CameraPipeline>> pipes;
  {
    std::lock_guard lk(cams_mu_);
    for (const auto& [id, p] : pipes_) pipes.push_back(p);
  }
  for (const auto& p : pipes) p->models_changed();
}

std::vector<std::string> App::model_users(const std::string& id) {
  std::vector<std::string> out;
  for (const auto& [cid, cfg] : config_->cameras())
    if (cfg.object_detection.model == id) out.push_back(cid);
  return out;
}

json App::models_json() {
  json out = json::array();
  for (const auto& m : models_->list()) out.push_back(objdet::ModelStore::to_json(m, model_users(m.id)));
  return out;
}

json App::model_json(const std::string& id) {
  auto m = models_->get(id);
  if (!m) return nullptr;
  return objdet::ModelStore::to_json(*m, model_users(id));
}

json App::npu_json() {
  std::string api, drv;
  objdet::runtime_versions(api, drv);
  auto str = [](const std::string& v) { return v.empty() ? json(nullptr) : json(v); };
  const auto load = objdet::read_npu_load();
  return {{"available", npu_.available()},
          {"reason", str(npu_.reason)},
          {"worker", str(npu_.worker)},
          {"library", str(npu_.library)},
          {"runtime", str(api)},
          {"driver", str(drv)},
          {"cores", npu_.cores},
          {"loadPercent", load ? json(*load) : json(nullptr)},
          {"mock", npu_.mock}};
}

void App::forget_camera(const std::string& id) {
  std::shared_ptr<CameraPipeline> p;
  {
    std::lock_guard lk(cams_mu_);
    auto it = pipes_.find(id);
    if (it == pipes_.end()) return;
    p = it->second;
    pipes_.erase(it);
  }
  p->stop();
  // Frames queued for the recorder point into this pipeline's frame pools, which die with it.
  if (recorder_) recorder_->drop_camera(id);
  rebalance_objects();
}

std::shared_ptr<CameraPipeline> App::pipeline(const std::string& id) {
  std::lock_guard lk(cams_mu_);
  auto it = pipes_.find(id);
  return it == pipes_.end() ? nullptr : it->second;
}

std::vector<std::string> App::camera_ids() {
  std::vector<std::string> ids;
  for (const auto& [id, c] : config_->cameras()) ids.push_back(id);
  std::lock_guard lk(cams_mu_);
  for (const auto& [id, path] : detected_)
    if (std::find(ids.begin(), ids.end(), id) == ids.end()) ids.push_back(id);
  return ids;
}

bool App::camera_known(const std::string& id) {
  if (config_->camera(id)) return true;
  std::lock_guard lk(cams_mu_);
  return detected_.count(id) > 0;
}

json App::camera_json(const std::string& id) {
  auto cfg = config_->camera(id);
  std::string detected_path;
  {
    std::lock_guard lk(cams_mu_);
    auto it = detected_.find(id);
    if (it != detected_.end()) detected_path = it->second;
  }
  if (!cfg && detected_path.empty()) return nullptr;
  auto p = pipeline(id);
  json j;
  j["id"] = id;
  // false: a detected device with no saved configuration (its config below is a proposal)
  j["configured"] = bool(cfg);
  if (cfg) {
    j["config"] = to_json(*cfg);
  } else {
    CameraConfig c;
    c.enabled = false;
    c.source = "v4l2:" + detected_path;
    c.nickname = "cam" + std::to_string(config_->cameras().size());
    j["config"] = to_json(c);
  }
  CameraStatusData st;
  if (p) {
    st = p->status();
  } else {
    st.id = id;
    st.nickname = j["config"]["nickname"];
  }
  j["status"] = api::camera_status(st);
  json modes = json::array(), controls = json::array();
  DeviceInfo dev;
  if (p) {
    for (const auto& m : p->modes()) modes.push_back(api::video_mode(m));
    for (const auto& c : p->controls()) controls.push_back(api::control(c));
    dev = p->device();
  }
  if (dev.usb_path.empty()) dev.usb_path = detected_path;
  j["modes"] = modes;
  j["controls"] = controls;
  j["device"] = {{"name", dev.name}, {"usbPath", dev.usb_path}, {"driver", dev.driver}};
  api::sanitize_numbers(j);
  return j;
}

json App::settings_json() { return to_json(config_->settings()); }

DeviceEntry App::self_entry() const {
  DeviceEntry e;
  e.id = hnt_->device_id();
  const Settings s = config_->settings();
  e.name = s.hostname.empty() ? hostname() : s.hostname;
  e.version = ORION_VERSION;
  for (const auto& [id, c] : config_->cameras())
    if (c.enabled) e.cameras.push_back(c.nickname);
  return e;
}

std::vector<std::string> App::warnings() {
  std::vector<std::string> out;
  if (!config_->load_warning().empty()) out.push_back(config_->load_warning());
  if (const auto e = config_->last_save_error(); !e.empty())
    out.push_back("Settings could not be saved (" + e + "): changes are lost at the next restart");
  for (auto& c : device_conflicts(self_entry(), hnt_->other_devices())) out.push_back(std::move(c));
  if (const auto robot = hnt_->robot_field_layout(); !robot.empty())
    if (const auto lay = active_layout())
      if (const auto diff = field_layout_difference(*lay, robot); !diff.empty())
        out.push_back("Robot code uses another field layout than '" + lay->name + "': " + diff +
                      ". Poses are computed with the layout selected here; select the same one on both sides");
  if (auto w = updater_->warning(); !w.empty()) out.push_back(std::move(w));
  return out;
}

void App::publish_device() {
  const auto own = warnings();
  for (const auto& w : own)
    if (std::find(logged_warnings_.begin(), logged_warnings_.end(), w) == logged_warnings_.end()) log::warn("{}", w);
  logged_warnings_ = own;
  const DeviceEntry self = self_entry();
  DeviceReport r;
  r.name = self.name;
  r.cameras = self.cameras;
  r.warnings = own;
  if (const auto lay = active_layout()) r.field_layout = lay->name;
  for (const auto& id : camera_ids()) {
    auto p = pipeline(id);
    if (!p) continue;
    const CameraStatusData st = p->status();
    for (const auto& w : st.warnings) r.warnings.push_back(st.nickname + ": " + w);
  }
  if (r.warnings.size() > 32) r.warnings.resize(32);
  hnt_->publish_device(r);
}

json App::status_json() {
  json cams = json::array();
  for (const auto& id : camera_ids()) {
    auto p = pipeline(id);
    if (p) {
      cams.push_back(api::camera_status(p->status()));
    } else {
      CameraStatusData st;
      st.id = id;
      if (auto c = config_->camera(id)) st.nickname = c->nickname;
      cams.push_back(api::camera_status(st));
    }
  }
  NtStatus ns = nt_->status();
  const std::string udp_target = udp_->current();
  json cands = json::array();
  {
    const int64_t now_us = mono_us();
    for (const auto& c : ns.candidates)
      cands.push_back({{"host", c.host},
                       {"port", c.port},
                       {"address", c.address.empty() ? json(nullptr) : json(c.address)},
                       {"connected", !ns.connected_host.empty() && c.host == ns.connected_host && ns.connected},
                       {"lastError", c.last_error.empty() ? json(nullptr) : json(c.last_error)},
                       {"lastAttemptAgeMs", c.last_attempt_us ? json((now_us - c.last_attempt_us) / 1000) : json(nullptr)}});
  }
  ClockState cs = clock_.state();
  Settings s = config_->settings();
  SystemInfo si;
  {
    std::lock_guard lk(sys_mu_);
    si = last_sys_;
  }
  json trips = json::array(), net = json::array();
  for (const auto& t : si.trips)
    trips.push_back({{"zone", t.zone}, {"zoneType", t.zone_type}, {"type", t.type}, {"tempC", t.temp_c}});
  for (const auto& n : si.net)
    net.push_back({{"name", n.name}, {"mac", n.mac}, {"operstate", n.operstate},
                   {"speedMbps", n.speed_mbps ? json(*n.speed_mbps) : json(nullptr)},
                   {"ipv4", n.ipv4}, {"ipv6", n.ipv6}});
  const DeviceEntry self = self_entry();
  json others = json::array();
  for (const auto& o : hnt_->other_devices())
    others.push_back({{"id", o.id}, {"name", o.name}, {"version", o.version}, {"cameras", o.cameras}});
  json j = {
      {"version", ORION_VERSION},
      {"gitSha", ORION_GIT_SHA},
      {"hostname", hostname()},
      {"uptimeS", double(mono_us() - started_us_) / 1e6},
      {"simdBackend", Detector::simd_backend()},
      {"nt",
       {{"connected", ns.connected},
        {"server", ns.server},
        {"teamNumber", s.team_number ? json(*s.team_number) : json(nullptr)},
        {"timeSynced", cs.synced},
        {"syncSource", cs.source == SyncSource::None ? json(nullptr) : json(sync_source_name(cs.source))},
        {"rttUs", cs.rtt_us},
        {"offsetUs", cs.offset_us},
        {"jitterUs", cs.jitter_us},
        {"lastSyncAgeMs", cs.last_sync_age_ms},
        {"syncSteps", cs.steps},
        {"protocol", ns.protocol},
        {"lastError", ns.last_error.empty() ? json(nullptr) : json(ns.last_error)},
        {"connects", ns.connects},
        {"malformed", ns.malformed},
        {"udpAlive", cs.udp_alive},
        {"discovery", ns.mode},
        {"candidates", cands},
        {"connectedHost", ns.connected_host.empty() ? json(nullptr) : json(ns.connected_host)},
        {"connectedAddress", ns.connected_address.empty() ? json(nullptr) : json(ns.connected_address)},
        {"udpTarget", udp_target.empty() ? json(nullptr) : json(udp_target)}}},
      {"system",
       {{"cpuTempC", si.cpu_temp_c ? json(*si.cpu_temp_c) : json(nullptr)},
        {"cpuLoad", si.cpu_load},
        {"cpuFreqMHz", si.cpu_freq_mhz},
        {"memUsedMb", si.mem_used_mb},
        {"memTotalMb", si.mem_total_mb},
        {"diskFreeMb", si.disk_free_mb},
        {"diskTotalMb", si.disk_total_mb},
        {"throttled", si.throttled},
        {"rssKb", rss_kb()},
        {"openFds", open_fd_count()},
        {"deviceModel", si.device_model.empty() ? json(nullptr) : json(si.device_model)},
        {"throttleTempC", si.throttle_temp_c ? json(*si.throttle_temp_c) : json(nullptr)},
        {"criticalTempC", si.critical_temp_c ? json(*si.critical_temp_c) : json(nullptr)},
        {"throttledAboveC", si.throttled_above_c},
        {"thermalTrips", trips},
        {"network", net}}},
      {"cameras", cams},
      {"warnings", warnings()},
      {"device", {{"id", self.id}, {"name", self.name}}},
      {"otherDevices", others},
      {"recording", api::recording_state(recorder_->state())},
      {"network", network_json()},
      {"npu", npu_json()},
  };
  api::sanitize_numbers(j);
  return j;
}

void App::scan_devices() {
  auto cams = config_->cameras();
  std::vector<std::string> configured_ids;
  for (const auto& [id, c] : cams) configured_ids.push_back(id);
  // One entry per physical camera: udev's legacy "-usb-" and newer "-usbvN-" by-path links for the
  // same device would otherwise show a configured camera again as a "new camera".
  std::map<std::string, std::string> unconfigured;
  for (const auto& d : v4l2::unconfigured_devices(v4l2::list_devices(), configured_ids))
    unconfigured[d.id] = d.by_path.empty() ? d.dev : d.by_path.substr(d.by_path.rfind('/') + 1);
  std::lock_guard lk(cams_mu_);
  for (auto& [id, path] : unconfigured)
    if (!detected_.count(id)) log::info("detected new camera {} at {} (not configured)", id, path);
  detected_ = std::move(unconfigured);
}

void App::post_recording_event() { events_.post("recording", dump_json(api::recording_state(recorder_->state()))); }

void App::post_calibration_event(const std::string& cam) {
  auto p = pipeline(cam);
  if (!p) return;
  json j = p->calibration().to_json();
  api::sanitize_numbers(j);
  events_.post("calibration", dump_json(j));
}

bool App::start_recording(const std::string& label, const std::vector<std::string>& want, const std::string& trigger,
                          std::string& err) {
  Settings s = config_->settings();
  std::vector<std::string> ids = want.empty() ? s.recording.cameras : want;
  std::vector<RecCameraInfo> infos;
  for (const auto& id : camera_ids()) {
    if (!ids.empty() && std::find(ids.begin(), ids.end(), id) == ids.end()) continue;
    auto p = pipeline(id);
    if (!p) continue;
    CameraStatusData st = p->status();
    if (!st.streaming || !st.mode) continue;
    RecCameraInfo ci;
    ci.id = id;
    ci.nickname = st.nickname;
    ci.width = st.mode->width;
    ci.height = st.mode->height;
    ci.fps = st.mode->fps;
    ci.format = st.mode->format;
    CameraConfig cfg = p->config();
    json cal = nullptr;
    if (auto c = calibs_->get(id, ci.width, ci.height)) cal = calibration_to_json(*c);
    ci.meta = {{"mode", to_json(*st.mode)}, {"config", to_json(cfg)}, {"calibration", cal}, {"device", p->device().name}};
    infos.push_back(std::move(ci));
  }
  for (const auto& id : want)
    if (!camera_known(id)) {
      err = "unknown camera " + id;
      return false;
    }
  recorder_->enforce_retention();
  std::string match = hnt_->match();
  if (!recorder_->start(label, match, trigger, infos, err)) return false;
  log::info("recording started ({}): {} camera(s)", trigger, infos.size());
  post_recording_event();
  return true;
}

void App::stop_recording(const std::string& why) {
  if (!recorder_->active()) return;
  recorder_->stop(why);
  log::info("recording stopped ({})", why);
  post_recording_event();
}

json App::recording_entry(const std::string& id) {
  if (!fs::safe_component(id)) return nullptr;
  std::string d = recorder_->dir() + "/" + id;
  if (!fs::is_dir(d)) return nullptr;
  json files = json::array();
  std::string label, match;
  double duration = 0;
  bool synced = false;
  std::optional<int64_t> start_wall;
  for (const auto& n : fs::list_dir(d)) {
    if (!n.ends_with(".json")) continue;
    auto text = fs::read_file(d + "/" + n, 1 << 20);
    if (!text) continue;
    json m = json::parse(*text, nullptr, false);
    if (m.is_discarded() || !m.is_object()) continue;
    // A value of the wrong type (a sidecar edited by hand) counts as missing.
    auto get = [&](const char* k, auto otherwise) {
      const json dflt = otherwise;
      if (!m.contains(k)) return otherwise;
      const json& v = m[k];
      const bool same = dflt.is_number() ? v.is_number() : v.type() == dflt.type();
      return same ? v.get<decltype(otherwise)>() : otherwise;
    };
    std::string video = get("video", std::string()), index = get("index", std::string());
    auto num_or_null = [&](const char* k) { return m.contains(k) && m[k].is_number() ? m[k] : json(nullptr); };
    label = get("label", std::string());
    if (m.contains("match") && m["match"].is_string()) match = m["match"];
    synced = synced || get("startSynced", false);
    if (m.contains("startWallMs") && m["startWallMs"].is_number_integer()) start_wall = m["startWallMs"].get<int64_t>();
    // From the CSV: duration (last capture_mono - first) and the robot (log) time of video time 0,
    // from the first TIME_SYNCED frame: capture_server_us - (capture_mono_us - startMonoUs).
    json video_start_server = nullptr;
    auto csv = fs::read_file(d + "/" + index, size_t(256) << 20);
    if (csv && csv->size() > 80) {
      auto first_nl = csv->find('\n');
      auto second = csv->find('\n', first_nl + 1);
      auto last_end = csv->find_last_not_of('\n');
      auto last_start = csv->rfind('\n', last_end);
      if (second != std::string::npos && last_start != std::string::npos && last_start > first_nl) {
        auto field = [](const std::string& line, int k) -> int64_t {
          size_t a = 0;
          for (int i = 0; i < k && a != std::string::npos; ++i) a = line.find(',', a) + 1;
          if (a == 0 || a == std::string::npos) return 0;
          return std::atoll(line.c_str() + a);
        };
        int64_t t0 = field(csv->substr(first_nl + 1, second - first_nl - 1), 1);
        int64_t t1 = field(csv->substr(last_start + 1, last_end - last_start), 1);
        duration = std::max(duration, double(t1 - t0) / 1e6);
        if (m.contains("startMonoUs") && m["startMonoUs"].is_number_integer()) {
          const int64_t start_mono = m["startMonoUs"].get<int64_t>();
          for (size_t a = first_nl + 1; a < csv->size();) {
            size_t e = csv->find('\n', a);
            if (e == std::string::npos) e = csv->size();
            std::string line = csv->substr(a, e - a);
            if (field(line, 3) == 1) {
              video_start_server = field(line, 2) - (field(line, 1) - start_mono);
              break;
            }
            a = e + 1;
          }
        }
      }
    }
    files.push_back({{"camera", get("camera", std::string())},
                     {"video", video},
                     {"index", index},
                     {"meta", n},
                     {"frames", get("frames", 0)},
                     {"width", get("width", 0)},
                     {"height", get("height", 0)},
                     {"complete", get("complete", false)},
                     {"interrupted", get("interrupted", false)},
                     {"startMonoUs", num_or_null("startMonoUs")},
                     {"startServerUs", num_or_null("startServerUs")},
                     {"startSynced", get("startSynced", false)},
                     {"videoStartServerUs", video_start_server},
                     // additive: the H.264 MP4 made by POST /recordings/{id}/export, if any
                     {"mp4", !video.empty() && fs::exists(d + "/" + export_output_name(video))
                                 ? json(export_output_name(video))
                                 : json(nullptr)}});
  }
  std::string started = "";
  if (start_wall && *start_wall > 1'600'000'000'000ll) {
    std::time_t t = std::time_t(*start_wall / 1000);
    std::tm tm;
    gmtime_r(&t, &tm);
    char buf[32];
    std::strftime(buf, sizeof buf, "%Y-%m-%dT%H:%M:%SZ", &tm);
    started = buf;
  }
  return {{"id", id},
          {"label", label},
          {"match", match.empty() ? json(nullptr) : json(match)},
          {"startedAt", started.empty() ? json(nullptr) : json(started)},
          {"durationS", duration},
          {"sizeBytes", fs::tree_size(d)},
          {"timeSynced", synced},
          {"files", files}};
}

json App::recordings_json() {
  json out = json::array();
  auto names = fs::list_dir(recorder_->dir());
  std::sort(names.rbegin(), names.rend());
  for (const auto& n : names) {
    json e = recording_entry(n);
    if (!e.is_null()) out.push_back(e);
  }
  return out;
}

json App::recording_json(const std::string& id) { return recording_entry(id); }

bool App::start_export(const std::string& id, const std::string& camera, std::string& err, int& http_code) {
  json r = recording_entry(id);
  if (r.is_null()) {
    err = "unknown recording";
    http_code = 404;
    return false;
  }
  RecordingState st = recorder_->state();
  if (st.active && st.id == id) {
    err = "recording is in progress";
    http_code = 409;
    return false;
  }
  std::vector<ExportItem> items;
  for (const auto& f : r["files"]) {
    const std::string video = f.value("video", "");
    if (video.empty() || !fs::safe_component(video)) continue;
    if (!camera.empty() && f.value("camera", "") != camera) continue;
    // All cameras: only the ones not converted yet. One camera: convert again if asked.
    if (camera.empty() && f.contains("mp4") && f["mp4"].is_string()) continue;
    items.push_back({video, export_output_name(video), f.value("camera", ""), f.value("width", 0), f.value("height", 0),
                     f.value("frames", int64_t(0))});
  }
  if (items.empty()) {
    err = r["files"].empty()  ? "recording has no video"
          : camera.empty()    ? "nothing to export: every video of this recording already has an MP4"
                              : "no video from camera " + camera + " in this recording";
    http_code = 404;
    return false;
  }
  return exporter_->start(id, std::move(items), err, http_code);
}

void App::reload_all() {
  apply_settings(true);
  std::vector<std::string> configured;
  for (const auto& [id, c] : config_->cameras()) configured.push_back(id);
  std::vector<std::string> running;
  {
    std::lock_guard lk(cams_mu_);
    for (auto& [id, p] : pipes_) running.push_back(id);
  }
  for (const auto& id : running)
    if (std::find(configured.begin(), configured.end(), id) == configured.end()) forget_camera(id);
  for (const auto& id : configured) apply_camera(id);
}

void App::status_loop() {
  set_thread_name("status");
  pin_current_thread(background_cpus(available_cpus()));
  int64_t next = mono_us(), last_sys = 0, last_nt_status = 0, last_scan = 0, last_retention = 0, last_rec_evt = 0;
  bool was_recording = false;
  while (!stop_) {
    next += 250'000;
    sleep_until_mono_us(next);
    if (stop_) break;
    const int64_t now = mono_us();
    if (now - next > 1'000'000) next = now;   // we fell behind; do not burst
    if (now - last_sys >= 1'000'000) {
      last_sys = now;
      SystemInfo si = sysmon_.sample(opt_.data_dir);
      std::lock_guard lk(sys_mu_);
      last_sys_ = si;
    }
    if (now - last_nt_status >= 1'000'000) {
      last_nt_status = now;
      double t;
      {
        std::lock_guard lk(sys_mu_);
        t = last_sys_.cpu_temp_c.value_or(NAN);
      }
      hnt_->publish_status(t);
      publish_device();
    }
    if (now - last_scan >= 2'000'000) {
      last_scan = now;
      scan_devices();
    }
    // Recording triggers: NT request, auto-record while enabled.
    Settings s = config_->settings();
    bool nt_rec = hnt_->record_requested();
    bool enabled = hnt_->robot_enabled() && nt_->connected();
    if (nt_rec != last_nt_record_) {
      last_nt_record_ = nt_rec;
      std::string err;
      if (nt_rec && !recorder_->active()) {
        if (!start_recording("", {}, "nt", err)) log::warn("NT record request: cannot start: {}", err);
      } else if (!nt_rec && recorder_->active() && recorder_->state().trigger == "nt") {
        stop_recording("nt");
      }
    }
    if (enabled != last_enabled_) log::info("robot {}", enabled ? "enabled" : "disabled");
    if (s.recording.auto_record_on_enable && enabled != last_enabled_) {
      std::string err;
      if (enabled && !recorder_->active()) {
        if (!start_recording("", {}, "auto", err)) log::warn("auto-record: cannot start: {}", err);
      } else if (!enabled && recorder_->active() && recorder_->state().trigger == "auto") {
        stop_recording("auto");
      }
    }
    last_enabled_ = enabled;
    bool rec = recorder_->active();
    if (rec && now - last_rec_evt >= 1'000'000) {
      last_rec_evt = now;
      post_recording_event();
    }
    if (rec != was_recording) {
      was_recording = rec;
      post_recording_event();   // includes stops caused by errors (disk full)
    }
    if (now - last_retention >= 30'000'000) {
      last_retention = now;
      recorder_->enforce_retention();
    }
    events_.post("status", dump_json(status_json()));
  }
}

}  // namespace orion
