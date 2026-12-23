#include "pipeline/camera_pipeline.h"

#include <unistd.h>

#include <algorithm>
#include <array>
#include <cmath>
#include <cstring>

#include "camera/v4l2_logic.h"
#include "core/log.h"
#include "core/threads.h"
#include "core/time.h"
#include "decode/gray_decoder.h"
#include "nt/clock_sync.h"
#include "nt/orion_nt.h"
#include "nt/obs_packet.h"
#include "pose/tag_hints.h"
#include "record/recorder.h"

namespace orion {

struct CameraPipeline::Params {
  CameraConfig cfg;
  std::shared_ptr<const FieldLayout> layout;
  std::optional<CameraModel> model;
  uint64_t cal_gen = 0;
  Pose3 r2c;
  PoseOptions popt;
  DetectorConfig dcfg;
  CaptureTimeModel tmodel;
  CamTopics topics;
  bool have_topics = false;
  int width = 0, height = 0;
  double fps = 0;
};

namespace {

DetectorConfig detector_config(const DetectorCfg& d) {
  DetectorConfig c;
  if (d.family == "tag16h5") c.family = TagFamily::Tag16h5;
  else if (d.family == "tag25h9") c.family = TagFamily::Tag25h9;
  else c.family = TagFamily::Tag36h11;
  c.threads = std::max(1, d.threads);
  c.quad_decimate = float(d.quad_decimate);
  c.quad_sigma = float(d.quad_sigma);
  c.refine_edges = d.refine_edges;
  c.fast_quads = d.fast_quads;
  c.pattern_fit = d.pattern_fit;
  c.subpixel_refine = d.subpixel_refine;
  c.decode_sharpening = float(d.decode_sharpening);
  c.max_hamming = d.max_hamming;
  c.min_decision_margin = float(d.min_decision_margin);
  c.min_tag_side_px = float(d.min_tag_side_px);
  c.min_white_black_diff = d.min_white_black_diff;
  return c;   // allowed ids are filtered after detection (they may change per frame via NT)
}

bool same_detector(const DetectorConfig& a, const DetectorConfig& b) {
  return a.family == b.family && a.threads == b.threads && a.quad_decimate == b.quad_decimate &&
         a.fast_quads == b.fast_quads && a.pattern_fit == b.pattern_fit &&
         a.quad_sigma == b.quad_sigma && a.refine_edges == b.refine_edges && a.subpixel_refine == b.subpixel_refine &&
         a.decode_sharpening == b.decode_sharpening && a.max_hamming == b.max_hamming &&
         a.min_decision_margin == b.min_decision_margin && a.min_tag_side_px == b.min_tag_side_px &&
         a.min_white_black_diff == b.min_white_black_diff && a.cpu_affinity == b.cpu_affinity;
}

bool same_pose(const Pose3& a, const Pose3& b) {
  for (int i = 0; i < 3; ++i)
    for (int j = 0; j < 3; ++j)
      if (std::fabs(a.R.m[i][j] - b.R.m[i][j]) > 1e-12) return false;
  return std::fabs(a.t.x - b.t.x) < 1e-12 && std::fabs(a.t.y - b.t.y) < 1e-12 && std::fabs(a.t.z - b.t.z) < 1e-12;
}

// A pool-owned (tightly packed) copy of a gray frame, e.g. of a zero-copy V4L2 / synthetic buffer
// that must not outlive its source. Empty if the pool is exhausted.
FrameRef pool_copy(const FrameRef& src) {
  const FrameMeta& m = src->meta;
  FrameRef cpy = src->pool ? src->pool->acquire() : FrameRef();
  if (!cpy || cpy->capacity < size_t(m.width) * size_t(m.height)) return FrameRef();
  for (int y = 0; y < m.height; ++y)
    std::memcpy(cpy->data + size_t(y) * size_t(m.width), src->pixels() + size_t(y) * size_t(m.stride), size_t(m.width));
  cpy->meta = m;
  cpy->meta.stride = m.width;
  return cpy;
}

}  // namespace

CameraPipeline::CameraPipeline(std::string id, int index, Deps deps)
    : id_(std::move(id)), index_(index), deps_(std::move(deps)) {
  calib_ = std::make_unique<CalibrationService>(id_, *deps_.calibrations);
  if (deps_.models) {
    objdet::ObjectPipeline::Deps od;
    od.nt = deps_.nt;
    od.clock = deps_.clock;
    od.models = deps_.models;
    od.runtime = deps_.npu;
    od.on_result = deps_.on_frame;
    objdet_ = std::make_unique<objdet::ObjectPipeline>(id_, std::move(od));
  }
}

CameraPipeline::~CameraPipeline() {
  stop();
  objdet_.reset();
  calib_.reset();
}

void CameraPipeline::stop() {
  stop_threads();
  if (objdet_) objdet_->stop();
}

void CameraPipeline::configure(const CameraConfig& cfg, std::shared_ptr<const FieldLayout> layout) {
  bool restart;
  std::map<std::string, double> changed_controls;
  // Read before cfg_mu_: other threads take cfg_mu_ while they hold src_mu_.
  const std::vector<ControlInfo> known = controls();
  {
    std::lock_guard lk(cfg_mu_);
    const bool first = cap_th_.get_id() == std::thread::id() && stop_.load();
    // A synthetic camera renders the configured world (layout + mounting), so it restarts when
    // either changes — unless "pin=1" is in its query: then it keeps rendering the world it was
    // opened with (fault suite: a mis-measured layout or robot-to-camera transform).
    const bool synthetic = cfg.source.rfind("synthetic:", 0) == 0 && cfg.source.find("pin=1") == std::string::npos;
    Pose3 new_r2c = pose_from_transform_cfg(cfg.robot_to_camera.x, cfg.robot_to_camera.y, cfg.robot_to_camera.z,
                                            cfg.robot_to_camera.roll_deg, cfg.robot_to_camera.pitch_deg,
                                            cfg.robot_to_camera.yaw_deg);
    restart = first || cfg.source != cfg_.source || !(cfg.mode == cfg_.mode) || cfg.enabled != cfg_.enabled ||
              cfg.jpeg_decoder != cfg_.jpeg_decoder ||
              (synthetic && (!same_pose(new_r2c, r2c_) || layout != layout_));
    for (const auto& [k, v] : v4l2::controls_to_apply(cfg.controls, known)) {
      auto it = cfg_.controls.find(k);
      if (it == cfg_.controls.end() || it->second != cfg.controls.at(k)) changed_controls[k] = v;
    }
    cfg_ = cfg;
    layout_ = std::move(layout);
    if (restart) r2c_ = new_r2c;
  }
  if (restart) {
    stop_threads();
    bool en;
    {
      std::lock_guard lk(cfg_mu_);
      en = cfg_.enabled;
    }
    {
      std::lock_guard lk(st_mu_);
      error_.clear();
      warnings_.clear();
    }
    if (en) start_threads();
    else rebuild_params();
  } else {
    rebuild_params();
    if (!changed_controls.empty()) set_controls(changed_controls);
  }
}

void CameraPipeline::set_layout(std::shared_ptr<const FieldLayout> layout) {
  CameraConfig c;
  {
    std::lock_guard lk(cfg_mu_);
    c = cfg_;
  }
  configure(c, std::move(layout));
}

CameraConfig CameraPipeline::config() const {
  std::lock_guard lk(cfg_mu_);
  return cfg_;
}

void CameraPipeline::start_threads() {
  stop_ = false;
  started_ = true;
  slot_.reopen();
  cap_th_ = std::thread([this] { capture_loop(); });
  proc_th_ = std::thread([this] { process_loop(); });
}

void CameraPipeline::publish_disconnected() {
  if (!deps_.nt) return;
  std::shared_ptr<const Params> P;
  {
    std::lock_guard lk(params_mu_);
    P = params_;
  }
  if (P && P->have_topics) deps_.nt->publish_disconnected(P->topics);
}

void CameraPipeline::stop_threads() {
  stop_ = true;
  slot_.close();
  if (cap_th_.joinable()) cap_th_.join();
  if (proc_th_.joinable()) proc_th_.join();
  slot_.clear();
  gray_.update([](FrameRef& r) { r.reset(); });
  calib_->cancel();
  close_source();
  connected_ = false;
  streaming_ = false;
  // `connected` is retained on the robot and nothing else would ever set it to false.
  if (started_) publish_disconnected();
  started_ = false;
  cap_th_ = std::thread();
  proc_th_ = std::thread();
}

void CameraPipeline::set_error(const std::string& e) {
  std::lock_guard lk(st_mu_);
  error_ = e;
}

void CameraPipeline::add_warning(const std::string& key, const std::string& msg) {
  bool fresh = true;
  {
    std::lock_guard lk(st_mu_);
    for (auto& w : warnings_)
      if (w.first == key) {
        w.second = msg;   // refresh the text (counts change), log only once
        fresh = false;
        break;
      }
    if (fresh) warnings_.emplace_back(key, msg);
  }
  if (fresh) log::warn("camera {}: {}", id_, msg);
}

void CameraPipeline::clear_warning(const std::string& key) {
  bool had = false;
  {
    std::lock_guard lk(st_mu_);
    auto it = std::find_if(warnings_.begin(), warnings_.end(), [&](auto& w) { return w.first == key; });
    if (it != warnings_.end()) {
      warnings_.erase(it);
      had = true;
    }
  }
  if (had) log::info("camera {}: cleared warning '{}'", id_, key);
}

void CameraPipeline::rebuild_params() {
  std::lock_guard rebuild(rebuild_mu_);
  auto p = std::make_shared<Params>();
  {
    std::lock_guard lk(cfg_mu_);
    p->cfg = cfg_;
    p->cfg.tracking.enabled &= !cfg_.detector.pattern_fit_runs();
    p->layout = layout_;
  }
  {
    std::lock_guard lk(src_mu_);
    p->width = open_ ? mode_.width : p->cfg.mode.width;
    p->height = open_ ? mode_.height : p->cfg.mode.height;
    p->fps = open_ ? mode_.fps : p->cfg.mode.fps;
  }
  const auto& c = p->cfg;
  p->r2c = pose_from_transform_cfg(c.robot_to_camera.x, c.robot_to_camera.y, c.robot_to_camera.z,
                                   c.robot_to_camera.roll_deg, c.robot_to_camera.pitch_deg, c.robot_to_camera.yaw_deg);
  p->popt.tag_size_m = c.pose.tag_size_m;
  p->popt.multi_tag = c.pose.multi_tag;
  p->popt.heading = c.pose.heading_constrained == "off"      ? PoseOptions::Heading::Off
                    : c.pose.heading_constrained == "always" ? PoseOptions::Heading::Always
                                                             : PoseOptions::Heading::Auto;
  p->popt.max_ambiguity = c.pose.max_ambiguity;
  p->popt.max_tag_distance_m = c.pose.max_tag_distance_m;
  p->popt.model_sigma_px = c.pose.model_sigma_px;
  p->popt.heading_sigma_rad = c.pose.heading_sigma_deg * M_PI / 180.0;
  p->popt.weighted = c.pose.weighted_solve;
  p->dcfg = detector_config(c.detector);
  auto plan = plan_cpus(index_, available_cpus(), c.cpu_affinity);
  p->dcfg.cpu_affinity = plan.pipeline;
  p->tmodel.sensor_latency_us = c.sensor_latency_ms * 1000.0;
  p->tmodel.transfer_us = c.transfer_time_ms * 1000.0;
  if (deps_.nt) {
    p->topics = deps_.nt->camera(c.nickname);
    p->have_topics = true;
    std::shared_ptr<const Params> old;
    {
      std::lock_guard lk(params_mu_);
      old = params_;
    }
    if (old && old->cfg.nickname != c.nickname) publish_disconnected();   // renamed: end the old topics
  }
  // Calibration: strictly per mode.
  p->cal_gen = deps_.calibrations->generation();
  auto cals = deps_.calibrations->list(id_);
  for (const auto& cal : cals)
    if (cal.width == p->width && cal.height == p->height) p->model = CameraModel::from(cal.K, cal.dist, cal.width, cal.height);
  if (p->model) {
    clear_warning("calibration");
  } else if (!cals.empty()) {
    std::string have;
    for (const auto& cal : cals) have += (have.empty() ? "" : ", ") + std::to_string(cal.width) + "x" + std::to_string(cal.height);
    add_warning("calibration", "NOT CALIBRATED for the current mode " + std::to_string(p->width) + "x" +
                                   std::to_string(p->height) + " (calibrations exist for " + have +
                                   "); poses are disabled until this mode is calibrated");
  } else {
    add_warning("calibration", "NOT CALIBRATED: no calibration for this camera; tags are detected but poses are "
                               "disabled until it is calibrated");
  }
  calibrated_ = p->model.has_value();
  if (objdet_) {
    objdet::ObjectContext oc;
    oc.cfg = c.object_detection;
    oc.cfg.enabled = c.object_detection.enabled && c.enabled;
    oc.nickname = c.nickname;
    oc.width = p->width;
    oc.height = p->height;
    {
      std::lock_guard lk(src_mu_);
      oc.format = open_ ? mode_.format : c.mode.format;
    }
    oc.r2c = p->r2c;
    oc.model = p->model;
    objdet_->configure(oc);
  }
  {
    std::lock_guard lk(params_mu_);
    params_ = std::move(p);
  }
  params_gen_.fetch_add(1);
}

bool CameraPipeline::open_source(std::string& err) {
  CameraConfig c;
  std::shared_ptr<const FieldLayout> layout;
  {
    std::lock_guard lk(cfg_mu_);
    c = cfg_;
    layout = layout_;
  }
  std::unique_ptr<FrameSource> src;
  {
    SourceContext ctx;
    ctx.camera_id = id_;
    ctx.data_dir = deps_.data_dir;
    ctx.layout = layout.get();
    ctx.robot_to_camera = &r2c_;
    src = make_source(c.source, ctx, err);
    if (!src) return false;
    if (!src->open(c.mode, err)) return false;
  }
  VideoMode m = src->mode();
  DeviceInfo dev = src->device();
  // Pools: gray frames (slot, processing, preview, calibration, recorder sharing) and, lazily,
  // compressed frames for recording.
  const size_t gray_bytes = size_t(m.width) * size_t(m.height);
  if (!gray_pool_ || gray_pool_->buffer_bytes() < gray_bytes) {
    pools_.push_back(std::make_unique<FramePool>());
    pools_.back()->init(16, gray_bytes);
    gray_pool_ = pools_.back().get();
  }
  std::vector<std::string> errs;
  {
    std::lock_guard lk(src_mu_);
    source_ = std::move(src);
    src_layout_ = layout;
    mode_ = m;
    device_ = dev;
    open_ = true;
    modes_cache_ = source_->modes();
    quirk_ = v4l2::find_quirk(dev.usb_id, dev.name);
    read_controls_locked();
    // Controls are applied after streaming started (UVC drivers drop some before STREAMON),
    // auto-exposure mode before the exposure value, each read back and verified.
    apply_controls_locked(errs);
    kick_step_ = 0;
    if (quirk_ && quirk_->auto_exposure_kick &&
        std::any_of(controls_cache_.begin(), controls_cache_.end(), [](auto& i) { return i.id == "auto_exposure"; }) &&
        !v4l2::controlled_automatically("exposure_time_absolute", c.controls, controls_cache_)) {
      kick_step_ = 1;
      kick_at_ = mono_us() + 2'000'000;
    }
  }
  const v4l2::Quirk* q = quirk_;   // only written above, on this thread
  if (q && *q->problem) add_warning("camera-model", std::string(q->label) + ": " + q->problem);
  else clear_warning("camera-model");
  for (const auto& e : errs) add_warning("control:" + e.substr(0, e.find(':')), "control write failed: " + e);
  if (errs.empty()) {
    std::lock_guard lk(st_mu_);
    warnings_.erase(std::remove_if(warnings_.begin(), warnings_.end(), [](auto& w) { return w.first.rfind("control:", 0) == 0; }),
                    warnings_.end());
  }
  // Identity: by-path port + model name. Warn loudly on a model change or a port move.
  if (!c.last_device_name.empty() && !dev.name.empty() && dev.name != c.last_device_name)
    add_warning("identity-model", "CAMERA MODEL CHANGED: configured camera was '" + c.last_device_name + "', now '" +
                                      dev.name + "' — check calibration and mounting");
  else
    clear_warning("identity-model");
  if (!c.last_usb_path.empty() && !dev.usb_path.empty() && dev.usb_path != c.last_usb_path)
    add_warning("identity-port", "CAMERA MOVED PORTS: was on '" + c.last_usb_path + "', now on '" + dev.usb_path +
                                     "' — identical cameras may have swapped roles");
  else
    clear_warning("identity-port");
  if (c.last_device_name.empty() && c.last_usb_path.empty() && (!dev.name.empty() || !dev.usb_path.empty())) {
    // First time this camera is seen: remember its identity.
    {
      std::lock_guard lk(cfg_mu_);
      cfg_.last_device_name = dev.name;
      cfg_.last_usb_path = dev.usb_path;
    }
    if (deps_.on_identity) deps_.on_identity(id_, dev.name, dev.usb_path);
  }
  if (std::fabs(m.fps - c.mode.fps) > 0.5)
    add_warning("fps-mode", "driver runs " + std::to_string(int(std::lround(m.fps))) + " fps instead of the requested " +
                                std::to_string(int(std::lround(c.mode.fps))));
  else
    clear_warning("fps-mode");
  log::info("camera {} ({}): opened {} {}x{} {} @ {:.1f} fps [{}]", id_, c.nickname, c.source, m.width, m.height, m.format,
            m.fps, dev.name);
  rebuild_params();
  return true;
}

void CameraPipeline::read_controls_locked() {
  controls_cache_ = source_->controls();
  if (quirk_) v4l2::apply_quirk(*quirk_, controls_cache_);
}

bool CameraPipeline::write_control_locked(const std::string& id, double value, std::vector<std::string>& errs) {
  std::string e;
  if (source_->set_control(id, value, e)) return true;
  errs.push_back(id + ": " + e);
  return false;
}

void CameraPipeline::apply_controls_locked(std::vector<std::string>& errs) {
  if (!source_) return;
  std::map<std::string, double> saved;
  {
    std::lock_guard lk(cfg_mu_);
    saved = cfg_.controls;
  }
  // Orion's own choices first (a failure is not the user's problem), then what the user saved.
  std::map<std::string, double> all = v4l2::default_controls(controls_cache_, saved);
  for (const auto& [id, v] : all) log::info("camera {}: {} set to {} (not configured)", id_, id, v);
  all.insert(saved.begin(), saved.end());
  for (const auto& [id, v] : v4l2::controls_to_apply(all, controls_cache_)) {
    std::vector<std::string> ignored;
    const auto user = saved.find(id);
    write_control_locked(id, v, user == saved.end() ? ignored : errs);
    if (user != saved.end() && user->second != v)
      log::warn("camera {}: saved {} = {} is outside this camera's range, using {}", id_, id, user->second, v);
    if (!ignored.empty()) log::debug("camera {}: {}", id_, ignored[0]);
  }
  read_controls_locked();
}

std::vector<std::string> CameraPipeline::set_controls(const std::map<std::string, double>& values) {
  std::vector<std::string> errs;
  std::map<std::string, double> all;
  {
    std::lock_guard lk(cfg_mu_);
    all = cfg_.controls;
  }
  std::lock_guard lk(src_mu_);
  if (!source_ || !open_) return errs;   // persisted; applied on the next open
  if (kick_step_ == 2) {
    // The user is faster than the kick: go back to manual first, or the write below is refused.
    std::vector<std::string> ignored;
    write_control_locked("auto_exposure", 1, ignored);
  }
  kick_step_ = 0;
  std::vector<std::string> ids;
  for (auto& [k, v] : values) {
    ids.push_back(k);
    all[k] = v;
  }
  bool mode_changed = false;
  for (const auto& k : v4l2::control_apply_order(ids)) {
    write_control_locked(k, values.at(k), errs);
    mode_changed |= k == "auto_exposure" || k == "white_balance_automatic" || k == "focus_automatic_continuous";
  }
  read_controls_locked();
  if (mode_changed) {
    // Automatic mode switched off: the saved manual value, skipped until now, applies again.
    for (const auto& [id, v] : v4l2::controls_to_apply(all, controls_cache_)) {
      if (values.count(id) || (id != "exposure_time_absolute" && id != "white_balance_temperature" && id != "focus_absolute"))
        continue;
      write_control_locked(id, v, errs);
    }
    read_controls_locked();
  }
  // Exposure / gain / focus / white balance … change the image: the tracked windows' content is
  // no longer predictable, so start again from a full scan (cheap: one frame).
  if (!values.empty()) request_tracking_reset("controls");
  return errs;
}

// Capture thread, once per frame: cameras with Quirk::auto_exposure_kick start with a wrong
// exposure and ignore manual values until automatic exposure ran for a moment. Never waits.
void CameraPipeline::step_exposure_kick() {
  std::lock_guard lk(src_mu_);
  if (kick_step_ == 0 || !source_ || mono_us() < kick_at_) return;
  std::vector<std::string> errs;
  if (kick_step_ == 1) {
    double automatic = 3;   // V4L2_EXPOSURE_APERTURE_PRIORITY, what UVC cameras offer
    for (const auto& c : controls_cache_)
      if (c.id == "auto_exposure" && !c.menu.empty() &&
          std::none_of(c.menu.begin(), c.menu.end(), [](auto& m) { return m.value == 3; }))
        automatic = 0;
    kick_step_ = write_control_locked("auto_exposure", automatic, errs) ? 2 : 0;
    kick_at_ = mono_us() + 2'000'000;
    if (kick_step_ == 0) read_controls_locked();
    return;
  }
  kick_step_ = 0;
  write_control_locked("auto_exposure", 1, errs);
  read_controls_locked();
  apply_controls_locked(errs);
  log::info("camera {}: exposure re-applied after switching automatic exposure on and off ({})", id_,
            quirk_ ? quirk_->label : "");
  for (const auto& e : errs) log::warn("camera {}: {}", id_, e);
  request_tracking_reset("controls");
}

void CameraPipeline::close_source() {
  std::lock_guard lk(src_mu_);
  if (source_) source_->close();
  source_.reset();
  src_layout_.reset();
  open_ = false;
}

std::vector<VideoMode> CameraPipeline::modes() const {
  std::lock_guard lk(src_mu_);
  return modes_cache_;
}
std::vector<ControlInfo> CameraPipeline::controls() const {
  std::lock_guard lk(src_mu_);
  return controls_cache_;
}
DeviceInfo CameraPipeline::device() const {
  std::lock_guard lk(src_mu_);
  return device_;
}

// ---- capture thread ---------------------------------------------------------------------------

void CameraPipeline::capture_loop() {
  set_thread_name("cap-" + id_.substr(0, 10));
  CameraConfig c0 = config();
  auto plan = plan_cpus(index_, available_cpus(), c0.cpu_affinity);
  if (!plan.pipeline.empty()) pin_current_thread(plan.pipeline);
  bool fifo = try_set_fifo(60);
  log::debug("camera {}: capture thread fifo={}", id_, fifo);

  // Made after pinning: the parallel JPEG decoder's second thread inherits this thread's CPUs
  // and priority. With a single CPU for this camera it stays on this thread.
  GrayDecoder decoder(c0.jpeg_decoder, plan.pipeline.size() == 1 ? 1 : 2);
  {
    std::lock_guard lk(st_mu_);
    decoder_name_ = decoder.jpeg_backend();
  }
  std::shared_ptr<const Params> P;
  uint64_t pgen = 0;
  int64_t next_open = 0, backoff = 500'000;
  int64_t last_frame = 0, opened_at = 0, prev_stamp = 0, last_check = 0;
  int64_t last_corrupt_t = -100'000'000, last_badts_t = -100'000'000;
  int consecutive_errors = 0;
  int64_t next_due = 0;   // robot code's fps limit
  bool fps_reapplied = false, ever_opened = false;
  uint64_t corrupt_at_check = 0;
  (void)corrupt_at_check;

  while (!stop_) {
    if (params_gen_.load() != pgen) {
      std::lock_guard lk(params_mu_);
      P = params_;
      pgen = params_gen_.load();
    }
    bool is_open;
    {
      std::lock_guard lk(src_mu_);
      is_open = open_;
    }
    const int64_t now = mono_us();
    if (!is_open) {
      streaming_ = false;
      if (now < next_open) {
        usleep(50'000);
        continue;
      }
      std::string err;
      if (!open_source(err)) {
        connected_ = false;
        set_error(err);
        next_open = now + backoff;
        backoff = std::min<int64_t>(backoff * 2, 2'000'000);
        log::debug("camera {}: open failed: {}", id_, err);
        continue;
      }
      if (ever_opened) {
        reconnects_.fetch_add(1);
        log::info("camera {}: reconnected", id_);
        request_tracking_reset("reconnect");
      }
      ever_opened = true;
      set_error("");
      connected_ = true;
      backoff = 500'000;
      opened_at = last_frame = mono_us();
      prev_stamp = 0;
      cap_rate_.reset();
      {
        std::lock_guard lk(params_mu_);
        P = params_;
        pgen = params_gen_.load();
      }
      continue;
    }

    SourceFrame f;
    std::string err;
    GrabStatus g;
    {
      // grab() is only called from this thread; open/close happen here too, so no lock needed
      // beyond reading the pointer.
      FrameSource* s;
      {
        std::lock_guard lk(src_mu_);
        s = source_.get();
      }
      g = s->grab(f, 200, err);
    }
    const int64_t t_now = mono_us();
    const double period_us = P && P->fps > 0 ? 1e6 / P->fps : 1e6 / 30;
    const int64_t stall_limit = std::max<int64_t>(1'000'000, int64_t(10 * period_us));

    if (g == GrabStatus::Disconnected) {
      log::warn("camera {}: disconnected ({})", id_, err);
      set_error("camera disconnected: " + err);
      close_source();
      connected_ = false;
      streaming_ = false;
      next_open = t_now + 500'000;
      continue;
    }
    if (g == GrabStatus::Timeout || g == GrabStatus::Error) {
      if (g == GrabStatus::Error && ++consecutive_errors > 30) {
        log::warn("camera {}: repeated capture errors ({}); reopening", id_, err);
        close_source();
        consecutive_errors = 0;
        next_open = t_now;
        continue;
      }
      if (t_now - last_frame > stall_limit) {
        stalls_.fetch_add(1);
        streaming_ = false;
        add_warning("stall", "no frames for " + std::to_string((t_now - last_frame) / 1000) +
                                 " ms — watchdog reopened the device (USB stall / bandwidth starvation?)");
        set_error("stalled: no frames for " + std::to_string((t_now - last_frame) / 1000) + " ms");
        close_source();
        next_open = t_now;
        last_frame = t_now;
      }
      continue;
    }
    consecutive_errors = 0;
    step_exposure_kick();
    last_frame = t_now;
    streaming_ = true;
    frames_captured_.fetch_add(1, std::memory_order_relaxed);
    cap_rate_.tick(f.t_dequeue_us ? f.t_dequeue_us : t_now);

    // Timestamp: never silently trust a bad driver stamp, never silently use dequeue time.
    TsSource used = f.ts_source;
    if (used != TsSource::Dequeue && !v4l2::stamp_usable(f.t_stamp_us, prev_stamp, f.t_dequeue_us)) {
      used = TsSource::Dequeue;
      bad_ts_.fetch_add(1, std::memory_order_relaxed);
      last_badts_t = t_now;
    } else if (used != TsSource::Dequeue) {
      prev_stamp = f.t_stamp_us;
    }
    ts_detail_.store(int(used), std::memory_order_relaxed);
    SourceFrame fm = f;
    fm.ts_source = used;
    if (fm.exposure_us <= 0 && P) {
      auto it = P->cfg.controls.find("exposure_time_absolute");
      if (it != P->cfg.controls.end()) fm.exposure_us = int32_t(it->second);
    }
    const int64_t t_cap = capture_time_us(fm, P ? P->tmodel : CaptureTimeModel{});

    // Health checks once per second. False: the device was closed to be opened again.
    auto healthy = [&]() -> bool {
      if (t_now - last_check > 1'000'000) {
        last_check = t_now;
        const double rate = cap_rate_.rate(t_now);
        const double want = P ? P->fps : 0;
        if (want > 0 && t_now - opened_at > 3'000'000 && rate < 0.8 * want) {
          add_warning("low-fps", "camera delivers " + std::to_string(int(std::lround(rate))) + " fps, mode is " +
                                     std::to_string(int(std::lround(want))) +
                                     " fps — USB bandwidth starvation (shared hub/controller), low light with auto "
                                     "exposure, or a slow host. Try MJPEG, a separate USB port, or fixed exposure");
          if (!fps_reapplied && t_now - opened_at > 5'000'000 && f.format != PixelFormat::Unknown &&
              !(P && P->cfg.source.rfind("synthetic:", 0) == 0) && !(P && P->cfg.source.rfind("file:", 0) == 0)) {
            fps_reapplied = true;
            log::warn("camera {}: measured {:.1f} fps < mode {:.1f}; re-applying the mode once", id_, rate, want);
            close_source();
            next_open = t_now;
            return false;
          }
        } else if (rate >= 0.9 * want) {
          clear_warning("low-fps");
        }
        if (t_now - last_corrupt_t < 5'000'000)
          add_warning("corrupt", "corrupt / short frames received (" + std::to_string(corrupt_.load()) +
                                     " total) — USB bandwidth starvation, a failing cable or an overloaded hub");
        else
          clear_warning("corrupt");
        if (t_now - last_badts_t < 5'000'000)
          add_warning("timestamps", "driver timestamps unusable (zero / backwards / jumping, " +
                                        std::to_string(bad_ts_.load()) +
                                        " frames); using dequeue time minus the transfer-time model");
        else
          clear_warning("timestamps");
        clear_warning("stall");
      }
      return true;
    };

    // Robot code may switch a camera off or limit its rate to save CPU: drop the frame before it
    // is decoded. The device keeps streaming, so switching back on takes one frame.
    if (P && deps_.nt && !calib_->wants_frames()) {
      const CameraRequest rq = deps_.nt->camera_request(P->cfg.nickname);
      paused_ = !rq.enabled;
      fps_limit_ = rq.fps_limit;
      bool skip = !rq.enabled;
      if (!skip && rq.fps_limit > 0) {
        const int64_t limit_us = int64_t(1e6 / rq.fps_limit);
        if (t_cap + int64_t(period_us / 2) < next_due && next_due - t_cap <= 2 * limit_us) skip = true;
        else next_due = std::max(next_due + limit_us, t_cap + limit_us / 2);
      }
      if (skip) {
        {
          std::lock_guard lk(src_mu_);
          if (source_) source_->release(f);
        }
        healthy();
        continue;
      }
    } else {
      paused_ = false;
      fps_limit_ = 0;
    }

    FrameRef gray;
    DecodeError de = decoder.decode(f, *gray_pool_, gray, err);
    if (de != DecodeError::None) {
      if (de == DecodeError::PoolExhausted) {
        decode_drops_.fetch_add(1, std::memory_order_relaxed);
      } else {
        corrupt_.fetch_add(1, std::memory_order_relaxed);
        last_corrupt_t = t_now;
        log::debug("camera {}: bad frame seq {}: {}", id_, f.seq, err);
      }
      std::lock_guard lk(src_mu_);
      if (source_) source_->release(f);
      continue;
    }
    gray->meta.seq = f.seq;
    gray->meta.t_kernel_us = f.t_stamp_us;
    gray->meta.t_dequeue_us = f.t_dequeue_us;
    gray->meta.t_capture_us = t_cap;
    gray->meta.exposure_us = fm.exposure_us;
    gray->meta.kernel_timestamp = used != TsSource::Dequeue;
    gray->meta.t_decoded_us = mono_us();
    gray->meta.bytes = f.bytes;

    PipeFrame pf;
    // Object detection takes a frame only when one of its workers is waiting for one.
    const objdet::ObjectPipeline::Want obj_want =
        objdet_ ? objdet_->wants(t_cap) : objdet::ObjectPipeline::Want::None;
    const bool obj_color = obj_want == objdet::ObjectPipeline::Want::Color;
    const bool recording = deps_.recorder && deps_.recorder->recording_camera(id_);
    FrameRef obj_raw;
    // Compressed bytes for the recorder (MJPEG passthrough, no re-encode) and for colour models.
    if (f.format == PixelFormat::MJPG && (recording || obj_color)) {
      if (!jpeg_pool_ || jpeg_pool_->buffer_bytes() < size_t(f.width) * size_t(f.height) * 3 / 2) {
        pools_.push_back(std::make_unique<FramePool>());
        pools_.back()->init(16, size_t(f.width) * size_t(f.height) * 3 / 2);
        jpeg_pool_ = pools_.back().get();
      }
      FrameRef j = jpeg_pool_->acquire();
      if (j && f.bytes <= j->capacity) {
        std::memcpy(j->data, f.data, f.bytes);
        j->meta.bytes = f.bytes;
        j->meta.width = f.width;
        j->meta.height = f.height;
        j->meta.format = PixelFormat::MJPG;
        if (obj_color) obj_raw = j;
        if (recording) pf.jpeg = std::move(j);
      }
    } else if (obj_color && (f.format == PixelFormat::YUYV || f.format == PixelFormat::UYVY ||
                             f.format == PixelFormat::NV12)) {
      if (!raw_pool_ || raw_pool_->buffer_bytes() < f.bytes) {
        pools_.push_back(std::make_unique<FramePool>());
        pools_.back()->init(6, f.bytes);
        raw_pool_ = pools_.back().get();
      }
      FrameRef r = raw_pool_->acquire();
      if (r) {
        std::memcpy(r->data, f.data, f.bytes);
        r->meta.bytes = f.bytes;
        r->meta.width = f.width;
        r->meta.height = f.height;
        r->meta.stride = f.stride;
        r->meta.format = f.format;
        obj_raw = std::move(r);
      }
    }
    if (obj_want != objdet::ObjectPipeline::Want::None) {
      objdet::ObjectFrame of;
      of.width = gray->meta.width;
      of.height = gray->meta.height;
      of.t_cap = t_cap;
      of.seq = f.seq;
      if (obj_raw) {
        of.raw_format = f.format;
        of.raw_stride = f.stride;
        of.raw = std::move(obj_raw);
      } else {
        // Never hand out a zero-copy frame: its buffer belongs to the source (see process_loop).
        of.gray = gray->ext_data ? pool_copy(gray) : gray;
      }
      if (of.raw || of.gray) objdet_->offer(std::move(of));
    }
    {
      std::lock_guard lk(src_mu_);
      if (source_) source_->release(f);
    }
    pf.gray = std::move(gray);
    pf.t_cap = t_cap;
    pf.exposure_us = fm.exposure_us;
    pf.seq = f.seq;
    pf.t_grab = f.t_dequeue_us ? f.t_dequeue_us : t_now;
    slot_.put(std::move(pf));

    if (!healthy()) continue;
  }
  streaming_ = false;
}

// ---- process thread ----------------------------------------------------------------------------

void CameraPipeline::process_loop() {
  set_thread_name("proc-" + id_.substr(0, 9));
  CameraConfig c0 = config();
  auto plan = plan_cpus(index_, available_cpus(), c0.cpu_affinity);
  if (!plan.pipeline.empty()) pin_current_thread(plan.pipeline);
  try_set_fifo(59);

  std::shared_ptr<const Params> P;
  uint64_t pgen = ~0ull;
  std::unique_ptr<TrackingDetector> det;
  TrackingCfg det_tcfg;
  uint32_t seen_clock_steps = deps_.clock ? deps_.clock->state().steps : 0;
  int prev_kernel_ts = -1;
  bool prev_calib = calib_->active();
  std::vector<int> prev_allowed;
  bool first_frame = true;
  PoseSolver solver;
  Pose3 solver_r2c;
  uint64_t solver_gen = ~0ull;
  // Map-guided detection (fixed capacity, no per-frame allocation).
  TagHintProjector projector;
  uint64_t projector_gen = ~0ull;
  constexpr int kMaxHints = 128;
  std::array<TagHint, kMaxHints> hints{};
  bool have_vis = false;            // this camera's last valid robot pose (vision_gyro source)
  Pose3 vis_pose;
  int64_t vis_t = 0;
  std::optional<double> vis_heading;
  std::vector<Detection> dets;
  dets.reserve(128);
  std::vector<TagIn> tags(kMaxTags);
  std::vector<TagOut> outs(kMaxTags);
  std::vector<uint8_t> pkt, poses_buf;
  pkt.reserve(kObsHeaderBytes + kObsPoseBytes + kObsTagBytes * kMaxTags);
  poses_buf.reserve(56 * kMaxTags);
  std::vector<int64_t> ids_buf;
  ids_buf.reserve(kMaxTags);
  std::vector<int> allowed;
  NtBatch batch;
  int64_t last_slow_pub = 0, last_cal_check = 0;
  std::string last_rec_file = "\x01";
  bool gray_held = false;
  bool last_connected_pub = false;
  int64_t last_conn_pub = 0;
  int64_t last_conv_pub = 0;

  while (!stop_) {
    PipeFrame pf;
    if (!slot_.take(pf, std::chrono::milliseconds(200))) {
      // Publish "connected" state changes even without frames.
      if (P && P->have_topics && deps_.nt && deps_.clock) {
        int64_t now = mono_us();
        bool con = connected_.load() && streaming_.load();
        if (con != last_connected_pub || now - last_conn_pub > 1'000'000) {
          int64_t ts;
          deps_.clock->to_server(now, ts);
          batch.clear();
          batch.add_bool(P->topics.connected, ts, con);
          deps_.nt->send(batch);
          last_connected_pub = con;
          last_conn_pub = now;
          if (deps_.on_frame) deps_.on_frame();
        }
      }
      continue;
    }
    const int64_t t0 = mono_us();
    if (t0 - last_cal_check > 1'000'000) {
      last_cal_check = t0;
      if (P && deps_.calibrations->generation() != P->cal_gen) rebuild_params();
    }
    if (params_gen_.load() != pgen) {
      std::lock_guard lk(params_mu_);
      P = params_;
      pgen = params_gen_.load();
    }
    if (!P) continue;
    const FrameMeta& m = pf.gray->meta;
    // Allowed ids: robot (NT) filter wins over the configured one.
    allowed.clear();
    if (deps_.nt) allowed = deps_.nt->allowed_tag_ids();
    if (allowed.empty()) allowed = P->cfg.detector.allowed_ids;

    // Temporal tracking: (re)configure, and reset whenever frame-to-frame continuity is broken.
    // Capture-time gaps (dropped frames, stalls) are seen by the detector itself through the
    // capture timestamp (max_frame_gap_us / time_backwards).
    if (!det) {
      det = std::make_unique<TrackingDetector>(P->dcfg, P->cfg.tracking.to_library());
      det_tcfg = P->cfg.tracking;
    } else {
      if (!same_detector(det->config(), P->dcfg)) {
        det->set_config(P->dcfg);   // resets tracking
        note_tracking_reset("detector_config");
      }
      if (!(det_tcfg == P->cfg.tracking)) {
        det->set_tracking_config(P->cfg.tracking.to_library());   // resets tracking
        det_tcfg = P->cfg.tracking;
        note_tracking_reset("tracking_config");
      }
    }
    {
      const char* why = nullptr;
      std::string requested;
      if (first_frame) why = "stream_start";
      if (trk_reset_req_.exchange(false)) {
        std::lock_guard lk(trk_mu_);
        requested = trk_req_reason_;
      }
      if (!why && !requested.empty()) why = requested.c_str();
      if (deps_.clock) {
        const uint32_t st = deps_.clock->state().steps;
        if (st != seen_clock_steps) {
          seen_clock_steps = st;
          if (!why) why = "clock_step";
        }
      }
      const int kts = m.kernel_timestamp ? 1 : 0;
      if (prev_kernel_ts >= 0 && kts != prev_kernel_ts && !why) why = "timestamp_source";
      prev_kernel_ts = kts;
      const bool cal = calib_->active();
      if (cal != prev_calib && !why) why = "calibration";
      prev_calib = cal;
      if (allowed != prev_allowed && !first_frame && !why) why = "allowed_ids";
      prev_allowed = allowed;
      if (why) {
        det->reset();
        note_tracking_reset(why);
      }
      first_frame = false;
    }
    const bool calibrated = P->model.has_value() && m.width == P->width && m.height == P->height;
    Pose3 r2c = P->r2c;
    if (deps_.nt)
      if (auto o = deps_.nt->robot_to_camera_override(P->cfg.nickname)) r2c = *o;

    // Map-guided hints: project the layout through the best estimate of the camera pose at capture
    // time. Only with tracking + mapGuided on, a calibration for this mode, a layout and a synced
    // clock (the robot's samples are placed in time through it). Otherwise no hint work at all.
    int n_hints = 0;
    bool field_robot_known = false;   // a pose source produced a camera pose for this frame
    const char* map_source = "none";
    uint32_t hint_us = 0;
    const bool synced_now = deps_.clock && deps_.clock->state().synced;
    if (P->cfg.tracking.enabled && P->cfg.tracking.map_guided && calibrated && P->layout && deps_.nt && synced_now) {
      const int64_t th0 = mono_us();
      if (projector_gen != pgen) {
        projector.configure(&*P->model, P->layout.get(), P->popt.tag_size_m);
        projector_gen = pgen;
      }
      std::optional<Pose3> field_robot;
      HintParams hp;
      hp.min_side_px = P->dcfg.min_tag_side_px;
      const double pos_sigma = P->cfg.tracking.map_pos_sigma_m;
      hp.yaw_sigma_rad = P->cfg.tracking.map_yaw_sigma_deg * M_PI / 180.0;
      if (auto rp = deps_.nt->robot_pose().at(pf.t_cap)) {
        // (a) the robot's fused pose at capture time (planar: z = roll = pitch = 0).
        field_robot = Pose3{rot_z(rp->yaw), {rp->x, rp->y, 0.0}};
        hp.pos_sigma_m = pos_sigma;
        map_source = "robot_pose";
      } else if (have_vis && vis_heading && pf.t_cap - vis_t <= 1'000'000 && pf.t_cap >= vis_t) {
        // (b) this camera's own last vision pose, yaw advanced by the gyro since then, position
        // held (unknown translation since then: up to ~4 m/s).
        if (auto hnow = deps_.nt->heading().at(pf.t_cap)) {
          const double dyaw = wrap_angle(*hnow - *vis_heading);
          field_robot = Pose3{rot_z(dyaw) * vis_pose.R, vis_pose.t};
          const double age_s = double(pf.t_cap - vis_t) * 1e-6;
          hp.pos_sigma_m = std::hypot(0.5 * pos_sigma, 4.0 * age_s);
          map_source = "vision_gyro";
        }
      }
      if (field_robot) {
        field_robot_known = true;
        n_hints = projector.project(*field_robot * r2c, hp, allowed.data(), allowed.size(), hints.data(), kMaxHints);
      }
      hint_us = uint32_t(mono_us() - th0);
    }
    ImageU8 img{pf.gray->pixels(), m.width, m.height, m.stride};
    // A pose source means a non-null hints pointer even with no tag predicted in view ("pose known,
    // nothing expected": keeps map-trusted mode); no pose source = the no-hint overload (nullptr).
    // `hints` is fixed-capacity, so data() is never null. Without mapTrusted the two are the same.
    const bool have_pose = field_robot_known;
    int n = have_pose ? det->detect(img, pf.t_cap, hints.data(), size_t(n_hints), dets) : det->detect(img, pf.t_cap, dets);
    const TrackingFrameInfo tinfo = det->last_frame_info();
    const int64_t t1 = mono_us();
    int nt_ = 0;
    std::sort(dets.begin(), dets.begin() + n, [](const Detection& a, const Detection& b) { return a.id < b.id; });
    for (int i = 0; i < n && nt_ < kMaxTags; ++i) {
      const Detection& d = dets[size_t(i)];
      if (!allowed.empty() && std::find(allowed.begin(), allowed.end(), d.id) == allowed.end()) continue;
      TagIn& t = tags[size_t(nt_++)];
      t.id = d.id;
      t.hamming = d.hamming;
      t.decision_margin = d.decision_margin;
      std::memcpy(t.corners, d.corners, sizeof t.corners);
      std::memcpy(t.corner_cov, d.corner_cov, sizeof t.corner_cov);   // sanitized by the solver
    }

    // Pose.
    RobotPoseOut robot;
    if (calibrated && P->layout) {
      if (!same_pose(r2c, solver_r2c) || solver_gen != pgen) {
        solver.configure(&*P->model, P->layout.get(), r2c, P->popt);
        solver_r2c = r2c;
        solver_gen = pgen;
      }
      std::optional<double> heading;
      if (P->popt.heading != PoseOptions::Heading::Off && deps_.nt && deps_.clock && deps_.clock->state().synced)
        heading = deps_.nt->heading().at(pf.t_cap);
      solver.solve(tags.data(), nt_, heading, outs.data(), robot);
      if (robot.valid) {
        // Remember for the vision_gyro hint source (with the gyro heading at this capture time).
        have_vis = true;
        vis_pose = robot.field_robot;
        vis_t = pf.t_cap;
        vis_heading = (deps_.nt && synced_now) ? deps_.nt->heading().at(pf.t_cap) : std::nullopt;
      }
    } else {
      for (int i = 0; i < nt_; ++i) outs[size_t(i)] = TagOut{};
      robot.valid = false;
      robot.reason = calibrated ? "no field layout" : "not calibrated";
    }
    const int64_t t2 = mono_us();

    // Publish (one batch, one syscall).
    int64_t ts_server = pf.t_cap;
    bool synced = deps_.clock ? deps_.clock->to_server(pf.t_cap, ts_server) : false;
    ObsHeader h;
    h.flags = uint8_t((synced ? kObsTimeSynced : 0) | (robot.valid ? kObsPoseValid : 0) |
                      (robot.valid && robot.multi_tag ? kObsMultiTag : 0) |
                      (robot.valid && robot.heading_constrained ? kObsHeadingConstrained : 0) |
                      (calibrated ? kObsCalibrated : 0) |
                      (robot.valid && robot.covariance_valid ? kObsCovariance : 0));
    h.frame_seq = pf.seq;
    h.capture_time_us = ts_server;
    h.exposure_us = uint32_t(std::max(0, pf.exposure_us));
    h.width = uint16_t(m.width);
    h.height = uint16_t(m.height);
    const int64_t now_pub = mono_us();
    h.fps = float(proc_rate_.rate(now_pub));
    h.latency_us = uint32_t(std::clamp<int64_t>(now_pub - pf.t_cap, 0, 0xFFFFFFFFll));
    build_obs_packet(h, robot, tags.data(), outs.data(), nt_, pkt);

    batch.clear();
    const bool nt_on = deps_.nt && P->have_topics;
    const bool slow_tick = now_pub - last_slow_pub > 200'000;
    if (slow_tick) last_slow_pub = now_pub;
    // Convenience topics may be rate-limited / off (Settings.network.ntConvenienceHz); the
    // observation topic is always sent every frame.
    bool conv = false;
    if (nt_on) {
      const int64_t cp = deps_.nt->convenience_period_us();
      conv = cp == 0 || (cp > 0 && now_pub - last_conv_pub >= cp);
      if (conv) last_conv_pub = now_pub;
    }
    if (nt_on) {
      batch.add_raw(P->topics.obs, ts_server, pkt.data(), pkt.size());
    }
    if (nt_on && conv) {
      if (robot.valid) {
        poses_buf.clear();
        append_pose3d_struct(poses_buf, robot.field_robot);
        batch.add_raw(P->topics.pose, ts_server, poses_buf.data(), poses_buf.size());
      }
      ids_buf.clear();
      poses_buf.clear();
      for (int i = 0; i < nt_; ++i) {
        ids_buf.push_back(tags[size_t(i)].id);
        if (P->layout)
          if (const FieldTag* ft = P->layout->find(tags[size_t(i)].id)) append_pose3d_struct(poses_buf, ft->pose);
      }
      batch.add_int_array(P->topics.tag_ids, ts_server, ids_buf.data(), ids_buf.size());
      batch.add_raw(P->topics.tag_poses, ts_server, poses_buf.data(), poses_buf.size());
      batch.add_string(P->topics.tracking_mode, ts_server, tracking_mode_name(tinfo.mode));
    }
    if (nt_on) {
      if (slow_tick) {
        batch.add_double(P->topics.fps, ts_server, proc_rate_.rate(now_pub));
        batch.add_double(P->topics.latency, ts_server, st_total_.count() ? st_total_.median() : 0.0);
        if (now_pub - last_conn_pub > 1'000'000 || !last_connected_pub) {
          batch.add_bool(P->topics.connected, ts_server, true);
          last_connected_pub = true;
          last_conn_pub = now_pub;
          last_rec_file = "\x01";   // with it: a robot program that restarts gets both again
        }
      }
    }
    // Recording (never blocks; the recorder drops when its queue is full).
    if (deps_.recorder && deps_.recorder->recording_camera(id_)) {
      RecFrame rf;
      if (pf.jpeg) {
        rf.jpeg = pf.jpeg;
      } else if (pf.gray->ext_data) {
        // Zero-copy V4L2 buffer: copy so the recorder queue cannot starve the driver.
        rf.gray = pool_copy(pf.gray);
      } else {
        rf.gray = pf.gray;
      }
      rf.seq = pf.seq;
      rf.capture_mono_us = pf.t_cap;
      rf.capture_server_us = ts_server;
      rf.synced = synced;
      rf.exposure_us = pf.exposure_us;
      rf.num_tags = nt_;
      if (rf.jpeg || rf.gray) {
        int64_t idx = deps_.recorder->submit(id_, std::move(rf));
        if (idx >= 0 && nt_on) batch.add_int(P->topics.rec_index, ts_server, idx);
      }
    }
    if (nt_on && slow_tick) {
      std::string f = deps_.recorder ? deps_.recorder->current_file(id_) : "";
      if (f != last_rec_file) {
        batch.add_string(P->topics.rec_file, ts_server, f);
        last_rec_file = f;
      }
    }
    if (nt_on && deps_.nt->send(batch)) published_.fetch_add(1, std::memory_order_relaxed);
    const int64_t t3 = mono_us();

    // Stats (latency budget, ms).
    frames_processed_.fetch_add(1, std::memory_order_relaxed);
    proc_rate_.tick(t3);
    const double half_exp = pf.exposure_us / 2000.0;
    st_exposure_.add(half_exp);
    st_transfer_.add(std::max(0.0, (pf.t_grab - pf.t_cap) / 1000.0 - half_exp));
    st_decode_.add(m.decode_us / 1000.0);
    st_detect_.add((t1 - t0) / 1000.0);
    st_pose_.add((t2 - t1) / 1000.0);
    st_publish_.add((t3 - t2) / 1000.0);
    st_total_.add((t3 - pf.t_cap) / 1000.0);
    tags_seen_.store(nt_, std::memory_order_relaxed);
    {
      std::lock_guard lk(trk_mu_);
      TrkRec& r = trk_ring_[trk_head_];
      r.t = t3;
      r.detect_us = uint32_t(t1 - t0);
      r.pixel_fraction = tinfo.pixel_fraction;
      r.mode = tinfo.mode;
      r.hinted = n_hints > 0;
      r.trusted = tinfo.hints_trusted;
      // The library keeps the reason set while trust is suspended: count a break on its first frame.
      if (tinfo.trust_break_reason != TrustBreak::None && trk_last_info_.trust_break_reason == TrustBreak::None)
        ++trk_trust_breaks_;
      if (tinfo.trust_break_reason != TrustBreak::None) trk_last_break_ = tinfo.trust_break_reason;
      trk_head_ = (trk_head_ + 1) % trk_ring_.size();
      trk_count_ = std::min(trk_count_ + 1, trk_ring_.size());
      trk_mode_ = tracking_mode_name(tinfo.mode);
      if (tinfo.mode != TrackingMode::Tracked && tinfo.reason != TrackingFallback::None)
        trk_last_reason_ = tracking_fallback_name(tinfo.reason);
      trk_tracks_ = tinfo.num_tracks;
      trk_new_tags_ += tinfo.new_tags;
      trk_lost_tags_ += tinfo.lost_tags;
      trk_research_rois_ += tinfo.research_rois;
      trk_hint_new_tags_ += tinfo.hint_new_tags;
      trk_map_source_ = map_source;
      trk_hints_ = uint32_t(n_hints);
      trk_last_info_ = tinfo;
    }
    pose_valid_.store(robot.valid, std::memory_order_relaxed);

    results_.update([&](FrameResultData& r) {
      r.valid = true;
      if (r.camera != id_) r.camera = id_;
      r.seq = pf.seq;
      r.capture_us = pf.t_cap;
      r.capture_server_us = ts_server;
      r.time_synced = synced;
      r.width = m.width;
      r.height = m.height;
      r.tags.assign(tags.begin(), tags.begin() + nt_);
      r.outs.assign(outs.begin(), outs.begin() + nt_);
      r.robot = robot;
      r.calibrated = calibrated;
      r.decode_us = m.decode_us;
      r.detect_us = uint32_t(t1 - t0);
      r.pose_us = uint32_t(t2 - t1);
      r.total_us = uint32_t(t3 - pf.t_cap);
      r.tracking_mode = tinfo.mode;
      r.pixel_fraction = tinfo.pixel_fraction;
      r.lost_tags = tinfo.lost_tags;
      r.research_rois = tinfo.research_rois;
      r.tracking_band = tinfo.band;
      r.tracking_tracks = tinfo.num_tracks;
      const auto& rois = det->last_rois();
      r.rois.assign(rois.begin(), rois.end());
      r.tracking_rois = uint32_t(rois.size());
      r.has_band = det->last_band(r.band);
      r.map_source = map_source;
      r.hints.assign(hints.begin(), hints.begin() + n_hints);
      r.hint_us = hint_us;
      r.tinfo = tinfo;
    });
    // Preview / calibration get the gray frame only while someone needs it (a held frame pins a
    // pool buffer).
    if (watchers_.load(std::memory_order_relaxed) > 0 || calib_->wants_frames()) {
      // Never hand these consumers a zero-copy frame: they hold it until the next frame, which
      // does not come while the capture thread reopens the source. The source (owner of the
      // buffer and of its release callback) is destroyed by that reopen, so the held frame would
      // release into a dead source and, after close timed out, read unmapped memory.
      FrameRef held = pf.gray->ext_data ? pool_copy(pf.gray) : pf.gray;
      if (held) {
        gray_.update([&](FrameRef& r) { r = held; });
        gray_held = true;
        calib_->feed(held, pf.t_cap);
      }
    } else if (gray_held) {
      gray_.update([](FrameRef& r) { r.reset(); });
      gray_held = false;
    }
    if (deps_.on_frame) deps_.on_frame();
  }
}

// ---- status -----------------------------------------------------------------------------------

CameraStatusData CameraPipeline::status() const {
  CameraStatusData s;
  s.id = id_;
  if (objdet_) s.objects = objdet_->status();
  {
    std::lock_guard lk(cfg_mu_);
    s.nickname = cfg_.nickname;
  }
  const int64_t now = mono_us();
  s.connected = connected_.load();
  s.streaming = streaming_.load() && s.connected;
  {
    std::lock_guard lk(src_mu_);
    if (open_) s.mode = mode_;
  }
  s.fps = proc_rate_.rate(now);
  s.capture_fps = cap_rate_.rate(now);
  uint64_t skipped = 0;
  {
    std::lock_guard lk(src_mu_);
    if (source_) skipped = source_->skipped();
  }
  s.dropped = slot_.drops() + skipped + decode_drops_.load() + corrupt_.load();
  s.paused = s.streaming && paused_.load();
  s.fps_limit = s.streaming ? fps_limit_.load() : 0;
  s.tags_seen = s.streaming && !s.paused ? tags_seen_.load() : 0;
  s.pose_valid = s.streaming && !s.paused && pose_valid_.load();
  s.calibrated = calibrated_.load();
  {
    std::shared_ptr<const Params> P;
    {
      std::lock_guard lk(params_mu_);
      P = params_;
    }
    if (P && P->model) {
      PoseModelData pm;
      pm.width = P->width;
      pm.height = P->height;
      pm.fx = P->model->fx;
      pm.fy = P->model->fy;
      pm.cx = P->model->cx;
      pm.cy = P->model->cy;
      pm.dist = P->model->d;
      pm.tag_size_m = P->popt.tag_size_m;
      pm.max_ambiguity = P->popt.max_ambiguity;
      s.pose_model = pm;
    }
  }
  int td = ts_detail_.load();
  s.ts_detail = ts_source_name(TsSource(td));
  s.ts_source = TsSource(td) == TsSource::Dequeue ? "dequeue" : "kernel";
  s.lat_exposure = st_exposure_.median();
  s.lat_transfer = st_transfer_.median();
  s.lat_decode = st_decode_.median();
  s.lat_detect = st_detect_.median();
  s.lat_pose = st_pose_.median();
  s.lat_publish = st_publish_.median();
  s.lat_total = st_total_.median();
  s.lat_p99 = st_total_.p99();
  {
    std::lock_guard lk(st_mu_);
    s.error = error_;
    for (auto& w : warnings_) s.warnings.push_back(w.second);
    s.decoder = decoder_name_;
  }
  s.frames_captured = frames_captured_.load();
  s.frames_processed = frames_processed_.load();
  s.corrupt_frames = corrupt_.load();
  s.bad_timestamps = bad_ts_.load();
  s.reconnects = reconnects_.load();
  s.stalls = stalls_.load();
  s.published = published_.load();
  {
    auto& t = s.tracking;
    t.available = !ORION_TRACKING_FALLBACK;
    {
      std::lock_guard lk(cfg_mu_);
      t.enabled = cfg_.tracking.enabled && !cfg_.detector.pattern_fit_runs();
      t.map.enabled = t.enabled && cfg_.tracking.map_guided;
      t.map.trusted = t.map.enabled && cfg_.tracking.map_trusted;
    }
    std::vector<uint32_t> full, tracked, fallback;
    int n1 = 0, tr1 = 0, full1 = 0, hinted1 = 0, trusted1 = 0;
    double pf_sum = 0;
    {
      std::lock_guard lk(trk_mu_);
      t.mode = s.streaming ? trk_mode_ : "";   // not streaming: no current mode (null)
      t.last_reason = trk_last_reason_;
      t.num_tracks = s.streaming ? trk_tracks_ : 0;
      t.new_tags = trk_new_tags_;
      t.lost_tags = trk_lost_tags_;
      t.research_rois = trk_research_rois_;
      t.resets = trk_resets_;
      t.last_reset_reason = trk_reset_reason_;
      auto& mg = t.map;
      mg.hint_new_tags = trk_hint_new_tags_;
      mg.trust_breaks = trk_trust_breaks_;
      mg.last_break_reason = trust_break_name(trk_last_break_);
      if (s.streaming) {
        const TrackingFrameInfo& li = trk_last_info_;
        mg.source = trk_map_source_;
        mg.hints = trk_hints_;
        mg.hints_accepted = li.num_hints;
        mg.hinted_tracks = li.hinted_tracks;
        mg.hint_rois = li.hint_rois;
        if (li.hinted_tracks > 0) mg.residual_px = li.hint_residual_px;
        mg.confirmed = li.hints_confirmed;
        mg.suspended = li.hints_suspended;
        mg.last_frame_trusted = li.hints_trusted;
      }
      for (size_t k = 0; k < trk_count_; ++k) {
        const TrkRec& r = trk_ring_[(trk_head_ + trk_ring_.size() - 1 - k) % trk_ring_.size()];
        const int64_t age = now - r.t;
        if (age > 5'000'000) break;
        (r.mode == TrackingMode::Tracked ? tracked : r.mode == TrackingMode::Full ? full : fallback).push_back(r.detect_us);
        if (age <= 1'000'000) {
          ++n1;
          pf_sum += r.pixel_fraction;
          if (r.mode == TrackingMode::Tracked) ++tr1;
          else ++full1;
          if (r.hinted) ++hinted1;
          if (r.trusted) ++trusted1;
        }
      }
    }
    if (n1 > 0) {
      t.tracked_fraction = double(tr1) / n1;
      t.mean_pixel_fraction = pf_sum / n1;
      t.full_scans_per_s = double(full1);
      t.map.hinted_fraction = double(hinted1) / n1;
      if (t.map.trusted) t.map.trusted_fraction = double(trusted1) / n1;
    }
    auto pct = [](std::vector<uint32_t>& v, TrackingStatusData::Pct& o) {
      if (v.empty()) return;
      std::sort(v.begin(), v.end());
      o.has = true;
      o.n = int(v.size());
      o.p50 = v[v.size() / 2];
      o.p99 = v[std::min(v.size() - 1, size_t(double(v.size()) * 0.99))];
    };
    pct(full, t.full);
    pct(tracked, t.tracked);
    pct(fallback, t.fallback);
  }
  return s;
}

void CameraPipeline::request_tracking_reset(const char* reason) {
  {
    std::lock_guard lk(trk_mu_);
    trk_req_reason_ = reason;
  }
  trk_reset_req_ = true;
}

void CameraPipeline::note_tracking_reset(const char* reason) {
  std::lock_guard lk(trk_mu_);
  ++trk_resets_;
  trk_reset_reason_ = reason;
}

}  // namespace orion
