#include "objdet/object_pipeline.h"

#include <unistd.h>

#include <algorithm>
#include <cmath>

#include "core/log.h"
#include "core/threads.h"
#include "core/time.h"
#include "nt/clock_sync.h"
#include "nt/obs_packet.h"
#include "nt/orion_nt.h"
#include "objdet/preprocess.h"

namespace orion::objdet {

struct ObjectPipeline::Plan {
  ObjectContext ctx;
  bool enabled = false;
  bool run = false;                 // workers should be running
  ModelMeta meta;
  std::string model_path;
  std::vector<int> cores;           // NPU core of each worker
  std::vector<int> cpus;
  bool color = false;               // feed colour frames
  SolveMode solve = SolveMode::Auto;
  uint32_t model_hash = 0;
  DecodeParams decode;
  std::vector<std::string> warnings;

  /// Everything that needs the workers restarted when it changes.
  bool same_workers(const Plan& o) const {
    return run == o.run && meta.id == o.meta.id && meta.file_stamp == o.meta.file_stamp && cores == o.cores &&
           cpus == o.cpus;
  }
};

namespace {

bool format_has_color(const std::string& fourcc) {
  return fourcc == "MJPG" || fourcc == "YUYV" || fourcc == "UYVY" || fourcc == "NV12";
}

}  // namespace

ObjectPipeline::ObjectPipeline(std::string camera_id, Deps deps) : id_(std::move(camera_id)), deps_(std::move(deps)) {
  plan_ = std::make_shared<Plan>();
}

ObjectPipeline::~ObjectPipeline() { stop(); }

std::shared_ptr<const ObjectPipeline::Plan> ObjectPipeline::plan() const {
  std::lock_guard lk(plan_mu_);
  return plan_;
}

void ObjectPipeline::configure(const ObjectContext& ctx) {
  std::lock_guard lk(apply_mu_);
  ctx_ = ctx;
  have_ctx_ = true;
  apply();
}

void ObjectPipeline::set_resources(const std::vector<int>& npu_cores, const std::vector<int>& cpus) {
  std::lock_guard lk(apply_mu_);
  if (npu_cores == npu_cores_ && cpus == cpus_) return;
  npu_cores_ = npu_cores;
  cpus_ = cpus;
  if (have_ctx_) apply();
}

void ObjectPipeline::models_changed() {
  std::lock_guard lk(apply_mu_);
  if (have_ctx_) apply();
}

void ObjectPipeline::stop() {
  std::lock_guard lk(apply_mu_);
  stop_workers();
  have_ctx_ = false;
  std::lock_guard pl(plan_mu_);
  plan_ = std::make_shared<Plan>();
  plan_gen_.fetch_add(1);
}

void ObjectPipeline::apply() {
  auto p = std::make_shared<Plan>();
  p->ctx = ctx_;
  p->enabled = ctx_.cfg.enabled;
  p->cpus = cpus_;
  p->solve = parse_solve_mode(ctx_.cfg.solve);
  p->decode.confidence = float(ctx_.cfg.confidence);
  p->decode.nms = float(ctx_.cfg.nms);
  p->decode.max_detections = std::clamp(ctx_.cfg.max_detections, 1, kObjsMaxObjects);
  p->decode.classes = ctx_.cfg.classes;
  std::string unavailable;
  if (p->enabled) {
    std::optional<ModelMeta> meta;
    if (!deps_.runtime || !deps_.runtime->available()) {
      unavailable = deps_.runtime ? deps_.runtime->reason : "no NPU runtime";
    } else if (ctx_.cfg.model.empty()) {
      unavailable = "no model selected";
    } else if (!deps_.models || !(meta = deps_.models->get(ctx_.cfg.model))) {
      unavailable = "the selected model '" + ctx_.cfg.model + "' does not exist";
    } else {
      p->meta = *meta;
      p->model_path = deps_.models->file_path(meta->id);
      p->model_hash = fnv1a32(meta->id);
      p->cores = npu_cores_;
      p->run = !p->cores.empty();
      const bool has_color = format_has_color(ctx_.format);
      p->color = ctx_.cfg.color != "gray" && has_color;
      if (ctx_.cfg.color == "color" && !has_color)
        p->warnings.push_back("colour input was asked for, but the camera mode (" + ctx_.format +
                              ") has no colour: the gray image is used");
    }
  }
  std::shared_ptr<const Plan> old = plan();
  const bool restart = !old->same_workers(*p);
  if (restart) stop_workers();
  {
    std::lock_guard lk(st_mu_);
    unavailable_ = unavailable;
  }
  {
    std::lock_guard lk(plan_mu_);
    plan_ = p;
    plan_gen_.fetch_add(1);
  }
  min_period_us_.store(ctx_.cfg.max_fps > 0 ? int64_t(1e6 / ctx_.cfg.max_fps) : 0);
  if (restart) model_gray_ = false;   // not known until the new model is loaded
  want_mode_.store(int(p->color && !model_gray_ ? Want::Color : Want::Gray));
  if (restart && p->run) start_workers(p);
}

void ObjectPipeline::start_workers(const std::shared_ptr<const Plan>& p) {
  const size_t n = p->cores.size();
  {
    std::lock_guard lk(st_mu_);
    worker_errors_.assign(n, "");
    worker_loaded_.assign(n, 0);
    worker_failed_.assign(n, 0);
    facts_ = Facts{};
  }
  rate_.reset();
  st_pre_.reset();
  st_infer_.reset();
  st_post_.reset();
  st_lat_.reset();
  stop_ = false;
  slot_.reopen();
  hungry_ = 0;
  running_ = true;
  log::info("camera {}: object detection starting, model '{}', {} worker(s) on NPU core(s) {}", id_, p->meta.id, n,
            [&] {
              std::string s;
              for (int c : p->cores) s += (s.empty() ? "" : ",") + std::to_string(c);
              return s;
            }());
  for (size_t i = 0; i < n; ++i) threads_.emplace_back([this, i] { worker_loop(int(i)); });
}

void ObjectPipeline::stop_workers() {
  running_ = false;
  stop_ = true;
  slot_.close();
  for (auto& t : threads_)
    if (t.joinable()) t.join();
  threads_.clear();
  slot_.clear();
  std::lock_guard lk(st_mu_);
  worker_errors_.clear();
  worker_loaded_.clear();
  worker_failed_.clear();
  facts_ = Facts{};
}

void ObjectPipeline::set_worker_error(int index, const std::string& e) {
  std::lock_guard lk(st_mu_);
  if (size_t(index) < worker_errors_.size()) {
    worker_errors_[size_t(index)] = e;
    worker_failed_[size_t(index)] = e.empty() ? 0 : 1;
  }
}

ObjectPipeline::Want ObjectPipeline::wants(int64_t t_cap_us) const {
  if (!running_.load(std::memory_order_relaxed) || hungry_.load(std::memory_order_relaxed) <= 0) return Want::None;
  const int64_t period = min_period_us_.load(std::memory_order_relaxed);
  // 10 % slack: a 30 fps limit on a 60 fps camera takes every second frame despite jitter.
  if (period > 0 && t_cap_us - last_offer_cap_.load(std::memory_order_relaxed) < period - period / 10) return Want::None;
  return Want(want_mode_.load(std::memory_order_relaxed));
}

void ObjectPipeline::offer(ObjectFrame&& f) {
  last_offer_cap_.store(f.t_cap, std::memory_order_relaxed);
  slot_.put(std::move(f));
}

void ObjectPipeline::worker_loop(int index) {
  set_thread_name("obj" + std::to_string(index) + "-" + id_.substr(0, 9));
  uint64_t pgen = plan_gen_.load();
  std::shared_ptr<const Plan> P = plan();
  if (!P->cpus.empty()) pin_current_thread(P->cpus);
  const int core = size_t(index) < P->cores.size() ? P->cores[size_t(index)] : -1;

  // The worker process is started by this thread and lives no longer than it (see NpuWorker::start).
  NpuWorker worker;
  NpuModelInfo info;
  YoloDecoder decoder;
  Preprocessor pre;
  std::vector<Detection> dets;
  bool loaded = false;
  int64_t next_try = 0, backoff = 1'000'000;
  std::string last_logged;

  auto fail_load = [&](const std::string& why, bool permanent) {
    const std::string log_text = worker.take_log();
    worker.stop();
    set_worker_error(index, why);
    n_errors_.fetch_add(1, std::memory_order_relaxed);
    if (why != last_logged) {
      last_logged = why;
      log::warn("camera {}: object detection worker {}: {}", id_, index, why);
      if (!log_text.empty()) log::warn("camera {}: orion-npu said: {}", id_, log_text);
    }
    next_try = mono_us() + (permanent ? 30'000'000 : backoff);
    backoff = std::min<int64_t>(backoff * 2, 8'000'000);
  };

  while (!stop_) {
    if (plan_gen_.load(std::memory_order_relaxed) != pgen) {
      pgen = plan_gen_.load();   // read first: a change in between is picked up next time round
      P = plan();
    }
    if (!loaded) {
      if (mono_us() < next_try) {
        usleep(50'000);
        continue;
      }
      std::string err;
      if (!worker.start(*deps_.runtime, err)) {
        fail_load(err, false);
        continue;
      }
      if (!worker.load(P->model_path, core >= 0 ? (1u << core) : 0u, info, err)) {
        fail_load("the model could not be loaded: " + err, false);
        continue;
      }
      if (!decoder.configure(info, err)) {
        fail_load(err, true);
        continue;
      }
      {
        std::lock_guard lk(st_mu_);
        facts_.known = true;
        facts_.layout = decoder.layout().name();
        facts_.in_w = info.in_w;
        facts_.in_h = info.in_h;
        facts_.num_classes = decoder.layout().num_classes;
        facts_.quantized = decoder.quantized();
        facts_.core_warning = info.warning;
        if (size_t(index) < worker_loaded_.size()) worker_loaded_[size_t(index)] = 1;
      }
      set_worker_error(index, "");
      if (info.in_c == 1) {
        // A one-channel model never needs the colour frame, whatever the setting says.
        model_gray_ = true;
        want_mode_.store(int(Want::Gray));
      }
      if (const std::string t = worker.take_log(); !t.empty()) log::debug("camera {}: orion-npu: {}", id_, t);
      log::info("camera {}: object detection worker {} ready: {} {}x{}x{}, {} classes, {}, runtime {}, driver {}", id_,
                index, decoder.layout().name(), info.in_w, info.in_h, info.in_c, decoder.layout().num_classes,
                decoder.quantized() ? "quantized" : "float", info.api_version, info.drv_version);
      loaded = true;
      backoff = 1'000'000;
      last_logged.clear();
    }

    ObjectFrame f;
    hungry_.fetch_add(1, std::memory_order_relaxed);
    const bool got = slot_.take(f, std::chrono::microseconds(100'000));
    hungry_.fetch_sub(1, std::memory_order_relaxed);
    if (!got) continue;
    const int64_t t0 = mono_us();
    // Settings changed while this thread waited for the frame apply to this frame already.
    if (plan_gen_.load(std::memory_order_relaxed) != pgen) {
      pgen = plan_gen_.load();   // read first: a change in between is picked up next time round
      P = plan();
    }

    const Letterbox lb = Letterbox::make(f.width, f.height, info.in_w, info.in_h, info.in_c);
    bool ok = true;
    std::string err;
    if (f.raw && f.raw_format == PixelFormat::MJPG) {
      ok = pre.jpeg(f.raw->pixels(), f.raw->meta.bytes, lb, worker.input(), &err);
    } else if (f.raw) {
      ok = pre.yuv(f.raw->pixels(), f.raw->meta.bytes, f.raw_format, f.raw_stride, lb, worker.input());
      if (!ok) err = "unsupported raw frame";
    } else if (f.gray) {
      pre.gray(f.gray->pixels(), f.gray->meta.stride, lb, worker.input());
    } else {
      ok = false;
      err = "empty frame";
    }
    // Give the pool buffers back before the inference: the capture thread needs them.
    ObjectFrame meta;
    meta.width = f.width;
    meta.height = f.height;
    meta.t_cap = f.t_cap;
    meta.seq = f.seq;
    f = ObjectFrame{};
    if (!ok) {
      n_errors_.fetch_add(1, std::memory_order_relaxed);
      log::debug("camera {}: object detection input: {}", id_, err);
      continue;
    }
    const int64_t t1 = mono_us();

    uint32_t infer_us = 0;
    if (!worker.run(infer_us, err)) {
      n_errors_.fetch_add(1, std::memory_order_relaxed);
      if (!worker.running()) {
        // The process died or hung (and was killed): start a new one.
        const std::string said = worker.take_log();
        log::warn("camera {}: object detection worker {} failed ({}); restarting it{}", id_, index, err,
                  said.empty() ? "" : ". orion-npu said: " + said);
        worker.stop();
        n_restarts_.fetch_add(1, std::memory_order_relaxed);
        loaded = false;
        {
          std::lock_guard lk(st_mu_);
          if (size_t(index) < worker_loaded_.size()) worker_loaded_[size_t(index)] = 0;
        }
        next_try = mono_us() + 200'000;
      } else {
        log::debug("camera {}: inference failed: {}", id_, err);
      }
      continue;
    }
    const int64_t t2 = mono_us();

    decoder.decode(info, P->decode, dets);
    // Model-input coordinates -> image coordinates, clamped to the image.
    size_t kept = 0;
    for (Detection& d : dets) {
      lb.to_image(d.x1, d.y1, d.x1, d.y1);
      lb.to_image(d.x2, d.y2, d.x2, d.y2);
      d.x1 = std::clamp(d.x1, 0.0f, float(meta.width));
      d.x2 = std::clamp(d.x2, 0.0f, float(meta.width));
      d.y1 = std::clamp(d.y1, 0.0f, float(meta.height));
      d.y2 = std::clamp(d.y2, 0.0f, float(meta.height));
      if (d.x2 - d.x1 >= 1.0f && d.y2 - d.y1 >= 1.0f) dets[kept++] = d;
    }
    dets.resize(kept);
    const int64_t t3 = mono_us();
    publish(*P, meta, dets, infer_us, t0, t1, t2, t3);
  }
  worker.stop();
}

void ObjectPipeline::publish(const Plan& P, const ObjectFrame& meta, std::vector<Detection>& dets, uint32_t infer_us,
                             int64_t t0, int64_t t1, int64_t t2, int64_t t3) {
  std::lock_guard lk(pub_mu_);
  // Results leave in capture order: one that finishes after a newer one was published is dropped.
  // (A capture time far in the past means the clock source restarted: accept it.)
  if (meta.t_cap <= last_pub_cap_ && last_pub_cap_ - meta.t_cap < 5'000'000) {
    n_stale_.fetch_add(1, std::memory_order_relaxed);
    return;
  }
  last_pub_cap_ = meta.t_cap;

  const uint64_t tkey = (uint64_t(P.model_hash) << 32) ^ uint64_t(P.meta.file_stamp);
  if (tkey != tracker_key_) {
    tracker_.reset();
    tracker_key_ = tkey;
  }
  tracker_.update(dets, meta.t_cap, assign_);

  const CameraModel* cam = nullptr;
  if (P.ctx.model && P.ctx.model->width == meta.width && P.ctx.model->height == meta.height) cam = &*P.ctx.model;
  const double focal = cam ? cam->focal() : 0.0;
  Pose3 r2c = P.ctx.r2c;
  if (deps_.nt)
    if (auto o = deps_.nt->robot_to_camera_override(P.ctx.nickname)) r2c = *o;

  int64_t ts_server = meta.t_cap;
  const bool synced = deps_.clock ? deps_.clock->to_server(meta.t_cap, ts_server) : false;
  std::optional<PlanarPose> robot_pose;
  if (deps_.nt && synced) robot_pose = deps_.nt->robot_pose().at(meta.t_cap);

  const size_t n = dets.size();
  pkt_objs_.resize(n);
  outs_.resize(n);
  for (size_t i = 0; i < n; ++i) {
    const Detection& d = dets[i];
    ObjsObject& po = pkt_objs_[i];
    ObjectOut& oo = outs_[i];
    po = ObjsObject{};
    po.class_id = uint16_t(std::clamp(d.cls, 0, 65535));
    po.track_id = assign_[i].track_id;
    po.age_frames = assign_[i].age_frames;
    po.confidence = d.score;
    po.x1 = d.x1;
    po.y1 = d.y1;
    po.x2 = d.x2;
    po.y2 = d.y2;
    BoxNorm bn;
    if (cam) {
      // Calibrations use pixel centres at integer coordinates; boxes are continuous coordinates.
      const double x1 = d.x1 - 0.5, y1 = d.y1 - 0.5, x2 = d.x2 - 0.5, y2 = d.y2 - 0.5;
      const double cx = 0.5 * (x1 + x2), cy = 0.5 * (y1 + y2);
      double t;
      cam->undistort_normalized(cx, cy, bn.ncx, bn.ncy);
      cam->undistort_normalized(x1, cy, bn.nx1, t);
      cam->undistort_normalized(x2, cy, bn.nx2, t);
      cam->undistort_normalized(cx, y1, t, bn.ny1);
      cam->undistort_normalized(cx, y2, t, bn.ny2);
    }
    const ClassGeometry geom = size_t(d.cls) < P.meta.classes.size() ? P.meta.classes[size_t(d.cls)] : ClassGeometry{};
    const double box[4] = {d.x1, d.y1, d.x2, d.y2};
    const LocateResult lr = locate(box, bn, geom, P.solve, focal, r2c, meta.width, meta.height);
    po.flags = lr.flags;
    po.ncx = float(bn.ncx);
    po.ncy = float(bn.ncy);
    po.nx1 = float(bn.nx1);
    po.ny1 = float(bn.ny1);
    po.nx2 = float(bn.nx2);
    po.ny2 = float(bn.ny2);
    po.rx = float(lr.robot.x);
    po.ry = float(lr.robot.y);
    po.rz = float(lr.robot.z);
    po.range_std = float(lr.range_std);

    oo.class_id = d.cls;
    if (size_t(d.cls) < P.meta.labels.size()) oo.label = P.meta.labels[size_t(d.cls)];
    else oo.label = "class " + std::to_string(d.cls);
    oo.confidence = d.score;
    oo.track_id = po.track_id;
    oo.age_frames = po.age_frames;
    oo.box[0] = d.x1;
    oo.box[1] = d.y1;
    oo.box[2] = d.x2;
    oo.box[3] = d.y2;
    oo.flags = lr.flags;
    oo.yaw = lr.yaw;
    oo.elevation = lr.elevation;
    oo.robot = lr.robot;
    oo.range_std = lr.range_std;
    oo.distance = (lr.robot - r2c.t).norm();
    oo.has_field = false;
    if ((lr.flags & kObjPositionValid) && robot_pose) {
      const double c = std::cos(robot_pose->yaw), s = std::sin(robot_pose->yaw);
      oo.field = {robot_pose->x + c * lr.robot.x - s * lr.robot.y, robot_pose->y + s * lr.robot.x + c * lr.robot.y,
                  lr.robot.z};
      oo.has_field = true;
    }
  }

  const int64_t now = mono_us();
  rate_.tick(now);
  ObjsHeader h;
  h.flags = uint8_t((synced ? kObjsTimeSynced : 0) | (cam ? kObjsCalibrated : 0));
  h.frame_seq = meta.seq;
  h.capture_time_us = ts_server;
  h.latency_us = uint32_t(std::clamp<int64_t>(now - meta.t_cap, 0, 0xFFFFFFFFll));
  h.inference_us = infer_us;
  h.width = uint16_t(std::clamp(meta.width, 0, 65535));
  h.height = uint16_t(std::clamp(meta.height, 0, 65535));
  h.fps = float(rate_.rate(now));
  h.focal_px = float(focal);
  const Quat q = quat_from_rot(r2c.R);
  const double rv[7] = {r2c.t.x, r2c.t.y, r2c.t.z, q.w, q.x, q.y, q.z};
  for (int i = 0; i < 7; ++i) h.r2c[i] = float(rv[i]);
  h.model_hash = P.model_hash;
  build_objects_packet(h, pkt_objs_.data(), int(n), pkt_);

  if (deps_.nt) {
    if (topics_nick_ != P.ctx.nickname) {
      const ObjTopics t = deps_.nt->object_topics(P.ctx.nickname);
      t_objects_ = t.objects;
      t_classes_ = t.classes;
      t_poses_ = t.poses;
      topics_nick_ = P.ctx.nickname;
      last_classes_pub_ = 0;
    }
    batch_.clear();
    batch_.add_raw(t_objects_, ts_server, pkt_.data(), pkt_.size());
    const int64_t cp = deps_.nt->convenience_period_us();
    const bool conv = cp == 0 || (cp > 0 && now - last_conv_pub_ >= cp);
    if (conv && robot_pose) {
      last_conv_pub_ = now;
      poses_buf_.clear();
      for (const ObjectOut& o : outs_)
        if (o.has_field) append_pose3d_struct(poses_buf_, Pose3{Mat3::identity(), o.field});
      batch_.add_raw(t_poses_, ts_server, poses_buf_.data(), poses_buf_.size());
    }
    // Labels: when they change, and every 2 s so a reconnected server gets them again.
    const uint64_t crev = (uint64_t(P.model_hash) << 32) ^ uint64_t(P.meta.revision);
    if (crev != classes_rev_pub_ || now - last_classes_pub_ > 2'000'000) {
      classes_rev_pub_ = crev;
      last_classes_pub_ = now;
      batch_.add_string_array(t_classes_, ts_server, P.meta.labels);
    }
    deps_.nt->send(batch_);
  }

  results_.update([&](ObjectsResultData& r) {
    r.valid = true;
    if (r.camera != id_) r.camera = id_;
    r.seq = meta.seq;
    r.capture_us = meta.t_cap;
    r.capture_server_us = ts_server;
    r.time_synced = synced;
    r.width = meta.width;
    r.height = meta.height;
    r.inference_ms = infer_us / 1000.0;
    r.latency_ms = double(now - meta.t_cap) / 1000.0;
    r.calibrated = cam != nullptr;
    r.objects = outs_;
  });
  const int64_t t4 = mono_us();
  st_pre_.add(double(t1 - t0) / 1000.0);
  st_infer_.add(infer_us / 1000.0);
  st_post_.add(double((t3 - t2) + (t4 - t3)) / 1000.0);
  st_lat_.add(double(t4 - meta.t_cap) / 1000.0);
  n_results_.fetch_add(1, std::memory_order_relaxed);
  n_objects_.store(int(n), std::memory_order_relaxed);
  if (deps_.on_result) deps_.on_result();
}

ObjectStatusData ObjectPipeline::status() const {
  ObjectStatusData s;
  const std::shared_ptr<const Plan> P = plan();
  s.results = n_results_.load();
  s.stale = n_stale_.load();
  s.errors = n_errors_.load();
  s.restarts = n_restarts_.load();
  if (!P->enabled) return s;
  s.warnings = P->warnings;
  if (!P->meta.id.empty()) s.model = P->meta.id;
  s.input = P->color ? "color" : "gray";
  s.cores = P->cores;
  std::lock_guard lk(st_mu_);
  if (!unavailable_.empty()) {
    s.state = "unavailable";
    s.error = unavailable_;
    s.input.clear();
    return s;
  }
  int loaded = 0, failed = 0;
  std::string first_error;
  for (size_t i = 0; i < worker_loaded_.size(); ++i) {
    loaded += worker_loaded_[i];
    if (worker_failed_[i]) {
      ++failed;
      if (first_error.empty()) first_error = worker_errors_[i];
    }
  }
  s.workers = loaded;
  if (loaded > 0) {
    s.state = "running";
    if (failed) s.warnings.push_back(std::to_string(failed) + " worker(s) not running: " + first_error);
  } else if (failed > 0) {
    s.state = "error";
    s.error = first_error;
  } else {
    s.state = "starting";
  }
  if (facts_.known) {
    s.layout = facts_.layout;
    s.in_w = facts_.in_w;
    s.in_h = facts_.in_h;
    s.num_classes = facts_.num_classes;
    s.quantized = facts_.quantized;
    if (want_mode_.load() == int(Want::Gray)) s.input = "gray";
    if (!facts_.core_warning.empty()) s.warnings.push_back(facts_.core_warning);
    if (!P->meta.labels.empty() && int(P->meta.labels.size()) != facts_.num_classes)
      s.warnings.push_back("the model has " + std::to_string(facts_.num_classes) + " classes but " +
                           std::to_string(P->meta.labels.size()) + " labels were given");
    const bool declared_v5 = P->meta.version == "yolov5";
    if (declared_v5 != (facts_.layout == "yolov5"))
      s.warnings.push_back("the model was declared as " + P->meta.version + " but its outputs are " + facts_.layout +
                           ": it is decoded as " + facts_.layout);
    if (!facts_.quantized)
      s.warnings.push_back("the model is not quantized (float outputs): it runs, but slower than an int8 model");
  }
  if (s.state == "running") {
    const int64_t now = mono_us();
    s.fps = rate_.rate(now);
    s.objects = s.fps > 0 ? n_objects_.load() : 0;
    if (st_lat_.count()) {
      s.pre_ms = st_pre_.median();
      s.infer_ms = st_infer_.median();
      s.post_ms = st_post_.median();
      s.lat_ms = st_lat_.median();
      s.lat_p99 = st_lat_.p99();
    }
  }
  return s;
}

}  // namespace orion::objdet
