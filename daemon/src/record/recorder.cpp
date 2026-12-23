#include "record/recorder.h"

#include <sys/stat.h>
#include <unistd.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <ctime>

#include "config/types.h"
#include "core/fs.h"
#include "core/log.h"
#include "core/threads.h"
#include "core/time.h"
#include "decode/jpeg.h"

namespace orion {

Recorder::Recorder(std::string dir, SyncInfo sync_info) : dir_(std::move(dir)), sync_info_(std::move(sync_info)) {
  fs::mkdirs(dir_);
}

Recorder::~Recorder() { stop("shutdown"); }

void Recorder::set_limits(double max_mb, double reserve_mb, int q, double max_fps) {
  std::lock_guard lk(mu_);
  max_mb_ = max_mb;
  reserve_mb_ = reserve_mb;
  quality_ = q;
  max_fps_ = max_fps;
}

double RecRateLimiter::target_fps(double max_fps) const {
  double base = max_fps > 0 ? max_fps : (interval_us_ > 0 ? 1e6 / interval_us_ : 0);
  if (base <= 0) return 0;
  if (scale_ <= 1) return max_fps > 0 ? max_fps : 0;
  return std::max(std::min(kMinFps, base), base / scale_);
}

double RecRateLimiter::nominal_fps(double camera_fps, double max_fps) {
  if (camera_fps <= 0) return max_fps > 0 ? max_fps : 0;
  if (max_fps <= 0) return camera_fps;
  // accept() keeps a frame once >= 0.85 periods of the cap have passed since the last kept one.
  const double k = std::max(1.0, std::ceil(kKeepFraction * camera_fps / max_fps - 1e-9));
  return camera_fps / k;
}

bool RecRateLimiter::accept(int64_t t, double max_fps, size_t queue_len, size_t queue_cap) {
  if (prev_t_ >= 0 && t > prev_t_) {
    const double d = double(t - prev_t_);
    interval_us_ = interval_us_ <= 0 ? d : 0.9 * interval_us_ + 0.1 * d;
  }
  prev_t_ = t;
  // Adapt to the writer: back off while it is behind, recover slowly once it has caught up.
  if (queue_cap > 0 && queue_len * 2 >= queue_cap) {
    if (last_change_ < 0 || t - last_change_ >= kBackoffUs) {
      ++scale_;
      last_change_ = t;
    }
  } else if (queue_len == 0 && scale_ > 1 && (last_change_ < 0 || t - last_change_ >= kRecoverUs)) {
    --scale_;
    last_change_ = t;
  }
  const double fps = target_fps(max_fps);
  if (fps <= 0) {
    last_keep_ = t;
    return true;
  }
  const double period = 1e6 / fps;
  // 0.85: keep a frame that arrives a little early (jitter) rather than skipping two in a row.
  if (last_keep_ < 0 || double(t - last_keep_) >= kKeepFraction * period || t < last_keep_) {
    last_keep_ = t;
    return true;
  }
  return false;
}

static std::string sanitize(const std::string& s) {
  std::string o;
  for (char c : s) {
    if (std::isalnum(static_cast<unsigned char>(c)) || c == '-' || c == '_') o.push_back(c);
    else if (!o.empty() && o.back() != '_') o.push_back('_');
    if (o.size() >= 48) break;
  }
  return o;
}

bool Recorder::recording_camera(const std::string& cam) const {
  std::lock_guard lk(mu_);
  return active_ && tracks_.count(cam);
}

std::string Recorder::current_file(const std::string& cam) const {
  std::lock_guard lk(mu_);
  auto it = tracks_.find(cam);
  if (!active_ || it == tracks_.end()) return "";
  return it->second->base + ".mkv";
}

bool Recorder::start(const std::string& label, const std::string& match, const std::string& trigger,
                     const std::vector<RecCameraInfo>& cams, std::string& err) {
  std::lock_guard op(op_mu_);
  std::lock_guard lk(mu_);
  if (active_) {
    err = "already recording";
    return false;
  }
  if (cams.empty()) {
    err = "no streaming cameras to record";
    return false;
  }
  auto ds = fs::disk_space(dir_);
  if (double(ds.free_bytes) / 1048576.0 < reserve_mb_) {
    err = "free disk space is below the reserve (" + std::to_string(int(reserve_mb_)) + " MB)";
    return false;
  }
  time_t now = time(nullptr);
  struct tm tmv;
  localtime_r(&now, &tmv);
  char tbuf[32];
  strftime(tbuf, sizeof tbuf, "%Y%m%d-%H%M%S", &tmv);
  std::string id = tbuf;
  if (!match.empty()) id += "_" + sanitize(match);
  if (!label.empty()) id += "_" + sanitize(label);
  std::string base_id = id;
  for (int n = 2; fs::exists(dir_ + "/" + id); ++n) id = base_id + "-" + std::to_string(n);
  rec_dir_ = dir_ + "/" + id;
  if (!fs::mkdirs(rec_dir_)) {
    err = "cannot create " + rec_dir_;
    return false;
  }
  tracks_.clear();
  for (const auto& c : cams) {
    auto t = std::make_unique<Track>();
    t->info = c;
    t->base = sanitize(c.nickname.empty() ? c.id : c.nickname);
    std::string e;
    if (!t->mkv.open(rec_dir_ + "/" + t->base + ".mkv", c.width, c.height, e,
                     RecRateLimiter::nominal_fps(c.fps, max_fps_.load()))) {
      err = e;
      tracks_.clear();
      fs::remove_tree(rec_dir_);
      return false;
    }
    t->csv = std::fopen((rec_dir_ + "/" + t->base + ".frames.csv").c_str(), "we");
    if (!t->csv) {
      err = "cannot create frames.csv";
      tracks_.clear();
      fs::remove_tree(rec_dir_);
      return false;
    }
    std::fputs("frame_index,capture_mono_us,capture_server_us,synced,exposure_us,num_tags,file_offset\n", t->csv);
    tracks_[c.id] = std::move(t);
  }
  st_ = RecordingState{};
  done_files_.clear();
  st_.active = true;
  st_.label = label;
  st_.trigger = trigger;
  st_.id = id;
  match_ = match;
  started_mono_ = mono_us();
  st_.started_at_us = started_mono_;
  pending_error_.clear();
  for (auto& [cid, t] : tracks_) {
    write_meta(t.get(), false);
    Track* tp = t.get();
    tp->th = std::thread([this, tp] { writer_loop(tp); });
  }
  active_ = true;
  monitor_stop_ = false;
  monitor_ = std::thread([this] {
    set_thread_name("hy-recmon");
    pin_current_thread(background_cpus(available_cpus()));
    while (!monitor_stop_) {
      for (int i = 0; i < 10 && !monitor_stop_; ++i) usleep(100000);
      if (monitor_stop_) break;
      std::string why;
      bool low = false;
      double reserve_mb;
      {
        std::lock_guard lk2(mu_);
        reserve_mb = reserve_mb_;
        if (!pending_error_.empty()) why = pending_error_;
        auto ds2 = fs::disk_space(dir_);
        if (why.empty() && double(ds2.free_bytes) / 1048576.0 < reserve_mb_) {
          low = true;
          why = "free disk space fell below the reserve";
        }
      }
      if (!why.empty()) {
        // Stop from this thread (stop_locked() detaches it instead of joining itself). try_lock:
        // a stop() that already holds op_mu_ is joining this thread, so waiting would deadlock;
        // it is stopping the recording anyway. A busy drop_camera() just means: check again.
        std::unique_lock op(op_mu_, std::try_to_lock);
        if (!op.owns_lock()) {
          if (monitor_stop_) break;
          continue;
        }
        if (monitor_stop_) break;
        if (low) {
          // Older recordings go first; stop only when that did not free enough.
          enforce_retention_locked();
          if (double(fs::disk_space(dir_).free_bytes) / 1048576.0 >= reserve_mb) continue;
        }
        stop_locked(why);
        break;
      }
    }
  });
  log::info("recording started: {} ({} cameras, trigger {})", id, tracks_.size(), trigger);
  return true;
}

void Recorder::writer_loop(Track* t) {
  set_thread_name("hy-rec");
  pin_current_thread(background_cpus(available_cpus()));
  set_background_priority(10);
  JpegEncoder enc;
  std::vector<uint8_t> jpeg_buf;
  int64_t last_sync = mono_us();
  for (;;) {
    RecFrame f;
    {
      std::unique_lock lk(t->mu);
      t->cv.wait_for(lk, std::chrono::milliseconds(200), [&] { return !t->q.empty() || t->stop; });
      if (t->q.empty()) {
        if (t->stop) break;
        continue;
      }
      f = std::move(t->q.front());
      t->q.pop_front();
    }
    const uint8_t* data = nullptr;
    size_t n = 0;
    if (f.jpeg) {
      data = f.jpeg->pixels();
      n = f.jpeg->meta.bytes;
    } else if (f.gray) {
      const auto& m = f.gray->meta;
      if (!enc.encode_gray(f.gray->pixels(), m.width, m.height, m.stride, quality_.load(), jpeg_buf)) continue;
      data = jpeg_buf.data();
      n = jpeg_buf.size();
    } else {
      continue;
    }
    if (t->first_mono < 0) {
      t->first_mono = f.capture_mono_us;
      t->first_server = f.capture_server_us;
      t->first_synced = f.synced;
    }
    uint64_t off = 0;
    std::string err;
    if (!t->error.empty()) {
      t->dropped++;
      continue;
    }
    if (!t->mkv.write_frame(data, n, f.capture_mono_us - t->first_mono, off, err)) {
      t->error = err;
      t->dropped++;
      log::error("recording {}: {}", t->base, err);
      std::lock_guard lk(mu_);
      pending_error_ = "write failed (" + t->base + "): " + err;
      continue;
    }
    std::fprintf(t->csv, "%u,%lld,%lld,%d,%d,%d,%llu\n", f.frame_index, (long long)f.capture_mono_us,
                 (long long)f.capture_server_us, f.synced ? 1 : 0, f.exposure_us, f.num_tags, (unsigned long long)off);
    // Hand the index line to the kernel per frame (one small write) so a crash / kill -9 never
    // leaves the CSV behind the MKV; fdatasync (power loss) stays at once per second below.
    std::fflush(t->csv);
    t->frames++;
    t->bytes = t->mkv.bytes();
    f = RecFrame{};   // release buffers before syncing
    if (mono_us() - last_sync > 1000000) {
      std::fflush(t->csv);
      ::fdatasync(fileno(t->csv));
      t->mkv.sync();
      last_sync = mono_us();
    }
  }
}

int64_t Recorder::submit(const std::string& cam, RecFrame&& f) {
  Track* t = nullptr;
  std::lock_guard lk(mu_);   // held while the track is used: stop() destroys tracks once it has swapped them out
  if (!active_) return -1;
  auto it = tracks_.find(cam);
  if (it == tracks_.end()) return -1;
  t = it->second.get();
  std::lock_guard tl(t->mu);
  if (t->stop) return -1;
  if (!t->limiter.accept(f.capture_mono_us, max_fps_.load(), t->q.size(), kQueue)) {
    t->skipped++;
    return -1;
  }
  if (t->q.size() >= kQueue) {
    t->dropped++;
    return -1;
  }
  f.frame_index = t->next_index++;
  int64_t idx = f.frame_index;
  t->q.push_back(std::move(f));
  t->cv.notify_one();
  return idx;
}

void Recorder::write_meta(Track* t, bool complete) {
  nlohmann::json j = {
      {"camera", t->info.id},
      {"nickname", t->info.nickname},
      {"video", t->base + ".mkv"},
      {"index", t->base + ".frames.csv"},
      {"width", t->info.width},
      {"height", t->info.height},
      {"sourceFormat", t->info.format},
      {"passthrough", t->info.format == "MJPG"},
      {"camera_meta", t->info.meta},
      {"label", st_.label},
      {"match", match_},
      {"trigger", st_.trigger},
      {"complete", complete},
      {"frames", t->frames.load()},
      {"droppedFrames", t->dropped.load()},
      {"skippedFrames", t->skipped.load()},
      {"maxFps", max_fps_.load()},
      {"startMonoUs", t->first_mono >= 0 ? nlohmann::json(t->first_mono) : nlohmann::json(nullptr)},
      {"startServerUs", t->first_mono >= 0 ? nlohmann::json(t->first_server) : nlohmann::json(nullptr)},
      {"startSynced", t->first_synced},
      {"startWallMs", wall_ms() - (mono_us() - started_mono_) / 1000},
      {"timeSync", sync_info_ ? sync_info_() : nlohmann::json(nullptr)},
      {"note", "MKV timestamps are capture_mono_us - startMonoUs (µs). Log time of frame i = capture_server_us in "
               "frames.csv (robot/FPGA µs) when synced."},
  };
  if (!t->error.empty()) j["error"] = t->error;
  fs::atomic_write(rec_dir_ + "/" + t->base + ".json", dump_json(j, 2));
}

void Recorder::stop(const std::string& why) {
  std::lock_guard op(op_mu_);
  stop_locked(why);
}

RecFileState Recorder::finish_track(Track* t) {
  {
    std::lock_guard lk(t->mu);
    t->stop = true;
  }
  t->cv.notify_all();
  if (t->th.joinable()) t->th.join();
  std::string err;
  t->mkv.close(&err);
  if (t->csv) {
    std::fflush(t->csv);
    ::fsync(fileno(t->csv));
    std::fclose(t->csv);
    t->csv = nullptr;
  }
  t->q.clear();   // frames the writer never took (their pools may be about to go away)
  write_meta(t, true);
  return {t->info.id, t->base + ".mkv", t->frames.load(), t->dropped.load(), t->bytes.load(), t->skipped.load()};
}

void Recorder::drop_camera(const std::string& cam_id) {
  std::lock_guard op(op_mu_);
  std::unique_ptr<Track> t;
  bool none_left = false;
  {
    std::lock_guard lk(mu_);
    if (!active_) return;
    auto it = tracks_.find(cam_id);
    if (it == tracks_.end()) return;
    t = std::move(it->second);
    tracks_.erase(it);   // submit() for this camera returns -1 from now on
    none_left = tracks_.empty();
  }
  RecFileState fstate = finish_track(t.get());
  {
    std::lock_guard lk(mu_);
    done_files_.push_back(fstate);
  }
  log::info("recording: camera {} removed, its files are complete", cam_id);
  if (none_left) stop_locked("camera removed");
}

// Stops somebody asked for: the dashboard, robot code ("nt"), the robot being disabled ("auto").
// Any other reason is an error to show.
static bool asked_for(const std::string& why) {
  return why.empty() || why == "manual" || why == "nt" || why == "auto" || why == "shutdown";
}

void Recorder::stop_locked(const std::string& why) {
  std::map<std::string, std::unique_ptr<Track>> tracks;
  std::thread mon;
  std::vector<RecFileState> files;
  {
    std::lock_guard lk(mu_);
    if (!active_) return;
    active_ = false;
    tracks.swap(tracks_);
    files = done_files_;
    done_files_.clear();
    mon = std::move(monitor_);
    monitor_stop_ = true;
    if (!asked_for(why)) st_.error = why;
  }
  if (mon.joinable() && mon.get_id() != std::this_thread::get_id()) mon.join();
  else if (mon.joinable()) mon.detach();
  for (auto& [id, t] : tracks) {   // signal every writer first, then join (they finish in parallel)
    {
      std::lock_guard lk(t->mu);
      t->stop = true;
    }
    t->cv.notify_all();
  }
  for (auto& [id, t] : tracks) files.push_back(finish_track(t.get()));
  {
    std::lock_guard lk(mu_);
    st_.active = false;
    st_.duration_s = double(mono_us() - started_mono_) / 1e6;
    st_.files = files;
  }
  if (!asked_for(why)) log::warn("recording stopped: {}", why);
  else log::info("recording stopped ({})", why.empty() ? "manual" : why);
}

RecordingState Recorder::state() const {
  std::lock_guard lk(mu_);
  RecordingState s = st_;
  if (active_) {
    s.duration_s = double(mono_us() - started_mono_) / 1e6;
    s.files = done_files_;
    for (const auto& [id, t] : tracks_)
      s.files.push_back({id, t->base + ".mkv", t->frames.load(), t->dropped.load(), t->bytes.load(), t->skipped.load()});
  }
  return s;
}

void Recorder::enforce_retention() {
  std::lock_guard op(op_mu_);   // never while a recording is being started or finalized
  enforce_retention_locked();
}

void Recorder::enforce_retention_locked() {
  std::string current;
  double max_mb, reserve_mb;
  {
    std::lock_guard lk(mu_);
    current = active_ ? st_.id : "";
    max_mb = max_mb_;
    reserve_mb = reserve_mb_;
  }
  struct R {
    std::string name;
    int64_t mtime;
    int64_t size;
  };
  std::vector<R> recs;
  int64_t total = 0;
  for (const auto& n : fs::list_dir(dir_)) {
    std::string p = dir_ + "/" + n;
    if (!fs::is_dir(p)) continue;
    struct stat st;
    ::stat(p.c_str(), &st);
    int64_t sz = fs::tree_size(p);
    total += sz;
    if (n != current) recs.push_back({n, int64_t(st.st_mtime), sz});
  }
  std::sort(recs.begin(), recs.end(), [](const R& a, const R& b) { return a.mtime < b.mtime; });
  for (const auto& r : recs) {
    auto ds = fs::disk_space(dir_);
    bool over = double(total) / 1048576.0 > max_mb;
    bool low = double(ds.free_bytes) / 1048576.0 < reserve_mb;
    if (!over && !low) break;
    log::warn("retention: deleting recording {} ({} MB){}", r.name, r.size / 1048576,
              low ? " — free space below reserve" : "");
    fs::remove_tree(dir_ + "/" + r.name);
    total -= r.size;
  }
}

void Recorder::recover() {
  for (const auto& n : fs::list_dir(dir_)) {
    std::string d = dir_ + "/" + n;
    if (!fs::is_dir(d)) continue;
    fs::cleanup_temp_files(d);
    for (const auto& f : fs::list_dir(d)) {
      if (!f.ends_with(".json")) continue;
      auto text = fs::read_file(d + "/" + f, 1 << 20);
      if (!text) continue;
      try {
        auto j = nlohmann::json::parse(*text);
        if (j.value("complete", true) == false && !j.value("interrupted", false)) {
          j["interrupted"] = true;
          // Count frames actually indexed in the sidecar CSV (the MKV is playable up to the cut).
          auto csv = fs::read_file(d + "/" + j.value("index", std::string()), size_t(1) << 30);
          if (csv) {
            j["frames"] = std::max<long>(0, long(std::count(csv->begin(), csv->end(), '\n')) - 1);
          }
          fs::atomic_write(d + "/" + f, j.dump(2));
          log::warn("recording {}/{} was interrupted (crash or power loss); marked as interrupted", n, f);
        }
      } catch (...) {
      }
    }
  }
}

}  // namespace orion
