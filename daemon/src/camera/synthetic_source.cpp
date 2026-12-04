// synthetic:<scene>[?frames=N&noise=σ&transfer_ms=T&latency_ms=L&seed=S&pin=1]
// (pin=1: keep rendering the layout / mounting seen at open even after the config changes)
//
// Pre-renders a loop of frames of FRC tags at known poses (camera on a robot following a known
// path), then delivers them from a producer thread at a real frame rate with V4L2-like semantics:
// 4 driver buffers, newest-wins, frames dropped when the consumer holds every buffer.
//
// Timing emulation (exact, so time sync can be checked end to end): frame k has its true
// mid-exposure instant at t0 + k·period (CLOCK_MONOTONIC). Its "kernel" SOE stamp is
// t_mid + exposure/2 + latency, and it is handed over at stamp + transfer. Ground truth (t0,
// period, intrinsics, robot pose per loop index) is written to <data>/synthetic/<camera>.json.
#include <unistd.h>

#include <condition_variable>
#include <cstring>
#include <mutex>
#include <thread>

#include <turbojpeg.h>

#include "camera/source.h"
#include "camera/synthetic_scene.h"
#include "core/fs.h"
#include "core/log.h"
#include "core/threads.h"
#include "core/time.h"
#include "decode/yuv.h"

namespace orion {

namespace {

std::map<std::string, std::string> parse_query(const std::string& s) {
  std::map<std::string, std::string> out;
  size_t p = 0;
  while (p < s.size()) {
    size_t amp = s.find('&', p);
    std::string kv = s.substr(p, amp == std::string::npos ? std::string::npos : amp - p);
    size_t eq = kv.find('=');
    if (eq != std::string::npos) out[kv.substr(0, eq)] = kv.substr(eq + 1);
    if (amp == std::string::npos) break;
    p = amp + 1;
  }
  return out;
}

// Encode gray as a 4:2:0 colour JPEG (like a UVC camera) and strip its DHT segments: UVC
// MJPEG frames carry no Huffman tables, so this exercises the decoder's default-table path.
bool encode_uvc_jpeg(const uint8_t* gray, int w, int h, std::vector<uint8_t>& out) {
  tjhandle tj = tjInitCompress();
  if (!tj) return false;
  std::vector<uint8_t> uv(size_t((w + 1) / 2) * size_t((h + 1) / 2), 128);
  const unsigned char* planes[3] = {gray, uv.data(), uv.data()};
  int strides[3] = {w, (w + 1) / 2, (w + 1) / 2};
  unsigned char* buf = nullptr;
  unsigned long size = 0;
  int r = tjCompressFromYUVPlanes(tj, planes, w, strides, h, TJSAMP_420, &buf, &size, 92, TJFLAG_FASTDCT);
  if (r != 0) {
    tjDestroy(tj);
    return false;
  }
  out.clear();
  size_t i = 0;
  while (i < size) {
    if (i + 4 <= size && buf[i] == 0xFF && buf[i + 1] == 0xC4) {   // DHT: skip
      size_t len = size_t(buf[i + 2]) << 8 | buf[i + 3];
      i += 2 + len;
      continue;
    }
    if (i + 2 <= size && buf[i] == 0xFF && buf[i + 1] == 0xDA) {   // SOS: copy the rest verbatim
      out.insert(out.end(), buf + i, buf + size);
      break;
    }
    if (i + 4 <= size && buf[i] == 0xFF && buf[i + 1] != 0xD8 && buf[i + 1] != 0x00) {
      size_t len = size_t(buf[i + 2]) << 8 | buf[i + 3];
      out.insert(out.end(), buf + i, buf + i + 2 + len);
      i += 2 + len;
      continue;
    }
    out.push_back(buf[i++]);
  }
  tjFree(buf);
  tjDestroy(tj);
  return true;
}

class SyntheticSource final : public FrameSource {
 public:
  SyntheticSource(std::string spec, const SourceContext& ctx) : spec_(std::move(spec)), ctx_(ctx) {
    if (ctx.layout) layout_ = *ctx.layout;
    if (ctx.robot_to_camera) robot_to_camera_ = *ctx.robot_to_camera;
    auto q = spec_.find('?');
    params_.scene = spec_.substr(0, q);
    if (q != std::string::npos) query_ = parse_query(spec_.substr(q + 1));
  }
  ~SyntheticSource() override { close(); }

  std::string kind() const override { return "synthetic"; }

  bool open(const VideoMode& want, std::string& err) override {
    close();
    fmt_ = parse_pixel_format(want.format);
    if (fmt_ == PixelFormat::Unknown || fmt_ == PixelFormat::NV12) fmt_ = PixelFormat::GREY;
    mode_ = want;
    mode_.format = pixel_format_name(fmt_);
    if (want.width < 64 || want.height < 64 || want.width > 4096 || want.height > 4096 || want.width % 2) {
      err = "synthetic: unsupported size";
      return false;
    }
    auto qd = [&](const char* k, double def) {
      auto it = query_.find(k);
      if (it == query_.end()) return def;
      try {
        return std::stod(it->second);
      } catch (...) {
        return def;
      }
    };
    params_.width = want.width;
    params_.height = want.height;
    params_.frames = int(std::clamp(qd("frames", 120), 2.0, 600.0));
    params_.noise_sigma = std::clamp(qd("noise", 2.0), 0.0, 20.0);
    params_.seed = uint32_t(qd("seed", 1));
    transfer_us_ = std::clamp(qd("transfer_ms", 15.5), 0.0, 100.0) * 1000.0;
    latency_us_ = std::clamp(qd("latency_ms", 0.7), 0.0, 100.0) * 1000.0;
    period_us_ = 1e6 / std::clamp(want.fps, 1.0, 240.0);
    model_ = synthetic_camera_model(want.width, want.height);
    if (!render(err)) return false;
    write_truth();
    stop_ = false;
    open_ = true;
    for (auto& s : slots_) s.state = Slot::Free;
    const size_t raw_bytes = size_t(want.width) * size_t(want.height) * (fmt_ == PixelFormat::GREY ? 1 : 2) + 64;
    if (fmt_ == PixelFormat::YUYV || fmt_ == PixelFormat::UYVY)
      for (auto& s : slots_) s.raw.assign(raw_bytes, 0);
    producer_ = std::thread([this] { produce(); });
    log::info("synthetic {}: {}x{} {} @ {} fps, {} frames loop, {} tags in layout", ctx_.camera_id, mode_.width,
              mode_.height, mode_.format, mode_.fps, params_.frames, layout_.tags.size());
    return true;
  }

  void close() override {
    {
      std::lock_guard lk(mu_);
      stop_ = true;
    }
    cv_.notify_all();
    if (producer_.joinable()) producer_.join();
    // Wait for zero-copy frames still held downstream (pipeline releases before closing).
    for (int i = 0; i < 200; ++i) {
      bool held = false;
      {
        std::lock_guard lk(mu_);
        for (auto& s : slots_) held |= s.state == Slot::Held;
      }
      if (!held) break;
      usleep(10000);
    }
    open_ = false;
  }

  bool is_open() const override { return open_; }
  VideoMode mode() const override { return mode_; }

  std::vector<VideoMode> modes() override {
    std::vector<VideoMode> out;
    for (const char* f : {"MJPG", "YUYV", "GREY", "UYVY"}) {
      out.push_back({1600, 1200, 60, f});
      out.push_back({1600, 1304, 60, f});
      out.push_back({1280, 720, 60, f});
      out.push_back({800, 600, 60, f});
    }
    return out;
  }

  std::vector<ControlInfo> controls() override {
    std::lock_guard lk(mu_);
    ControlInfo e;
    e.id = "exposure_time_absolute";
    e.name = "Exposure Time, Absolute";
    e.type = "int";
    e.min = 100;
    e.max = 20000;
    e.step = 100;
    e.def = 2000;
    e.value = exposure_us_;
    e.unit = "us";
    ControlInfo g;
    g.id = "gain";
    g.name = "Gain";
    g.type = "int";
    g.min = 0;
    g.max = 100;
    g.step = 1;
    g.def = 10;
    g.value = gain_;
    return {e, g};
  }

  bool set_control(const std::string& id, double v, std::string& err) override {
    std::lock_guard lk(mu_);
    if (id == "exposure_time_absolute") {
      if (v < 100 || v > 20000) {
        err = "exposure_time_absolute out of range [100, 20000] us";
        return false;
      }
      exposure_us_ = int(v);
      return true;
    }
    if (id == "gain") {
      if (v < 0 || v > 100) {
        err = "gain out of range";
        return false;
      }
      gain_ = int(v);
      return true;
    }
    err = "unknown control " + id;
    return false;
  }

  DeviceInfo device() override { return {"Orion synthetic camera (" + params_.scene + ")", "synthetic:" + spec_, "synthetic", ""}; }

  GrabStatus grab(SourceFrame& f, int timeout_ms, std::string& err) override {
    std::unique_lock lk(mu_);
    auto ready = [&] {
      for (auto& s : slots_)
        if (s.state == Slot::Ready) return true;
      return stop_;
    };
    if (!cv_.wait_for(lk, std::chrono::milliseconds(timeout_ms), ready)) return GrabStatus::Timeout;
    if (stop_) {
      err = "closed";
      return GrabStatus::Error;
    }
    int newest = -1;
    for (int i = 0; i < kSlots; ++i)
      if (slots_[i].state == Slot::Ready && (newest < 0 || slots_[i].seq > slots_[newest].seq)) newest = i;
    for (int i = 0; i < kSlots; ++i)
      if (i != newest && slots_[i].state == Slot::Ready) {
        slots_[i].state = Slot::Free;
        ++skipped_;
      }
    Slot& s = slots_[newest];
    s.state = Slot::Held;
    f = SourceFrame{};
    f.data = s.data;
    f.bytes = s.bytes;
    f.readable = s.readable;
    f.format = fmt_;
    f.width = mode_.width;
    f.height = mode_.height;
    f.stride = fmt_ == PixelFormat::MJPG ? 0 : (fmt_ == PixelFormat::GREY ? mode_.width : mode_.width * 2);
    f.t_stamp_us = s.stamp;
    f.t_dequeue_us = mono_us();
    f.ts_source = TsSource::KernelSOE;
    f.seq = s.seq;
    f.exposure_us = s.exposure;
    f.index = newest;
    f.zc_release = &SyntheticSource::zc_release_fn;
    f.zc_ctx = this;
    return GrabStatus::Ok;
  }

  void release(SourceFrame& f) override {
    if (f.index < 0 || f.zc_taken) return;
    std::lock_guard lk(mu_);
    slots_[f.index].state = Slot::Free;
    f.index = -1;
  }

  uint64_t skipped() const override { return skipped_.load(); }
  double transfer_time_us() const override { return transfer_us_; }
  bool ground_truth_intrinsics(std::vector<double>& K, std::vector<double>& d) const override {
    K = {model_.fx, 0, model_.cx, 0, model_.fy, model_.cy, 0, 0, 1};
    d.assign(model_.d.begin(), model_.d.begin() + 5);
    return true;
  }

 private:
  static constexpr int kSlots = 4;
  struct Slot {
    enum State { Free, Ready, Held } state = Free;
    const uint8_t* data = nullptr;
    size_t bytes = 0, readable = 0;
    uint32_t seq = 0;
    int64_t stamp = 0;
    int32_t exposure = 0;
    std::vector<uint8_t> raw;
  };

  static void zc_release_fn(void* ctx, int idx) {
    auto* self = static_cast<SyntheticSource*>(ctx);
    std::lock_guard lk(self->mu_);
    self->slots_[idx].state = Slot::Free;
  }

  bool render(std::string& err) {
    const int n = params_.frames;
    frames_.assign(size_t(n), {});
    jpegs_.assign(fmt_ == PixelFormat::MJPG ? size_t(n) : 0, {});
    const auto bg = make_scene_background(params_);
    const int64_t t0 = mono_us();
    const int threads = std::max(1, std::min(8, int(std::thread::hardware_concurrency()) / 2));
    std::vector<std::thread> pool;
    std::atomic<int> next{0};
    std::atomic<bool> ok{true};
    for (int t = 0; t < threads; ++t)
      pool.emplace_back([&] {
        set_background_priority(5);
        for (int k = next++; k < n; k = next++) {
          Pose3 robot = synthetic_robot_pose(params_, k);
          Pose3 cam = robot * robot_to_camera_;
          render_scene(params_, model_, layout_, cam, k, frames_[size_t(k)], bg);
          if (fmt_ == PixelFormat::MJPG) {
            if (!encode_uvc_jpeg(frames_[size_t(k)].data(), params_.width, params_.height, jpegs_[size_t(k)])) ok = false;
            jpegs_[size_t(k)].resize(jpegs_[size_t(k)].size() + 64);   // readable padding
            jpegs_[size_t(k)].resize(jpegs_[size_t(k)].size() - 64);
            std::vector<uint8_t>().swap(frames_[size_t(k)]);          // keep only the JPEG
          }
        }
      });
    for (auto& t : pool) t.join();
    if (!ok) {
      err = "synthetic: JPEG encode failed";
      return false;
    }
    log::info("synthetic {}: rendered {} frames in {} ms", ctx_.camera_id, n, (mono_us() - t0) / 1000);
    return true;
  }

  void write_truth() {
    nlohmann::json poses = nlohmann::json::array();
    for (int k = 0; k < params_.frames; ++k) {
      Pose3 r = synthetic_robot_pose(params_, k);
      Quat q = quat_from_rot(r.R);
      poses.push_back({r.t.x, r.t.y, r.t.z, q.w, q.x, q.y, q.z});
    }
    Quat rq = quat_from_rot(robot_to_camera_.R);
    t0_ = mono_us() + 100000;
    nlohmann::json j = {
        {"camera", ctx_.camera_id},
        {"scene", params_.scene},
        {"frames", params_.frames},
        {"width", params_.width},
        {"height", params_.height},
        {"format", mode_.format},
        {"t0MonoUs", t0_},
        {"periodUs", period_us_},
        {"sensorLatencyUs", latency_us_},
        {"transferUs", transfer_us_},
        {"cameraMatrix", {model_.fx, 0, model_.cx, 0, model_.fy, model_.cy, 0, 0, 1}},
        {"distCoeffs", {model_.d[0], model_.d[1], model_.d[2], model_.d[3], model_.d[4]}},
        {"robotToCamera", {robot_to_camera_.t.x, robot_to_camera_.t.y, robot_to_camera_.t.z, rq.w, rq.x, rq.y, rq.z}},
        {"robotPoses", poses},
        {"note", "frame seq k: true mid-exposure = t0MonoUs + k*periodUs (CLOCK_MONOTONIC); pose = robotPoses[k % frames]"},
    };
    if (!ctx_.data_dir.empty()) {
      std::string dir = ctx_.data_dir + "/synthetic";
      fs::mkdirs(dir);
      fs::atomic_write(dir + "/" + ctx_.camera_id + ".json", j.dump(1));
    }
  }

  void produce() {
    set_thread_name("hy-synth");
    pin_current_thread(background_cpus(available_cpus()));
    for (uint32_t k = 0;; ++k) {
      int exposure;
      {
        std::lock_guard lk(mu_);
        if (stop_) return;
        exposure = exposure_us_;
      }
      const double t_mid = double(t0_) + double(k) * period_us_;
      const int64_t stamp = int64_t(t_mid + exposure / 2.0 + latency_us_ + 0.5);
      const int64_t deliver = int64_t(double(stamp) + transfer_us_);
      const size_t li = size_t(k % uint32_t(params_.frames));
      // Find a free driver buffer; none free => the frame is lost (counted), like V4L2.
      int slot = -1;
      {
        std::lock_guard lk(mu_);
        for (int i = 0; i < kSlots; ++i)
          if (slots_[i].state == Slot::Free) {
            slot = i;
            break;
          }
      }
      if (slot >= 0) {
        Slot& s = slots_[slot];
        if (fmt_ == PixelFormat::MJPG) {
          s.data = jpegs_[li].data();
          s.bytes = jpegs_[li].size();
          s.readable = jpegs_[li].capacity();
        } else if (fmt_ == PixelFormat::GREY) {
          s.data = frames_[li].data();
          s.bytes = size_t(mode_.width) * size_t(mode_.height);
          s.readable = frames_[li].size();
        } else {
          gray_to_yuyv(frames_[li].data(), mode_.width, s.raw.data(), mode_.width * 2, mode_.width, mode_.height);
          if (fmt_ == PixelFormat::UYVY)
            for (size_t i = 0; i + 1 < s.raw.size() - 64; i += 2) std::swap(s.raw[i], s.raw[i + 1]);
          s.data = s.raw.data();
          s.bytes = size_t(mode_.width) * size_t(mode_.height) * 2;
          s.readable = s.raw.size();
        }
      }
      // Sleep until the emulated hand-over instant, in small steps so close() is prompt.
      while (mono_us() < deliver) {
        {
          std::lock_guard lk(mu_);
          if (stop_) return;
        }
        int64_t left = deliver - mono_us();
        if (left > 20000) usleep(20000);
        else if (left > 0) sleep_until_mono_us(deliver);
      }
      if (slot < 0) {
        ++skipped_;
        continue;
      }
      {
        std::lock_guard lk(mu_);
        Slot& s = slots_[slot];
        if (s.state != Slot::Free) continue;   // (cannot happen: only producer marks Ready)
        s.seq = k;
        s.stamp = stamp;
        s.exposure = exposure;
        s.state = Slot::Ready;
      }
      cv_.notify_all();
    }
  }

  std::string spec_;
  SourceContext ctx_;
  FieldLayout layout_;
  Pose3 robot_to_camera_;
  std::map<std::string, std::string> query_;
  SceneParams params_;
  CameraModel model_;
  VideoMode mode_;
  PixelFormat fmt_ = PixelFormat::GREY;
  double transfer_us_ = 15500, latency_us_ = 700, period_us_ = 1e6 / 60;
  int64_t t0_ = 0;
  std::vector<std::vector<uint8_t>> frames_, jpegs_;
  std::mutex mu_;
  std::condition_variable cv_;
  Slot slots_[kSlots];
  bool stop_ = true;
  std::atomic<bool> open_{false};
  std::thread producer_;
  std::atomic<uint64_t> skipped_{0};
  int exposure_us_ = 2000, gain_ = 10;
};

}  // namespace

std::unique_ptr<FrameSource> make_synthetic_source(const std::string& scene, const SourceContext& ctx, std::string& err) {
  std::string name = scene.substr(0, scene.find('?'));
  if (name != "field" && name != "static" && name != "far" && name != "empty" && name != "sweep" && name != "clutter") {
    err = "synthetic: unknown scene '" + name + "' (field, static, far, empty, sweep, clutter)";
    return nullptr;
  }
  return std::make_unique<SyntheticSource>(scene, ctx);
}

}  // namespace orion
