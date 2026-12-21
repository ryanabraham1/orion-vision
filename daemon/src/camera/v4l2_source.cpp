// V4L2 mmap streaming source. Untested against real hardware on the development machine (no
// cameras); written against linux/videodev2.h with the policy in v4l2_logic (unit tested).
#include <linux/videodev2.h>
#include <unistd.h>

#include <algorithm>
#include <atomic>
#include <climits>
#include <cmath>
#include <cstdlib>
#include <mutex>

#include "camera/quirks.h"
#include "camera/v4l2_device.h"
#include "camera/v4l2_logic.h"
#include "core/log.h"
#include "core/time.h"

namespace orion {

namespace {

class V4l2Source final : public FrameSource {
 public:
  explicit V4l2Source(std::string path) : path_(std::move(path)) {}
  ~V4l2Source() override { close(); }

  std::string kind() const override { return "v4l2"; }

  bool open(const VideoMode& want, std::string& err) override {
    std::lock_guard lk(mu_);
    close_locked();
    if (!dev_.open(path_, err)) return false;
    if (!dev_.query_caps(card_, driver_, bus_, err)) {
      dev_.close();
      return false;
    }
    usb_id_ = v4l2::usb_id_of(path_);
    auto formats = enum_formats_locked(dev_);
    formats_ = formats;
    v4l2::FormatCandidate chosen{};
    double fps = want.fps;
    if (!v4l2::choose_format(formats, want, chosen, fps)) {
      err = "no supported pixel format (need MJPG, YUYV, UYVY, GREY or NV12)";
      dev_.close();
      return false;
    }
    v4l2_pix_format got{};
    if (!dev_.set_format(chosen.fourcc, chosen.width, chosen.height, got, err)) {
      dev_.close();
      return false;
    }
    fmt_ = got;
    format_ = v4l2::pixel_format_from_fourcc(got.pixelformat);
    if (format_ == PixelFormat::Unknown) {
      err = "driver chose unsupported format " + v4l2::fourcc_to_string(got.pixelformat);
      dev_.close();
      return false;
    }
    std::string e2;
    if (!dev_.set_fps(fps, e2)) log::warn("{}: {}", path_, e2);
    double real = dev_.get_fps();
    if (real > 0 && std::fabs(real - fps) > 0.5) {
      // Some cameras ignore the first S_PARM after open (PhotonVision #980): try once more.
      dev_.set_fps(fps, e2);
      real = dev_.get_fps();
      if (std::fabs(real - fps) > 0.5) log::warn("{}: requested {} fps, driver reports {}", path_, fps, real);
    }
    mode_.width = int(got.width);
    mode_.height = int(got.height);
    mode_.fps = real > 0 ? real : fps;
    mode_.format = format_ == PixelFormat::MJPG ? "MJPG" : v4l2::fourcc_to_string(got.pixelformat);
    if (!dev_.request_buffers(4, bufs_, err)) {
      dev_.close();
      return false;
    }
    for (int i = 0; i < int(bufs_.size()); ++i)
      if (!dev_.queue(i, err)) {
        dev_.free_buffers(bufs_);
        dev_.close();
        return false;
      }
    queued_ = int(bufs_.size());
    if (!dev_.stream_on(err)) {
      dev_.free_buffers(bufs_);
      dev_.close();
      return false;
    }
    controls_ = dev_.query_controls(driver_);
    refresh_exposure_locked();
    prev_stamp_ = 0;
    open_ = true;
    log::info("{}: streaming {}x{} {} @ {:.1f} fps ({}, {})", path_, mode_.width, mode_.height, mode_.format,
              mode_.fps, card_, driver_);
    return true;
  }

  void close() override {
    std::lock_guard lk(mu_);
    close_locked();
  }

  bool is_open() const override { return open_; }
  VideoMode mode() const override { return mode_; }

  std::vector<VideoMode> modes() override {
    std::lock_guard lk(mu_);
    if (!dev_.is_open()) {
      v4l2::Device d;
      std::string err;
      if (d.open(path_, err)) formats_ = enum_formats_locked(d);
    }
    std::vector<VideoMode> out;
    for (const auto& f : formats_) {
      if (v4l2::pixel_format_from_fourcc(f.fourcc) == PixelFormat::Unknown) continue;
      std::string fmt = v4l2::pixel_format_from_fourcc(f.fourcc) == PixelFormat::MJPG ? "MJPG" : v4l2::fourcc_to_string(f.fourcc);
      if (f.fps.empty()) out.push_back({f.width, f.height, 30, fmt});
      for (double r : f.fps) out.push_back({f.width, f.height, r, fmt});
    }
    return out;
  }

  std::vector<ControlInfo> controls() override {
    std::lock_guard lk(mu_);
    if (dev_.is_open()) controls_ = dev_.query_controls(driver_);
    return controls_;
  }

  bool set_control(const std::string& id, double value, std::string& err) override {
    std::lock_guard lk(mu_);
    if (!dev_.is_open()) {
      err = "camera not open";
      return false;
    }
    for (auto& c : controls_) {
      if (c.id != id) continue;
      int64_t raw = std::llround(value / c.scale);
      if (!dev_.set_control(c.v4l2_id, raw, err)) return false;
      int64_t back = 0;
      if (dev_.get_control(c.v4l2_id, back) && back != raw) {
        err = "control " + id + " read back " + std::to_string(double(back) * c.scale) + " after setting " +
              std::to_string(value);
        return false;
      }
      c.value = double(raw) * c.scale;
      if (id == "exposure_time_absolute" || id == "auto_exposure") refresh_exposure_locked();
      return true;
    }
    err = "unknown control " + id;
    return false;
  }

  DeviceInfo device() override {
    std::lock_guard lk(mu_);
    if (card_.empty()) {
      v4l2::Device d;
      std::string err;
      if (d.open(path_, err)) d.query_caps(card_, driver_, bus_, err);
    }
    if (usb_id_.empty()) usb_id_ = v4l2::usb_id_of(path_);
    return {card_, path_, driver_, bus_, usb_id_};
  }

  GrabStatus grab(SourceFrame& f, int timeout_ms, std::string& err) override {
    if (!open_) {
      err = "not open";
      return GrabStatus::Error;
    }
    int r = dev_.wait(timeout_ms);
    if (r == 0) return GrabStatus::Timeout;
    if (r < 0) {
      if (::access(path_.c_str(), F_OK) != 0) {
        err = "device disappeared";
        return GrabStatus::Disconnected;
      }
      if (queued_.load() == 0) return GrabStatus::Timeout;   // all buffers held downstream
      err = "poll error";
      return GrabStatus::Disconnected;
    }
    // Drain: keep only the newest buffer, requeue older ones.
    v4l2_buffer newest{};
    bool have = false;
    for (;;) {
      v4l2_buffer b;
      int en = 0;
      int d = dev_.dequeue(b, err, en);
      if (d == 0) break;
      if (d < 0) {
        if (en == ENODEV || en == EIO || ::access(path_.c_str(), F_OK) != 0) return GrabStatus::Disconnected;
        return have ? GrabStatus::Ok : GrabStatus::Error;
      }
      queued_.fetch_sub(1);
      if (have) {
        requeue(int(newest.index));
        ++skipped_;
      }
      newest = b;
      have = true;
    }
    if (!have) return GrabStatus::Timeout;
    const int64_t now = mono_us();
    if ((newest.flags & V4L2_BUF_FLAG_ERROR) || newest.bytesused == 0) {
      requeue(int(newest.index));
      err = newest.bytesused == 0 ? "zero-length frame" : "driver flagged frame error";
      return GrabStatus::Error;
    }
    const auto& mb = bufs_[newest.index];
    f = SourceFrame{};
    f.data = static_cast<const uint8_t*>(mb.start);
    f.bytes = newest.bytesused;
    f.readable = mb.length;
    f.format = format_;
    f.width = mode_.width;
    f.height = mode_.height;
    f.stride = format_ == PixelFormat::MJPG ? 0 : int(fmt_.bytesperline);
    f.seq = newest.sequence;
    f.t_dequeue_us = now;
    const int64_t stamp = int64_t(newest.timestamp.tv_sec) * 1000000 + newest.timestamp.tv_usec;
    const bool monotonic = (newest.flags & V4L2_BUF_FLAG_TIMESTAMP_MASK) == V4L2_BUF_FLAG_TIMESTAMP_MONOTONIC;
    if (monotonic && v4l2::stamp_usable(stamp, prev_stamp_, now)) {
      f.t_stamp_us = stamp;
      f.ts_source = (newest.flags & V4L2_BUF_FLAG_TSTAMP_SRC_MASK) == V4L2_BUF_FLAG_TSTAMP_SRC_EOF ? TsSource::KernelEOF
                                                                                                    : TsSource::KernelSOE;
      prev_stamp_ = stamp;
    } else {
      f.t_stamp_us = 0;
      f.ts_source = TsSource::Dequeue;
    }
    if ((++frames_ % 30) == 0 && auto_exposure_) {
      std::lock_guard lk(mu_);
      refresh_exposure_locked();
    }
    f.exposure_us = exposure_us_.load();
    f.zc_release = &V4l2Source::zc_release_fn;
    f.zc_ctx = this;
    f.index = int(newest.index) | (generation_.load() << 16);
    return GrabStatus::Ok;
  }

  void release(SourceFrame& f) override {
    if (f.index >= 0) {
      if (f.zc_taken) outstanding_.fetch_add(1);   // pipeline returns it via zc_release
      else requeue(f.index & 0xffff);
    }
    f.index = -1;
  }

  uint64_t skipped() const override { return skipped_.load(); }
  double transfer_time_us() const override { return 0; }

 private:
  // Zero-copy buffers carry (generation << 16 | index) so a buffer released after a reopen is
  // never queued into the new session.
  static void zc_release_fn(void* ctx, int tagged) {
    auto* self = static_cast<V4l2Source*>(ctx);
    if ((tagged >> 16) == self->generation_.load()) self->requeue(tagged & 0xffff);
    self->outstanding_.fetch_sub(1);
  }

  void requeue(int index) {
    std::string err;
    if (dev_.is_open() && open_ && dev_.queue(index, err)) queued_.fetch_add(1);
  }

  std::vector<v4l2::FormatCandidate> enum_formats_locked(v4l2::Device& d) {
    auto formats = d.enum_formats();
    if (const auto* q = v4l2::find_quirk(usb_id_, card_)) v4l2::apply_quirk(*q, formats);
    return formats;
  }

  void refresh_exposure_locked() {
    auto_exposure_ = false;
    for (const auto& c : controls_) {
      if (c.id == "auto_exposure") {
        int64_t v;
        // V4L2_EXPOSURE_MANUAL = 1; anything else is some automatic mode.
        if (dev_.get_control(c.v4l2_id, v)) auto_exposure_ = v != V4L2_EXPOSURE_MANUAL;
      }
    }
    for (const auto& c : controls_) {
      if (c.id == "exposure_time_absolute") {
        int64_t v;
        if (dev_.get_control(c.v4l2_id, v)) {
          double us = double(v) * c.scale;
          // In an automatic mode many UVC cameras flag exposure_time_absolute inactive and leave
          // it at a stale manual value (the SPCA2630 reports 50000 us while streaming 60 fps).
          // A frame's exposure can never exceed its frame period, so clamp: otherwise the
          // capture time is shifted by half the stale value (25 ms early on that camera).
          if (auto_exposure_ && mode_.fps > 0) us = std::min(us, 1e6 / mode_.fps);
          exposure_us_.store(int32_t(us));
        }
      }
    }
  }

  void close_locked() {
    if (!dev_.is_open()) {
      open_ = false;
      return;
    }
    open_ = false;
    // Wait for zero-copy buffers still held downstream before unmapping (the pipeline drops its
    // references before closing; this guards against a slow consumer). Never unmap under a reader.
    for (int i = 0; i < 200 && outstanding_.load() > 0; ++i) usleep(10000);
    dev_.stream_off();
    if (outstanding_.load() > 0) {
      log::error("{}: {} zero-copy buffers still held at close; leaking the mapping", path_, outstanding_.load());
      bufs_.clear();
    } else {
      dev_.free_buffers(bufs_);
    }
    generation_.fetch_add(1);
    dev_.close();
    queued_ = 0;
  }

  std::string path_;
  std::recursive_mutex mu_;
  v4l2::Device dev_;
  std::vector<v4l2::MappedBuffer> bufs_;
  std::vector<v4l2::FormatCandidate> formats_;
  std::vector<ControlInfo> controls_;
  v4l2_pix_format fmt_{};
  PixelFormat format_ = PixelFormat::Unknown;
  VideoMode mode_;
  std::string card_, driver_, bus_, usb_id_;
  std::atomic<bool> open_{false};
  std::atomic<int> queued_{0};
  std::atomic<int> outstanding_{0};
  std::atomic<int> generation_{1};
  std::atomic<uint64_t> skipped_{0};
  std::atomic<int32_t> exposure_us_{0};
  bool auto_exposure_ = false;
  int64_t prev_stamp_ = 0;
  uint64_t frames_ = 0;
};

}  // namespace

std::unique_ptr<FrameSource> make_v4l2_source(const std::string& path) { return std::make_unique<V4l2Source>(path); }

}  // namespace orion
