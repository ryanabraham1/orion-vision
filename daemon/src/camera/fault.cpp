#include "camera/fault.h"

#include <unistd.h>

#include <cstring>
#include <vector>

#include "core/time.h"

namespace orion {

FaultRegistry& FaultRegistry::instance() {
  static FaultRegistry r;
  return r;
}

std::shared_ptr<FaultState> FaultRegistry::get(const std::string& id) {
  std::lock_guard lk(mu_);
  auto& p = states_[id];
  if (!p) p = std::make_shared<FaultState>();
  return p;
}

void FaultRegistry::clear_all() {
  std::lock_guard lk(mu_);
  for (auto& [k, s] : states_) {
    s->unplugged = false;
    s->stall_until_us = 0;
    s->fps_divisor = 1;
    s->corrupt_mode = 0;
    s->corrupt_every = 1;
    s->corrupt_remaining = -1;
    s->ts_mode = 0;
    s->fail_open = false;
    s->fail_controls = false;
    s->uvc_controls = false;
    s->extra_delay_us = 0;
    std::lock_guard lk2(s->mu);
    s->device_name.clear();
    s->usb_path.clear();
    s->usb_id.clear();
    s->control_writes.clear();
  }
}

void FaultRegistry::apply(const std::string& id, const nlohmann::json& j) {
  if (!j.is_object()) throw ConfigError("fault body must be an object");
  auto s = get(id);
  auto num = [&](const char* k, double lo, double hi) -> std::optional<double> {
    if (!j.contains(k)) return std::nullopt;
    if (!j[k].is_number()) throw ConfigError(std::string(k) + " must be a number");
    double v = j[k].get<double>();
    if (v < lo || v > hi) throw ConfigError(std::string(k) + " out of range");
    return v;
  };
  auto boolean = [&](const char* k) -> std::optional<bool> {
    if (!j.contains(k)) return std::nullopt;
    if (!j[k].is_boolean()) throw ConfigError(std::string(k) + " must be a boolean");
    return j[k].get<bool>();
  };
  if (auto v = boolean("unplugged")) s->unplugged = *v;
  if (auto v = num("stallMs", 0, 600000)) s->stall_until_us = mono_us() + int64_t(*v * 1000);
  if (auto v = num("fpsDivisor", 1, 1000)) s->fps_divisor = int(*v);
  if (j.contains("corrupt")) {
    if (!j["corrupt"].is_string()) throw ConfigError("corrupt must be a string");
    std::string m = j["corrupt"];
    int mode = m == "none" ? 0 : m == "corrupt" ? 1 : m == "truncate" ? 2 : m == "zero" ? 3 : m == "wrongsize" ? 4 : -1;
    if (mode < 0) throw ConfigError("corrupt must be none|corrupt|truncate|zero|wrongsize");
    s->corrupt_mode = mode;
  }
  if (auto v = num("corruptEvery", 1, 1000000)) s->corrupt_every = int(*v);
  if (auto v = num("corruptCount", -1, 1e9)) s->corrupt_remaining = int(*v);
  if (j.contains("timestamps")) {
    if (!j["timestamps"].is_string()) throw ConfigError("timestamps must be a string");
    std::string m = j["timestamps"];
    int mode = m == "none" ? 0 : m == "zero" ? 1 : m == "backwards" ? 2 : m == "jump" ? 3 : -1;
    if (mode < 0) throw ConfigError("timestamps must be none|zero|backwards|jump");
    s->ts_mode = mode;
  }
  if (auto v = num("timestampJumpUs", -1e9, 1e9)) s->ts_jump_us = int64_t(*v);
  if (auto v = boolean("failOpen")) s->fail_open = *v;
  if (auto v = boolean("failControls")) s->fail_controls = *v;
  if (auto v = boolean("uvcControls")) {
    s->uvc_controls = *v;
    std::lock_guard lk(s->mu);
    s->control_writes.clear();
  }
  if (auto v = num("extraDelayMs", 0, 10000)) s->extra_delay_us = int64_t(*v * 1000);
  if (j.contains("identity")) {
    const auto& idj = j["identity"];
    if (!idj.is_object()) throw ConfigError("identity must be an object");
    std::lock_guard lk(s->mu);
    if (idj.contains("name") && idj["name"].is_string()) s->device_name = idj["name"];
    if (idj.contains("usbPath") && idj["usbPath"].is_string()) s->usb_path = idj["usbPath"];
    if (idj.contains("usbId") && idj["usbId"].is_string()) s->usb_id = idj["usbId"];
  }
}

nlohmann::json FaultRegistry::describe(const std::string& id) {
  auto s = get(id);
  std::lock_guard lk(s->mu);
  return {{"unplugged", s->unplugged.load()},
          {"stallRemainingMs", std::max<int64_t>(0, (s->stall_until_us.load() - mono_us()) / 1000)},
          {"fpsDivisor", s->fps_divisor.load()},
          {"corruptMode", s->corrupt_mode.load()},
          {"timestampMode", s->ts_mode.load()},
          {"failOpen", s->fail_open.load()},
          {"failControls", s->fail_controls.load()},
          {"controlWrites", s->control_writes},
          {"identity", {{"name", s->device_name}, {"usbPath", s->usb_path}, {"usbId", s->usb_id}}}};
}

namespace {

class FaultSource final : public FrameSource {
 public:
  FaultSource(std::unique_ptr<FrameSource> inner, std::shared_ptr<FaultState> st)
      : in_(std::move(inner)), st_(std::move(st)) {}

  std::string kind() const override { return in_->kind(); }
  bool open(const VideoMode& want, std::string& err) override {
    if (st_->unplugged) {
      err = "device not present (fault: unplugged)";
      return false;
    }
    if (st_->fail_open) {
      err = "VIDIOC_S_FMT: mode not supported (fault)";
      return false;
    }
    return in_->open(want, err);
  }
  void close() override { in_->close(); }
  bool is_open() const override { return in_->is_open(); }
  VideoMode mode() const override { return in_->mode(); }
  std::vector<VideoMode> modes() override { return in_->modes(); }
  std::vector<ControlInfo> controls() override {
    auto out = in_->controls();
    if (!st_->uvc_controls) return out;
    auto add = [&](const char* id, const char* type, double max, double value) {
      ControlInfo c;
      c.id = c.name = id;
      c.type = type;
      c.max = max;
      c.value = value;
      out.push_back(c);
    };
    add("auto_exposure", "menu", 3, auto_exposure_);
    out.back().menu = {{1, "Manual Mode"}, {3, "Aperture Priority Mode"}};
    add("exposure_dynamic_framerate", "bool", 1, dynamic_fps_);
    add("focus_automatic_continuous", "bool", 1, autofocus_);
    add("focus_absolute", "int", 250, focus_);
    for (auto& c : out)
      if (c.id == "exposure_time_absolute") c.inactive = auto_exposure_ != 1;
    return out;
  }
  bool set_control(const std::string& id, double v, std::string& err) override {
    if (st_->fail_controls) {
      err = "VIDIOC_S_CTRL: Input/output error (fault)";
      return false;
    }
    if (!st_->uvc_controls) return in_->set_control(id, v, err);
    {
      std::lock_guard lk(st_->mu);
      if (st_->control_writes.size() < 1000) st_->control_writes.push_back(id + "=" + std::to_string(int64_t(v)));
    }
    if (id == "exposure_time_absolute" && auto_exposure_ != 1) {
      err = "VIDIOC_S_CTRL: Permission denied";
      return false;
    }
    for (auto [name, value] : {std::pair{"auto_exposure", &auto_exposure_}, {"exposure_dynamic_framerate", &dynamic_fps_},
                               {"focus_automatic_continuous", &autofocus_}, {"focus_absolute", &focus_}})
      if (id == name) {
        *value = v;
        return true;
      }
    return in_->set_control(id, v, err);
  }
  DeviceInfo device() override {
    DeviceInfo d = in_->device();
    std::lock_guard lk(st_->mu);
    if (!st_->device_name.empty()) d.name = st_->device_name;
    if (!st_->usb_path.empty()) d.usb_path = st_->usb_path;
    if (!st_->usb_id.empty()) d.usb_id = st_->usb_id;
    return d;
  }
  uint64_t skipped() const override { return in_->skipped() + skipped_; }
  double transfer_time_us() const override { return in_->transfer_time_us(); }
  bool ground_truth_intrinsics(std::vector<double>& K, std::vector<double>& d) const override {
    return in_->ground_truth_intrinsics(K, d);
  }

  GrabStatus grab(SourceFrame& f, int timeout_ms, std::string& err) override {
    if (st_->unplugged) {
      err = "device disappeared (fault)";
      return GrabStatus::Disconnected;
    }
    if (mono_us() < st_->stall_until_us.load()) {
      // Swallow frames while stalled.
      SourceFrame tmp;
      GrabStatus g = in_->grab(tmp, timeout_ms, err);
      if (g == GrabStatus::Ok) in_->release(tmp);
      return g == GrabStatus::Ok ? GrabStatus::Timeout : g;
    }
    GrabStatus g = in_->grab(f, timeout_ms, err);
    if (g != GrabStatus::Ok) return g;
    if (int div = st_->fps_divisor.load(); div > 1 && (++count_ % uint64_t(div)) != 0) {
      in_->release(f);
      ++skipped_;
      return GrabStatus::Timeout;
    }
    if (int64_t d = st_->extra_delay_us.load(); d > 0) {
      usleep(useconds_t(d));
      f.t_dequeue_us = mono_us();
    }
    switch (st_->ts_mode.load()) {
      case 1: f.t_stamp_us = 0; break;
      case 2: f.t_stamp_us = (last_stamp_ ? last_stamp_ : f.t_stamp_us) - 20000; break;
      case 3: f.t_stamp_us += st_->ts_jump_us.load(); break;
      default: break;
    }
    // Zero / backwards / jumping stamps are passed through still claiming to be kernel stamps,
    // so the pipeline's own sanity check (stamp_usable) must catch them.
    if (f.t_stamp_us) last_stamp_ = f.t_stamp_us;
    int mode = st_->corrupt_mode.load();
    if (mode != 0) {
      int every = std::max(1, st_->corrupt_every.load());
      int rem = st_->corrupt_remaining.load();
      if (rem != 0 && (++corrupt_counter_ % uint64_t(every)) == 0) {
        if (rem > 0) st_->corrupt_remaining.fetch_sub(1);
        corrupt(f, mode);
      }
    }
    return g;
  }

  void release(SourceFrame& f) override {
    if (f.data == buf_.data()) {
      // Our copy: give the original back.
      SourceFrame orig = held_;
      in_->release(orig);
      f.index = -1;
      return;
    }
    in_->release(f);
  }

 private:
  void corrupt(SourceFrame& f, int mode) {
    buf_.assign(f.data, f.data + f.bytes);
    buf_.resize(f.bytes + 64, 0);
    held_ = f;
    held_.zc_taken = false;
    f.data = buf_.data();
    f.readable = buf_.size();
    f.zc_release = nullptr;   // copy: no zero-copy ownership
    if (mode == 1) {
      for (size_t i = f.bytes / 3; i < f.bytes; i += 97) buf_[i] ^= 0x5a;
    } else if (mode == 2) {
      f.bytes = f.bytes / 2;
    } else if (mode == 3) {
      f.bytes = 0;
    } else if (mode == 4) {
      if (f.format == PixelFormat::MJPG) {
        f.width += 16;   // header disagrees with negotiated mode
      } else {
        f.bytes = f.bytes * 3 / 4;   // short raw frame (USB starvation)
      }
    }
  }

  std::unique_ptr<FrameSource> in_;
  std::shared_ptr<FaultState> st_;
  std::vector<uint8_t> buf_;
  SourceFrame held_;
  double auto_exposure_ = 3, dynamic_fps_ = 1, autofocus_ = 1, focus_ = 40;   // uvc_controls, power-up values
  uint64_t count_ = 0, corrupt_counter_ = 0, skipped_ = 0;
  int64_t last_stamp_ = 0;
};

}  // namespace

std::unique_ptr<FrameSource> wrap_fault_source(std::unique_ptr<FrameSource> inner, std::shared_ptr<FaultState> st) {
  return std::make_unique<FaultSource>(std::move(inner), std::move(st));
}

}  // namespace orion
