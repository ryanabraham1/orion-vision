#include "camera/quirks.h"

#include <limits.h>
#include <stdlib.h>

#include <algorithm>

#include "core/fs.h"

namespace orion::v4l2 {

namespace {

constexpr const char* kUnusable = "this model is known not to work reliably on Linux; use a different camera";

// Exposure ranges: the driver of these cameras accepts far longer times than the sensor follows, so
// the slider seems to stop working part of the way.
constexpr Quirk kQuirks[] = {
    {.usb_id = "0c45:6366", .name_contains = "OV2311", .label = "Arducam OV2311", .exposure_min_us = 100,
     .exposure_max_us = 14000, .auto_exposure_kick = true},
    {.usb_id = "0c45:6366", .name_contains = "OV9281", .label = "Arducam OV9281", .exposure_min_us = 100,
     .exposure_max_us = 7500, .auto_exposure_kick = true},
    {.usb_id = "0c45:6366", .name_contains = "OV9782", .label = "Arducam OV9782", .exposure_min_us = 100,
     .exposure_max_us = 6000, .auto_exposure_kick = true},
    {.usb_id = "0c45:636d", .name_contains = "", .label = "Innomaker OV9281", .exposure_min_us = 100,
     .exposure_max_us = 50000},
    {.usb_id = "1bcf:28c5", .name_contains = "", .label = "ThriftyCam OV9281", .exposure_min_us = 100,
     .exposure_max_us = 240000, .mjpeg_only = true},
    {.usb_id = "2560:c128", .name_contains = "", .label = "See3CAM_24CUG", .exposure_min_us = 100,
     .exposure_max_us = 60000},
    {.usb_id = "1415:2000", .name_contains = "", .label = "PlayStation Eye", .max_fps = 100},
    {.usb_id = "046d:0825", .name_contains = "", .label = "Logitech C270", .problem = kUnusable},
    {.usb_id = "05a3:9331", .name_contains = "", .label = "USB camera 05a3:9331", .problem = kUnusable},
    {.usb_id = "0bda:5510", .name_contains = "", .label = "built-in laptop camera 0bda:5510", .problem = kUnusable},
};

bool is(const std::string& id, std::initializer_list<const char*> names) {
  return std::any_of(names.begin(), names.end(), [&](const char* n) { return id == n; });
}

}  // namespace

const Quirk* find_quirk(const std::string& usb_id, const std::string& name) {
  for (const auto& q : kQuirks)
    if (usb_id == q.usb_id && name.find(q.name_contains) != std::string::npos) return &q;
  return nullptr;
}

void apply_quirk(const Quirk& q, std::vector<FormatCandidate>& formats) {
  std::vector<FormatCandidate> out;
  for (FormatCandidate f : formats) {
    if (q.mjpeg_only && pixel_format_from_fourcc(f.fourcc) != PixelFormat::MJPG) continue;
    if (q.max_fps > 0 && !f.fps.empty()) {
      std::erase_if(f.fps, [&](double r) { return r > q.max_fps + 0.5; });
      if (f.fps.empty()) continue;
    }
    out.push_back(std::move(f));
  }
  if (!out.empty()) formats = std::move(out);
}

void apply_quirk(const Quirk& q, std::vector<ControlInfo>& controls) {
  if (q.exposure_max_us <= 0) return;
  for (auto& c : controls) {
    if (!is(c.id, {"exposure_time_absolute", "exposure_absolute"})) continue;
    const double lo = std::max(c.min, q.exposure_min_us), hi = std::min(c.max, q.exposure_max_us);
    if (lo >= hi) continue;   // the driver's units are not what we expect: leave it alone
    c.min = lo;
    c.max = hi;
    c.def = std::clamp(c.def, lo, hi);
  }
}

std::map<std::string, double> default_controls(const std::vector<ControlInfo>& controls,
                                               const std::map<std::string, double>& saved) {
  std::map<std::string, double> out;
  bool focus_stopped = false;
  for (const auto& c : controls) {
    if (saved.count(c.id) || c.min > 0 || c.value == 0) continue;
    const bool focus = is(c.id, {"focus_automatic_continuous", "focus_auto"});
    if (!focus && !is(c.id, {"exposure_dynamic_framerate", "exposure_auto_priority", "image_stabilization"})) continue;
    out[c.id] = 0;
    focus_stopped |= focus;
  }
  // Stopping autofocus leaves the lens wherever it was: put it at the same place every time.
  if (focus_stopped && !saved.count("focus_absolute"))
    for (const auto& c : controls)
      if (c.id == "focus_absolute") out[c.id] = c.min;
  return out;
}

bool controlled_automatically(const std::string& id, const std::map<std::string, double>& values,
                              const std::vector<ControlInfo>& controls) {
  auto value = [&](std::initializer_list<const char*> names) -> std::optional<double> {
    for (const char* n : names) {
      if (auto it = values.find(n); it != values.end()) return it->second;
      for (const auto& c : controls)
        if (c.id == n) return c.value;
    }
    return std::nullopt;
  };
  if (is(id, {"exposure_time_absolute", "exposure_absolute"})) {
    // V4L2_EXPOSURE_AUTO 0, MANUAL 1, SHUTTER_PRIORITY 2 (exposure time is manual), APERTURE_PRIORITY 3
    const auto v = value({"auto_exposure", "exposure_auto"});
    return v && *v != 1 && *v != 2;
  }
  if (is(id, {"white_balance_temperature"})) {
    const auto v = value({"white_balance_automatic", "white_balance_temperature_auto"});
    return v && *v != 0;
  }
  if (is(id, {"focus_absolute"})) {
    const auto v = value({"focus_automatic_continuous", "focus_auto"});
    return v && *v != 0;
  }
  return false;
}

std::vector<std::pair<std::string, double>> controls_to_apply(const std::map<std::string, double>& saved,
                                                              const std::vector<ControlInfo>& controls) {
  std::vector<std::string> ids;
  for (const auto& [id, v] : saved)
    if (!controlled_automatically(id, saved, controls)) ids.push_back(id);
  std::vector<std::pair<std::string, double>> out;
  for (const auto& id : control_apply_order(ids)) {
    double v = saved.at(id);
    for (const auto& c : controls)
      if (c.id == id && c.min <= c.max) v = std::clamp(v, c.min, c.max);
    out.emplace_back(id, v);
  }
  return out;
}

std::string usb_id_of(const std::string& dev_path, const std::string& sys_root) {
  char real[PATH_MAX];
  if (!::realpath(dev_path.c_str(), real)) return "";
  const std::string node = std::string(real).substr(std::string(real).rfind('/') + 1);
  // .../videoN/device is the USB interface; the ids are on the device, its parent.
  if (!::realpath((sys_root + "/class/video4linux/" + node + "/device").c_str(), real)) return "";
  std::string dir = real;
  for (int up = 0; up < 3 && dir.size() > 1; ++up) {
    auto v = fs::read_file(dir + "/idVendor", 16), p = fs::read_file(dir + "/idProduct", 16);
    if (v && p && v->size() >= 4 && p->size() >= 4) return v->substr(0, 4) + ":" + p->substr(0, 4);
    dir = dir.substr(0, dir.rfind('/'));
  }
  return "";
}

}  // namespace orion::v4l2
