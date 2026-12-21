#include "camera/v4l2_logic.h"

#include <linux/videodev2.h>
#include <unistd.h>

#include <algorithm>
#include <climits>
#include <cmath>
#include <cstdlib>
#include <tuple>

#include "core/fs.h"

namespace orion::v4l2 {

uint32_t fourcc_from_string(const std::string& s) {
  char c[4] = {' ', ' ', ' ', ' '};
  for (size_t i = 0; i < 4 && i < s.size(); ++i) c[i] = s[i];
  return v4l2_fourcc(c[0], c[1], c[2], c[3]);
}

std::string fourcc_to_string(uint32_t f) {
  std::string s;
  for (int i = 0; i < 4; ++i) {
    char c = char((f >> (8 * i)) & 0xff);
    if (c != ' ' && c != 0) s.push_back(c);
  }
  return s;
}

PixelFormat pixel_format_from_fourcc(uint32_t f) {
  switch (f) {
    case V4L2_PIX_FMT_GREY: return PixelFormat::GREY;
    case V4L2_PIX_FMT_YUYV: return PixelFormat::YUYV;
    case V4L2_PIX_FMT_UYVY: return PixelFormat::UYVY;
    case V4L2_PIX_FMT_NV12: return PixelFormat::NV12;
    case V4L2_PIX_FMT_MJPEG:
    case V4L2_PIX_FMT_JPEG: return PixelFormat::MJPG;
    default: return PixelFormat::Unknown;
  }
}

static int format_rank(uint32_t f) {
  switch (pixel_format_from_fourcc(f)) {
    case PixelFormat::GREY: return 0;
    case PixelFormat::NV12: return 1;
    case PixelFormat::YUYV: return 2;
    case PixelFormat::UYVY: return 3;
    case PixelFormat::MJPG: return 4;
    default: return 100;
  }
}

bool choose_format(const std::vector<FormatCandidate>& available, const VideoMode& want, FormatCandidate& chosen,
                   double& fps) {
  const uint32_t want_fourcc = fourcc_from_string(want.format == "MJPEG" ? "MJPG" : want.format);
  // Lexicographic: (size mismatch, format mismatch, fps penalty).
  std::tuple<long, long, long> best{LONG_MAX, LONG_MAX, LONG_MAX};
  bool found = false;
  for (const auto& c : available) {
    if (pixel_format_from_fourcc(c.fourcc) == PixelFormat::Unknown) continue;
    long size_pen = (c.width == want.width && c.height == want.height)
                        ? 0
                        : 1 + std::labs(long(c.width) * c.height - long(want.width) * want.height);
    long fmt_pen = c.fourcc == want_fourcc ? 0 : 1 + format_rank(c.fourcc);
    double best_fps = want.fps;
    long fps_pen = 0;
    if (!c.fps.empty()) {
      // closest rate, preferring rates >= requested (a camera that can do the rate)
      double bf = c.fps[0];
      double bscore = 1e18;
      for (double r : c.fps) {
        double s = std::fabs(r - want.fps) + (r + 0.5 < want.fps ? 1000.0 : 0.0);
        if (s < bscore) {
          bscore = s;
          bf = r;
        }
      }
      best_fps = bf;
      fps_pen = long(std::fabs(bf - want.fps) * 100) + (bf + 0.5 < want.fps ? 100000 : 0);
    }
    std::tuple<long, long, long> score{size_pen, fmt_pen, fps_pen};
    if (score < best) {
      best = score;
      chosen = c;
      fps = best_fps;
      found = true;
    }
  }
  return found;
}

std::string control_id_from_name(const std::string& n) {
  std::string out;
  bool us = false;
  for (char c : n) {
    if (std::isalnum(static_cast<unsigned char>(c))) {
      out.push_back(char(std::tolower(static_cast<unsigned char>(c))));
      us = false;
    } else if (!out.empty() && !us) {
      out.push_back('_');
      us = true;
    }
  }
  while (!out.empty() && out.back() == '_') out.pop_back();
  return out;
}

double control_api_scale(const std::string& id, const std::string& driver) {
  if (id == "exposure_time_absolute" && driver == "uvcvideo") return 100.0;
  return 1.0;
}

std::string control_api_unit(const std::string& id, const std::string& driver) {
  (void)driver;
  if (id == "exposure_time_absolute") return "us";
  return "";
}

std::vector<std::string> control_apply_order(const std::vector<std::string>& ids) {
  auto rank = [](const std::string& id) {
    if (id == "auto_exposure" || id == "exposure_auto") return 0;
    if (id == "white_balance_automatic" || id == "white_balance_temperature_auto") return 0;
    if (id == "focus_automatic_continuous" || id == "focus_auto") return 0;
    if (id == "exposure_dynamic_framerate" || id == "exposure_auto_priority") return 1;
    if (id == "power_line_frequency") return 1;
    if (id == "exposure_time_absolute" || id == "exposure_absolute") return 3;
    if (id == "gain" || id == "analogue_gain") return 3;
    return 2;
  };
  std::vector<std::string> out = ids;
  std::stable_sort(out.begin(), out.end(), [&](const auto& a, const auto& b) { return rank(a) < rank(b); });
  return out;
}

bool stamp_usable(int64_t stamp_us, int64_t prev_stamp_us, int64_t dequeue_us) {
  if (stamp_us <= 0) return false;
  if (prev_stamp_us > 0 && stamp_us <= prev_stamp_us) return false;
  if (stamp_us > dequeue_us + 1000) return false;          // in the future
  if (dequeue_us - stamp_us > 1000000) return false;       // > 1 s old: wrong clock
  return true;
}

std::string camera_id_from_by_path(const std::string& name) {
  std::string s = name;
  auto strip = [&](const std::string& suf) {
    if (s.size() > suf.size() && s.compare(s.size() - suf.size(), suf.size(), suf) == 0)
      s.erase(s.size() - suf.size());
  };
  strip("-video-index0");
  auto pos = s.find("-usb-");
  if (pos != std::string::npos) s = s.substr(pos + 1);   // drop the controller prefix part
  std::string out;
  for (char c : s) {
    if (std::isalnum(static_cast<unsigned char>(c)) || c == '.') out.push_back(c);
    else if (!out.empty() && out.back() != '-') out.push_back('-');
  }
  while (!out.empty() && out.back() == '-') out.pop_back();
  // Keep the controller distinct when there are several (prefix before -usb-).
  if (pos != std::string::npos && pos > 0) {
    std::string ctrl = name.substr(0, pos);
    unsigned h = 2166136261u;
    for (char c : ctrl) h = (h ^ static_cast<unsigned char>(c)) * 16777619u;
    char buf[8];
    std::snprintf(buf, sizeof buf, "%04x", h & 0xffff);
    out = out + "-" + buf;
  }
  return out.empty() ? "camera" : out;
}

std::vector<DeviceNode> list_devices(const std::string& dir) {
  std::vector<DeviceNode> out;
  for (const auto& n : fs::list_dir(dir)) {
    if (n.size() < 13 || n.compare(n.size() - 13, 13, "-video-index0") != 0) continue;
    std::string full = dir + "/" + n;
    char buf[PATH_MAX];
    char* r = realpath(full.c_str(), buf);
    if (!r) continue;
    DeviceNode d;
    d.by_path = full;
    d.dev = r;
    d.id = camera_id_from_by_path(n);
    out.push_back(d);
  }
  return out;
}

std::vector<DeviceNode> unconfigured_devices(const std::vector<DeviceNode>& all,
                                             const std::vector<std::string>& configured_ids) {
  auto configured = [&](const std::string& id) {
    return std::find(configured_ids.begin(), configured_ids.end(), id) != configured_ids.end();
  };
  auto key = [](const DeviceNode& d) { return d.dev.empty() ? d.by_path : d.dev; };
  auto preferred = [](const DeviceNode& d) { return d.by_path.find("-usbv") != std::string::npos; };
  std::vector<DeviceNode> out;
  for (const auto& d : all) {
    if (configured(d.id)) continue;
    bool skip = false;
    for (const auto& o : all) {
      if (&o == &d || key(o) != key(d)) continue;
      if (configured(o.id)) skip = true;                              // another alias is configured
      else if (preferred(o) && !preferred(d)) skip = true;            // keep the -usbv alias
      else if (preferred(o) == preferred(d) && &o < &d) skip = true;  // tie: keep the first
      if (skip) break;
    }
    if (!skip) out.push_back(d);
  }
  return out;
}

}  // namespace orion::v4l2
