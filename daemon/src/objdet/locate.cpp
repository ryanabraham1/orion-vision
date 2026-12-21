#include "objdet/locate.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <limits>

namespace orion::objdet {

namespace {

constexpr double kDeg = M_PI / 180.0;
constexpr double kMinDepression = 2.0 * kDeg;
constexpr double kMaxRange = 20.0;
constexpr double kCenterNoisePx = 1.5;
constexpr double kCenterNoiseFrac = 0.03;
constexpr double kMountSigma = 0.5 * kDeg;
constexpr double kSizeNoisePx = 2.0;
constexpr double kSizeNoiseFrac = 0.06;
constexpr double kClipMarginPx = 1.0;

double angle_between(const Vec3& a, const Vec3& b) {
  const double c = a.dot(b) / (a.norm() * b.norm());
  return std::acos(std::clamp(c, -1.0, 1.0));
}

struct RangeEst {
  bool ok = false;
  double range = 0, sigma = 0;
};

/// Intersect the ray p + s*u (u unit) with the plane z = h.
RangeEst plane(const Vec3& p, const Vec3& u, double h, double sig_phi) {
  RangeEst r;
  if (std::fabs(u.z) < std::sin(kMinDepression)) return r;
  const double s = (h - p.z) / u.z;
  if (!(s > 0) || s > kMaxRange) return r;
  r.ok = true;
  r.range = s;
  r.sigma = s * std::sqrt(std::max(0.0, 1.0 - u.z * u.z)) / std::fabs(u.z) * sig_phi;
  return r;
}

template <class T>
void put(std::vector<uint8_t>& o, size_t& at, T v) {
  std::memcpy(o.data() + at, &v, sizeof v);   // little-endian hosts only (x86-64, aarch64)
  at += sizeof v;
}

template <class T>
T get(const uint8_t* p, size_t& at) {
  T v;
  std::memcpy(&v, p + at, sizeof v);
  at += sizeof v;
  return v;
}

}  // namespace

SolveMode parse_solve_mode(const std::string& s) {
  if (s == "ground") return SolveMode::Ground;
  if (s == "size") return SolveMode::Size;
  if (s == "off") return SolveMode::Off;
  return SolveMode::Auto;
}

LocateResult locate(const double box[4], const BoxNorm& n, const ClassGeometry& geom, SolveMode mode, double focal,
                    const Pose3& r2c, int image_w, int image_h) {
  LocateResult out;
  const bool clip_x = box[0] <= kClipMarginPx || box[2] >= image_w - kClipMarginPx;
  const bool clip_y = box[1] <= kClipMarginPx || box[3] >= image_h - kClipMarginPx;
  if (clip_x || clip_y) out.flags |= kObjClipped;
  if (!(focal > 0)) return out;
  out.flags |= kObjBearingValid;
  out.yaw = std::atan2(-n.ncx, 1.0);
  out.elevation = std::atan2(-n.ncy, std::sqrt(1.0 + n.ncx * n.ncx));
  if (mode == SolveMode::Off) return out;

  const Vec3& p = r2c.t;
  const Vec3 u = (r2c.R * Vec3{1, -n.ncx, -n.ncy}).normalized();
  const double th_w = angle_between({1, -n.nx1, -n.ncy}, {1, -n.nx2, -n.ncy});
  const double th_h = angle_between({1, -n.ncx, -n.ny1}, {1, -n.ncx, -n.ny2});
  const double centre = std::max(kCenterNoisePx / focal, kCenterNoiseFrac * th_h);
  const double sig_phi = std::sqrt(centre * centre + kMountSigma * kMountSigma);

  const std::optional<double> h = geom.center_height_m ? geom.center_height_m
                                  : geom.height_m      ? std::optional<double>(*geom.height_m / 2)
                                                       : std::nullopt;
  const bool no_geom = !geom.width_m && !geom.height_m && !geom.center_height_m;

  RangeEst ground;
  if (mode == SolveMode::Auto || mode == SolveMode::Ground) {
    if (no_geom || (mode == SolveMode::Ground && !h)) {
      // Floor contact: where the bottom edge of the box meets the floor.
      const Vec3 ub = (r2c.R * Vec3{1, -n.ncx, -n.ny2}).normalized();
      const RangeEst g = plane(p, ub, 0.0, sig_phi);
      if (g.ok) {
        out.robot = p + ub * g.range;
        out.range_std = g.sigma;
        out.flags |= kObjPositionValid | kObjGround | kObjFloorContact;
      }
      return out;
    }
    if (h) ground = plane(p, u, *h, sig_phi);
  }
  RangeEst size;
  if (mode == SolveMode::Auto || mode == SolveMode::Size) {
    double sum = 0, sig = 0;
    int cnt = 0;
    if (geom.width_m && !clip_x && th_w > 0) {
      sum += *geom.width_m / (2 * std::tan(th_w / 2));
      sig = std::max(sig, std::max(kSizeNoisePx / (focal * th_w), kSizeNoiseFrac));
      ++cnt;
    }
    if (geom.height_m && !clip_y && th_h > 0) {
      sum += *geom.height_m / (2 * std::tan(th_h / 2));
      sig = std::max(sig, std::max(kSizeNoisePx / (focal * th_h), kSizeNoiseFrac));
      ++cnt;
    }
    if (cnt) {
      const double r = sum / cnt;
      if (r > 0 && r <= kMaxRange) {
        size.ok = true;
        size.range = r;
        size.sigma = r * sig;
      }
    }
  }
  double range, sigma;
  if (ground.ok && size.ok) {
    const double wg = 1.0 / (ground.sigma * ground.sigma), ws = 1.0 / (size.sigma * size.sigma);
    range = (ground.range * wg + size.range * ws) / (wg + ws);
    sigma = std::sqrt(1.0 / (wg + ws));
    out.flags |= kObjGround | kObjSize;
  } else if (ground.ok) {
    range = ground.range;
    sigma = ground.sigma;
    out.flags |= kObjGround;
  } else if (size.ok) {
    range = size.range;
    sigma = size.sigma;
    out.flags |= kObjSize;
  } else {
    return out;
  }
  out.robot = p + u * range;
  out.range_std = sigma;
  out.flags |= kObjPositionValid;
  return out;
}

uint32_t fnv1a32(const std::string& s) {
  uint32_t h = 0x811C9DC5u;
  for (unsigned char c : s) h = (h ^ c) * 0x01000193u;
  return h;
}

void build_objects_packet(const ObjsHeader& h, const ObjsObject* objs, int n, std::vector<uint8_t>& out) {
  n = std::clamp(n, 0, kObjsMaxObjects);
  out.resize(kObjsHeaderBytes + kObjsObjectBytes * size_t(n));
  size_t at = 0;
  put<uint8_t>(out, at, 1);
  put<uint8_t>(out, at, h.flags);
  put<uint16_t>(out, at, uint16_t(n));
  put<uint32_t>(out, at, h.frame_seq);
  put<int64_t>(out, at, h.capture_time_us);
  put<uint32_t>(out, at, h.latency_us);
  put<uint32_t>(out, at, h.inference_us);
  put<uint16_t>(out, at, h.width);
  put<uint16_t>(out, at, h.height);
  put<float>(out, at, h.fps);
  put<float>(out, at, h.focal_px);
  for (float v : h.r2c) put<float>(out, at, v);
  put<uint32_t>(out, at, h.model_hash);
  put<uint32_t>(out, at, 0);
  const float nan = std::numeric_limits<float>::quiet_NaN();
  for (int i = 0; i < n; ++i) {
    const ObjsObject& o = objs[i];
    const bool bearing = o.flags & kObjBearingValid, pos = o.flags & kObjPositionValid;
    put<uint16_t>(out, at, o.class_id);
    put<uint8_t>(out, at, o.flags);
    put<uint8_t>(out, at, 0);
    put<uint32_t>(out, at, o.track_id);
    put<float>(out, at, o.confidence);
    for (float v : {o.x1, o.y1, o.x2, o.y2}) put<float>(out, at, v);
    for (float v : {o.ncx, o.ncy, o.nx1, o.ny1, o.nx2, o.ny2}) put<float>(out, at, bearing ? v : nan);
    for (float v : {o.rx, o.ry, o.rz, o.range_std}) put<float>(out, at, pos ? v : nan);
    put<uint16_t>(out, at, o.age_frames);
    put<uint16_t>(out, at, 0);
  }
}

bool parse_objects_packet(const uint8_t* p, size_t n, ObjsHeader& h, std::vector<ObjsObject>& objs) {
  objs.clear();
  if (!p || n < kObjsHeaderBytes || p[0] != 1) return false;
  size_t at = 1;
  h.flags = get<uint8_t>(p, at);
  const uint16_t num = get<uint16_t>(p, at);
  if (num > kObjsMaxObjects || n != kObjsHeaderBytes + kObjsObjectBytes * size_t(num)) return false;
  h.frame_seq = get<uint32_t>(p, at);
  h.capture_time_us = get<int64_t>(p, at);
  h.latency_us = get<uint32_t>(p, at);
  h.inference_us = get<uint32_t>(p, at);
  h.width = get<uint16_t>(p, at);
  h.height = get<uint16_t>(p, at);
  h.fps = get<float>(p, at);
  h.focal_px = get<float>(p, at);
  for (float& v : h.r2c) v = get<float>(p, at);
  h.model_hash = get<uint32_t>(p, at);
  at += 4;
  objs.resize(num);
  for (auto& o : objs) {
    o.class_id = get<uint16_t>(p, at);
    o.flags = get<uint8_t>(p, at);
    at += 1;
    o.track_id = get<uint32_t>(p, at);
    o.confidence = get<float>(p, at);
    for (float* v : {&o.x1, &o.y1, &o.x2, &o.y2}) *v = get<float>(p, at);
    for (float* v : {&o.ncx, &o.ncy, &o.nx1, &o.ny1, &o.nx2, &o.ny2}) *v = get<float>(p, at);
    for (float* v : {&o.rx, &o.ry, &o.rz, &o.range_std}) *v = get<float>(p, at);
    o.age_frames = get<uint16_t>(p, at);
    at += 2;
  }
  return true;
}

}  // namespace orion::objdet
