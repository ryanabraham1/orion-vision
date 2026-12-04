// Helpers for the robustness suite (ctest -L robustness).
#pragma once

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <random>
#include <string>
#include <vector>

#include "hyperion/detector.h"
#include "detmath.h"
#include "prng.h"
#include "synth.h"

namespace hyperion::robust {

/// Iteration scale: HYPERION_ROBUST_SCALE (default 1). Sanitizer builds set it lower via CMake
/// (HYPERION_DETECTOR_ROBUST_SCALE) because ASan/TSan slow the code 3-20x; the test logic is the
/// same at every scale.
inline double scale() {
  const char* s = std::getenv("HYPERION_ROBUST_SCALE");
  const double v = s ? std::atof(s) : 1.0;
  return v > 0 ? v : 1.0;
}
inline int scaled(int n, int min_n = 1) { return std::max(min_n, static_cast<int>(std::lround(n * scale()))); }

/// Multiplier for wall-clock bounds (HYPERION_ROBUST_TIME_FACTOR, default 1): sanitizer and
/// emulated (qemu) builds are 5-50x slower; the bounds are about "bounded", not about speed.
inline double time_factor() {
  const char* s = std::getenv("HYPERION_ROBUST_TIME_FACTOR");
  const double v = s ? std::atof(s) : 1.0;
  return v > 0 ? v : 1.0;
}

/// Where failing frames are dumped (HYPERION_ROBUST_DUMP, default current directory).
inline std::string dump_dir() {
  const char* s = std::getenv("HYPERION_ROBUST_DUMP");
  return s ? s : ".";
}
inline std::string dump(const synth::Gray8& img, const char* tag, uint64_t seed, int index) {
  char name[512];
  std::snprintf(name, sizeof name, "%s/robust_%s_seed%llu_%d.pgm", dump_dir().c_str(), tag,
                static_cast<unsigned long long>(seed), index);
  synth::write_pgm(name, img);
  return name;
}

inline double now_ms() {
  return std::chrono::duration<double, std::milli>(std::chrono::steady_clock::now().time_since_epoch()).count();
}

inline bool same_dets(const std::vector<Detection>& a, const std::vector<Detection>& b) {
  if (a.size() != b.size()) return false;
  for (size_t i = 0; i < a.size(); ++i) {
    if (a[i].id != b[i].id || a[i].hamming != b[i].hamming || a[i].decision_margin != b[i].decision_margin) return false;
    if (std::memcmp(a[i].corners, b[i].corners, sizeof a[i].corners) != 0) return false;
    if (std::memcmp(a[i].homography, b[i].homography, sizeof a[i].homography) != 0) return false;
    if (std::memcmp(a[i].center, b[i].center, sizeof a[i].center) != 0) return false;
  }
  return true;
}

/// Index of the GT tag whose quad contains `p`, or -1.
inline int gt_containing(const std::vector<synth::TagGT>& gt, double x, double y) {
  for (size_t g = 0; g < gt.size(); ++g) {
    const auto& c = gt[g].corners;
    int sgn = 0;
    bool inside = true;
    for (int k = 0; k < 4 && inside; ++k) {
      const double ax = c[k][0], ay = c[k][1], bx = c[(k + 1) & 3][0], by = c[(k + 1) & 3][1];
      const double cr = (bx - ax) * (y - ay) - (by - ay) * (x - ax);
      const int s = cr > 0 ? 1 : (cr < 0 ? -1 : 0);
      if (s != 0) {
        if (sgn == 0) sgn = s;
        else if (s != sgn) inside = false;
      }
    }
    if (inside) return static_cast<int>(g);
  }
  return -1;
}

/// Max corner distance between a detection and a GT tag (corner order is identical).
inline double corner_err(const Detection& d, const synth::TagGT& g) {
  double m = 0;
  for (int k = 0; k < 4; ++k) m = std::max(m, std::hypot(d.corners[k][0] - g.corners[k][0], d.corners[k][1] - g.corners[k][1]));
  return m;
}

struct SceneParams {
  int width = 800, height = 600;
  int min_tags = 1, max_tags = 6;
  double min_side = 24, max_side = 160;
  double max_tilt = 60;
  double max_blur = 1.0;   // gaussian sigma (px)
  double max_noise = 3.0;  // read noise (DN)
  int min_jpeg = 70;       // 0 = never JPEG
  int clutter = 12;        // random distractor shapes
  bool allow_partial = false;
};

struct Scene {
  synth::Gray8 img;
  std::vector<synth::TagGT> gt;
};

/// Random scene (pure function of seed): non-overlapping tags at random poses, FRC-like
/// clutter shapes, gamma, blur, noise, optional JPEG.
inline Scene random_scene(uint64_t seed, const SceneParams& sp) {
  std::mt19937_64 r(seed * 0x9E3779B97F4A7C15ull + 12345);
  // Portable draws (synth/prng.h), one per full expression, portable maths: the scene must be the
  // same on every compiler / standard library / architecture (CI runs this suite on aarch64).
  auto uni = [&](double a, double b) { return synth::uni(r, a, b); };
  const int W = sp.width, H = sp.height;
  synth::Camera cam = synth::Camera::from_hfov(W, H, 70.0);
  synth::ImageF f(W, H, static_cast<float>(uni(0.25, 0.6)));
  for (int i = 0; i < sp.clutter; ++i) {
    const float v = static_cast<float>(uni(0.02, 0.95));
    const double cx = uni(0, W), cy = uni(0, H), rx = uni(4, 60), ry = uni(4, 60);
    if (r() & 1) {
      std::vector<std::array<double, 2>> poly;
      const int nv = 3 + static_cast<int>(r() % 4);
      for (int k = 0; k < nv; ++k) {
        const double a = 2 * M_PI * k / nv + uni(-0.3, 0.3);
        poly.push_back({cx + rx * detmath::cos(a), cy + ry * detmath::sin(a)});
      }
      synth::fill_polygon(f, poly, v);
    } else {
      const double rot = uni(0, M_PI);
      synth::fill_ellipse(f, cx, cy, rx, ry, rot, v);
    }
  }
  Scene s;
  const int ntags = sp.min_tags + static_cast<int>(r() % static_cast<uint64_t>(sp.max_tags - sp.min_tags + 1));
  std::vector<std::array<double, 3>> placed;  // centre + radius
  for (int t = 0; t < ntags * 4 && static_cast<int>(s.gt.size()) < ntags; ++t) {
    const double side = detmath::exp(uni(detmath::log(sp.min_side), detmath::log(sp.max_side)));
    const double rad = side * 0.85 + 4;
    const double u = uni(sp.allow_partial ? 0 : rad, sp.allow_partial ? W : W - rad);
    const double v = uni(sp.allow_partial ? 0 : rad, sp.allow_partial ? H : H - rad);
    if (u < 0 || v < 0 || u > W || v > H) continue;
    bool overlap = false;
    for (auto& p : placed) overlap |= detmath::hypot(p[0] - u, p[1] - v) < p[2] + rad + 4;
    if (overlap) continue;
    synth::TagSpec ts;
    ts.id = static_cast<int>(r() % 587);
    ts.size = 0.1651;
    const double Z = cam.fx * ts.size / side;
    const double tilt = uni(0, sp.max_tilt);
    const double tilt_dir = uni(0, 180);
    const double roll = uni(0, 360);
    ts.pose = synth::Pose::make((u - cam.cx) / cam.fx * Z, (v - cam.cy) / cam.fy * Z, Z, tilt, tilt_dir, roll);
    ts.black = static_cast<float>(uni(0.03, 0.12));
    ts.white = static_cast<float>(uni(0.7, 0.95));
    synth::TagGT g;
    if (sp.allow_partial) {
      if (!synth::render_tag(f, cam, ts, g, 8)) continue;
    } else {
      synth::ImageF trial = f;  // only keep tags that are fully visible (exact GT set)
      if (!synth::render_tag(trial, cam, ts, g, 8) || !g.fully_visible) continue;
      f = std::move(trial);
    }
    placed.push_back({u, v, rad});
    s.gt.push_back(g);
  }
  const double blur = uni(0, sp.max_blur);
  if (blur > 0.2) synth::gaussian_blur(f, blur);
  s.img = synth::Gray8(W, H);
  const double gain = uni(0.9, 1.1);
  const double gamma = uni(1.0, 1.8);
  const double noise = uni(0, sp.max_noise);
  synth::to_gray8(f, s.img, gain, gamma, noise, 0.0, r);
  if (sp.min_jpeg > 0 && (r() % 3 == 0)) synth::jpeg_roundtrip(s.img, static_cast<int>(uni(sp.min_jpeg, 95)));
  return s;
}

}  // namespace hyperion::robust
