// Helpers for tests: render simple scenes with ground truth.
#pragma once

#include <cmath>
#include <random>
#include <vector>

#include "hyperion/detector.h"
#include "synth.h"

namespace hyperion::test {

struct Scene {
  synth::Gray8 img;
  std::vector<synth::TagGT> gt;
};

/// Clean scene: mid-grey background, tags placed fronto-parallel-ish at pixel centre (u, v) with
/// approximately `side_px` pixels side, tilt/roll in degrees. Noise-free unless noise > 0.
struct TagPlacement {
  int id = 0;
  double u = 0, v = 0, side_px = 100, tilt = 0, tilt_axis = 0, roll = 0;
  TagFamily family = TagFamily::Tag36h11;
};

inline Scene make_scene(int w, int h, const std::vector<TagPlacement>& tags, double noise = 0.0,
                        uint64_t seed = 1, float bg = 0.45f, int stride = 0) {
  synth::Camera cam = synth::Camera::from_hfov(w, h, 70.0);
  synth::ImageF f(w, h, bg);
  Scene s;
  for (const auto& p : tags) {
    synth::TagSpec t;
    t.family = p.family;
    t.id = p.id;
    t.size = 0.1651;
    const double Z = cam.fx * t.size / p.side_px;
    const double X = (p.u - cam.cx) / cam.fx * Z, Y = (p.v - cam.cy) / cam.fy * Z;
    t.pose = synth::Pose::make(X, Y, Z, p.tilt, p.tilt_axis, p.roll);
    synth::TagGT g;
    if (synth::render_tag(f, cam, t, g, 16)) s.gt.push_back(g);
  }
  std::mt19937_64 rng(seed);
  s.img = synth::Gray8(w, h, stride);
  synth::to_gray8(f, s.img, 1.0, 1.0, noise, 0.0, rng);
  return s;
}

/// Match detections to GT by id and nearest centre; returns per-corner errors (px).
inline void match(const std::vector<Detection>& dets, const std::vector<synth::TagGT>& gt,
                  std::vector<double>& ex, std::vector<double>& ey, int& matched, int& wrong) {
  matched = 0;
  wrong = 0;
  for (const auto& d : dets) {
    const synth::TagGT* best = nullptr;
    double bd = 1e300;
    for (const auto& g : gt) {
      double cx = 0, cy = 0;
      for (int k = 0; k < 4; ++k) cx += g.corners[k][0] / 4, cy += g.corners[k][1] / 4;
      const double dd = std::hypot(cx - d.center[0], cy - d.center[1]);
      if (dd < bd) bd = dd, best = &g;
    }
    if (!best || best->id != d.id || bd > 0.5 * best->side_px + 3) {
      ++wrong;
      continue;
    }
    ++matched;
    for (int k = 0; k < 4; ++k) {
      ex.push_back(d.corners[k][0] - best->corners[k][0]);
      ey.push_back(d.corners[k][1] - best->corners[k][1]);
    }
  }
}

}  // namespace hyperion::test
