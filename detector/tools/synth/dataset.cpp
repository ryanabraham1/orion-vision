#include "dataset.h"

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>

#include "orion/tag_family.h"
#include "prng.h"

namespace orion::synth {

const char* scenario_name(Scenario s) {
  static const char* n[] = {"clean", "noise", "defocus", "motion", "low_exposure",
                            "high_exposure", "lighting", "clutter", "jpeg", "occlusion", "low_contrast"};
  const int i = static_cast<int>(s);
  return (i >= 0 && i < static_cast<int>(Scenario::Count)) ? n[i] : "?";
}

const char* lens_name(Lens l) {
  static const char* n[] = {"pinhole70", "lens55", "wide100"};
  const int i = static_cast<int>(l);
  return (i >= 0 && i < static_cast<int>(Lens::Count)) ? n[i] : "?";
}

namespace {

// Random draws: prng.h (portable). Every draw below is its own statement / declarator so the
// order of draws is fixed (argument evaluation order is not).

Camera make_camera(Lens lens, int w, int h) {
  Camera c;
  switch (lens) {
    case Lens::Lens55:
      c = Camera::from_hfov(w, h, 55.0);
      c.k1 = -0.09; c.k2 = 0.06; c.p1 = 0.0004; c.p2 = -0.0003; c.k3 = 0.0;
      break;
    case Lens::Wide100:
      // Pinhole hfov ~86 deg; with the barrel distortion the actual hfov is ~100-105 deg.
      c = Camera::from_hfov(w, h, 86.5);
      c.k1 = -0.25; c.k2 = 0.06; c.p1 = 0.0006; c.p2 = -0.0004; c.k3 = -0.005;
      break;
    default:
      c = Camera::from_hfov(w, h, 70.0);
      break;
  }
  c.cx += 3.7;  // realistic off-centre principal point
  c.cy -= 2.9;
  return c;
}

// ---------------------------------------------------------------------------------------------
// Clutter: FRC-like structures (field elements, bumpers, numbers, lights, fences, other tags).

std::vector<std::array<double, 2>> rot_rect(double cx, double cy, double w, double h, double ang) {
  const double c = detmath::cos(ang), s = detmath::sin(ang);
  std::vector<std::array<double, 2>> p;
  const double xs[4] = {-w / 2, w / 2, w / 2, -w / 2}, ys[4] = {-h / 2, -h / 2, h / 2, h / 2};
  for (int i = 0; i < 4; ++i) p.push_back({cx + c * xs[i] - s * ys[i], cy + s * xs[i] + c * ys[i]});
  return p;
}

std::vector<std::array<double, 2>> rand_quad(Rng& r, double cx, double cy, double size) {
  // Perspective-ish convex quad around (cx, cy).
  std::vector<std::array<double, 2>> p;
  const double a0 = uni(r, 0, 2 * M_PI);
  for (int i = 0; i < 4; ++i) {
    const double a = a0 + i * M_PI / 2 + uni(r, -0.25, 0.25);
    const double rr = size * 0.7 * uni(r, 0.75, 1.25);
    p.push_back({cx + rr * detmath::cos(a), cy + rr * detmath::sin(a)});
  }
  return p;
}

void add_clutter(ImageF& img, const Camera& cam, Rng& r, int count, bool frc_heavy) {
  const int w = img.width, h = img.height;
  for (int i = 0; i < count; ++i) {
    const int kind = uint_(r, 0, frc_heavy ? 10 : 7);
    const double cx = uni(r, -50, w + 50), cy = uni(r, -50, h + 50);
    const float g = static_cast<float>(uni(r, 0.02, 0.95));
    switch (kind) {
      case 0: {  // filled rotated rectangle
        const double rw = loguni(r, 4, 400), rh = loguni(r, 4, 300), ra = uni(r, 0, M_PI);
        fill_polygon(img, rot_rect(cx, cy, rw, rh, ra), g);
        break;
      }
      case 1: {  // tag-like: dark quad with light surround (no code)
        const double s = loguni(r, 6, 180);
        auto outer = rand_quad(r, cx, cy, s * 1.35);
        fill_polygon(img, outer, static_cast<float>(uni(r, 0.6, 0.95)));
        std::vector<std::array<double, 2>> inner;
        for (auto& p : outer) inner.push_back({cx + (p[0] - cx) * 0.75, cy + (p[1] - cy) * 0.75});
        fill_polygon(img, inner, static_cast<float>(uni(r, 0.02, 0.2)));
        if (coin(r, 0.5)) {  // random blocks inside (fake bits)
          for (int k = 0; k < 8; ++k) {
            const double bx = cx + uni(r, -0.3, 0.3) * s, by = cy + uni(r, -0.3, 0.3) * s;
            const float bg = static_cast<float>(uni(r, 0.6, 0.95));
            fill_polygon(img, rot_rect(bx, by, s * 0.12, s * 0.12, 0), bg);
          }
        }
        break;
      }
      case 2: {  // stripes (bumpers, hazard tape)
        const double ang = uni(r, 0, M_PI), period = loguni(r, 3, 40), len = loguni(r, 30, 500);
        const int n = uint_(r, 3, 14);
        for (int k = 0; k < n; ++k) {
          const double off = (k - n / 2.0) * period;
          fill_polygon(img, rot_rect(cx - detmath::sin(ang) * off, cy + detmath::cos(ang) * off, len, period * 0.5, ang),
                       (k & 1) ? g : static_cast<float>(1.0 - g));
        }
        break;
      }
      case 3: {  // grid / fence / checkerboard patch
        const double cell = loguni(r, 3, 25), ang = uni(r, 0, M_PI);
        const int n = uint_(r, 3, 12);
        const bool checker = coin(r, 0.5);
        for (int a = 0; a < n; ++a)
          for (int b = 0; b < n; ++b) {
            if (checker && ((a + b) & 1)) continue;
            const double u = (a - n / 2.0) * cell, v = (b - n / 2.0) * cell;
            const double px = cx + detmath::cos(ang) * u - detmath::sin(ang) * v, py = cy + detmath::sin(ang) * u + detmath::cos(ang) * v;
            if (checker)
              fill_polygon(img, rot_rect(px, py, cell, cell, ang), g);
            else
              fill_polygon(img, rot_rect(px, py, cell * 0.8, cell * 0.8, ang), g);
          }
        break;
      }
      case 4: {  // text: lines of small glyph blocks
        const double gh = loguni(r, 3, 20);
        const int lines = uint_(r, 1, 4), chars = uint_(r, 3, 20);
        for (int l = 0; l < lines; ++l)
          for (int c = 0; c < chars; ++c) {
            if (coin(r, 0.15)) continue;
            const double bx = cx + c * gh * 0.8, by = cy + l * gh * 1.5;
            const double gw = gh * uni(r, 0.2, 0.6), gv = gh * uni(r, 0.5, 1.0);
            fill_polygon(img, rot_rect(bx, by, gw, gv, 0), g);
          }
        break;
      }
      case 5: {  // ellipse / round objects (game pieces)
        const double ex = loguni(r, 3, 120), ey = loguni(r, 3, 120), ea = uni(r, 0, M_PI);
        fill_ellipse(img, cx, cy, ex, ey, ea, g);
        break;
      }
      case 6: {  // random convex quad (looks like a quad candidate)
        fill_polygon(img, rand_quad(r, cx, cy, loguni(r, 5, 250)), g);
        break;
      }
      case 7: {  // bright light (stage / field lights), saturating
        const double ex = loguni(r, 2, 30), ey = loguni(r, 2, 30), ea = uni(r, 0, M_PI);
        const float lv = static_cast<float>(uni(r, 2, 6));
        fill_ellipse(img, cx, cy, ex, ey, ea, lv);
        const double ss = uni(r, 5, 40);
        const float sa = static_cast<float>(uni(r, 0.2, 1.0));
        add_gaussian_spot(img, cx, cy, ss, sa);
        break;
      }
      case 8: {  // other-family tag (16h5 / 25h9) — must not be reported as 36h11
        TagSpec t;
        t.family = coin(r, 0.5) ? TagFamily::Tag16h5 : TagFamily::Tag25h9;
        t.id = uint_(r, 0, tag_count(t.family) - 1);
        t.size = 0.15;
        const double side = loguni(r, 15, 200);
        const double Z = cam.fx * t.size / side;
        double x, y;
        const double pu = uni(r, 0, w), pv = uni(r, 0, h);
        if (!cam.unproject(pu, pv, x, y)) break;
        const double tilt = uni(r, 0, 60), phi = uni(r, 0, 360), roll = uni(r, 0, 360);
        t.pose = Pose::make(x * Z, y * Z, Z, tilt, phi, roll);
        TagGT dummy;
        render_tag(img, cam, t, dummy, 8);
        break;
      }
      case 9: {  // long thin bars (field rails, frames), quad outlines
        auto q = rand_quad(r, cx, cy, loguni(r, 20, 300));
        const double th = loguni(r, 1.5, 12);
        for (int k = 0; k < 4; ++k) {
          const auto& a = q[k];
          const auto& b = q[(k + 1) & 3];
          const double mx = (a[0] + b[0]) / 2, my = (a[1] + b[1]) / 2;
          const double len = detmath::hypot(b[0] - a[0], b[1] - a[1]);
          fill_polygon(img, rot_rect(mx, my, len + th, th, detmath::atan2(b[1] - a[1], b[0] - a[0])), g);
        }
        break;
      }
      default: {  // carpet-like texture blob: many tiny random squares
        const int n = uint_(r, 20, 120);
        const double rad = loguni(r, 20, 200);
        for (int k = 0; k < n; ++k) {
          const double qx = cx + uni(r, -rad, rad), qy = cy + uni(r, -rad, rad);
          const double qw = uni(r, 1, 6), qh = uni(r, 1, 6), qa = uni(r, 0, M_PI);
          const float qg = static_cast<float>(uni(r, 0.05, 0.9));
          fill_polygon(img, rot_rect(qx, qy, qw, qh, qa), qg, 2);
        }
        break;
      }
    }
  }
}

void background(ImageF& img, Rng& r) {
  // Smooth large-scale variation (walls, carpet, field) — a few overlapping big shapes.
  const float base = static_cast<float>(uni(r, 0.15, 0.7));
  std::fill(img.px.begin(), img.px.end(), base);
  const int n = uint_(r, 2, 6);
  for (int i = 0; i < n; ++i) {
    const double cx = uni(r, 0, img.width), cy = uni(r, 0, img.height);
    const double bw = uni(r, 200, 1600), bh = uni(r, 100, 900), ba = uni(r, 0, M_PI);
    const float bg = static_cast<float>(std::clamp(base + uni(r, -0.2, 0.2), 0.03, 0.95));
    fill_polygon(img, rot_rect(cx, cy, bw, bh, ba), bg, 2);
  }
}

struct Placed {
  double x0, y0, x1, y1;
};

// Place up to `ntags` 36h11 tags. size_px range, tilt range.
void place_tags(ImageF& img, const Camera& cam, Rng& r, int ntags, double smin, double smax, double tmax,
                bool allow_clipped, std::vector<TagGT>& gts, bool low_contrast = false) {
  std::vector<Placed> placed;
  const int w = img.width, h = img.height;
  for (int i = 0; i < ntags; ++i) {
    for (int attempt = 0; attempt < 60; ++attempt) {
      TagSpec t;
      t.family = TagFamily::Tag36h11;
      t.id = uint_(r, 0, tag_count(t.family) - 1);
      t.size = 0.1651;
      t.black = static_cast<float>(uni(r, 0.03, 0.15));
      t.white = static_cast<float>(uni(r, 0.55, 0.95));
      if (low_contrast) {  // 4-25 % reflectance difference
        t.black = static_cast<float>(uni(r, 0.10, 0.35));
        t.white = t.black + static_cast<float>(uni(r, 0.04, 0.25));
      }
      const double side = loguni(r, smin, smax);
      const double tilt = (tmax > 0) ? std::sqrt(uni(r, 0, 1)) * tmax : 0.0;  // bias toward larger tilt
      const double Z = cam.fx * t.size / side;
      double u, v;
      const bool clipped = allow_clipped && coin(r, 0.4);
      const double margin = clipped ? -0.3 * side : 0.7 * side + 4;
      u = uni(r, margin, w - margin);
      v = uni(r, margin, h - margin);
      double x, y;
      if (!cam.unproject(u, v, x, y)) continue;
      const double phi = uni(r, 0, 360), roll = uni(r, 0, 360);
      t.pose = Pose::make(x * Z, y * Z, Z, tilt, phi, roll);
      // Compute GT without rendering first to check overlap/visibility.
      ImageF scratch;  // not used for drawing
      TagGT g;
      {
        const double half = t.size / 2, E = half * 1.25 + 1e-9;
        double bx0 = 1e300, by0 = 1e300, bx1 = -1e300, by1 = -1e300;
        bool ok = true;
        for (int k = 0; k < 4 && ok; ++k) {
          const double a = (k == 0 || k == 3) ? -E : E, b = (k < 2) ? E : -E;
          const auto& R = t.pose.R;
          const double X = R[0] * a + R[1] * b + t.pose.t[0], Y = R[3] * a + R[4] * b + t.pose.t[1],
                       Zc = R[6] * a + R[7] * b + t.pose.t[2];
          if (Zc <= 0.05) { ok = false; break; }
          double pu, pv;
          cam.project_normalized(X / Zc, Y / Zc, pu, pv);
          // reject corners in the folded region of the wide lens
          double xx, yy;
          if (!cam.unproject(pu, pv, xx, yy) || std::fabs(xx - X / Zc) > 1e-6) { ok = false; break; }
          bx0 = std::min(bx0, pu); bx1 = std::max(bx1, pu); by0 = std::min(by0, pv); by1 = std::max(by1, pv);
        }
        if (!ok) continue;
        bool overlap = false;
        for (auto& p : placed)
          if (!(bx1 + 3 < p.x0 || bx0 - 3 > p.x1 || by1 + 3 < p.y0 || by0 - 3 > p.y1)) overlap = true;
        if (overlap) continue;
        if (bx1 < 0 || by1 < 0 || bx0 > w || by0 > h) continue;
        placed.push_back({bx0, by0, bx1, by1});
      }
      if (!render_tag(img, cam, t, g, 16)) continue;
      if (g.tilt_deg > 82) {  // keep within the advertised range (render already happened: still GT)
      }
      gts.push_back(g);
      break;
    }
  }
}

void degrade_and_quantize(ImageF& f, const FrameMeta& meta, Rng& r, Gray8& out, std::vector<TagGT>& gts) {
  double gain = uni(r, 0.9, 1.15), gamma = uni(r, 1.0, 1.6), read = uni(r, 0.5, 1.5), shot = 0.0;
  switch (meta.scenario) {
    case Scenario::Noise:
      read = uni(r, 3, 9);
      shot = uni(r, 0.01, 0.04);
      break;
    case Scenario::Defocus:
      gaussian_blur(f, uni(r, 0.7, 2.2));
      break;
    case Scenario::Motion:
    {
      const double len = uni(r, 2, 9), ang = uni(r, 0, 180);
      motion_blur(f, len, ang);
    }
      break;
    case Scenario::LowExposure:
      gain = uni(r, 0.12, 0.3);
      read = uni(r, 1.0, 3.0);
      shot = 0.01;
      gamma = uni(r, 1.0, 2.2);
      break;
    case Scenario::HighExposure:
      gain = uni(r, 1.4, 2.8);
      break;
    case Scenario::LowContrast:
      read = uni(r, 0.7, 3.0);
      shot = uni(r, 0.0, 0.02);
      gamma = uni(r, 1.0, 2.2);
      break;
    case Scenario::Lighting: {
      const double ang = uni(r, 0, 2 * M_PI), lo = uni(r, 0.25, 0.6);
      const double c = detmath::cos(ang), s = detmath::sin(ang), diag = detmath::hypot(f.width, f.height);
      for (int y = 0; y < f.height; ++y)
        for (int x = 0; x < f.width; ++x) {
          const double t = 0.5 + (c * (x - f.width / 2.0) + s * (y - f.height / 2.0)) / diag;
          f.at(x, y) *= static_cast<float>(lo + (1 - lo) * std::clamp(t, 0.0, 1.0));
        }
      const int nspots = uint_(r, 2, 6);
      for (int i = 0; i < nspots; ++i) {
        double cx = uni(r, 0, f.width), cy = uni(r, 0, f.height);
        if (!gts.empty() && coin(r, 0.6)) {  // hot spot on a tag
          const auto& g = gts[uint_(r, 0, static_cast<int>(gts.size()) - 1)];
          cx = (g.corners[0][0] + g.corners[2][0]) / 2 + uni(r, -0.3, 0.3) * g.side_px;
          cy = (g.corners[0][1] + g.corners[2][1]) / 2 + uni(r, -0.3, 0.3) * g.side_px;
        }
        const double ss = loguni(r, 3, 40);
        const float sa = static_cast<float>(uni(r, 0.3, 1.6));
        add_gaussian_spot(f, cx, cy, ss, sa);
      }
      break;
    }
    default:
      break;
  }
  if (meta.scenario != Scenario::Defocus && coin(r, 0.5)) gaussian_blur(f, uni(r, 0.3, 0.6));  // optics MTF
  to_gray8(f, out, gain, gamma, read, shot, r);
  if (meta.jpeg_quality > 0) jpeg_roundtrip(out, meta.jpeg_quality);
}

void occlude(ImageF& f, Rng& r, std::vector<TagGT>& gts) {
  for (auto& g : gts) {
    if (!coin(r, 0.6)) continue;
    // Cover a random corner region of the tag (a robot bumper / game piece / arm).
    const int k = uint_(r, 0, 3);
    const double cx = g.corners[k][0], cy = g.corners[k][1];
    const double s = g.side_px * uni(r, 0.15, 0.5);
    const double ow = s * uni(r, 0.8, 2.0), oh = s * uni(r, 0.8, 2.0), oa = uni(r, 0, M_PI);
    const float og = static_cast<float>(uni(r, 0.05, 0.9));
    fill_polygon(f, rot_rect(cx, cy, ow, oh, oa), og);
    g.occluded = true;
  }
}

}  // namespace

void generate_dataset_frame(uint64_t seed, int index, Frame& out) { generate_dataset_frame(seed, index, out, 0, 0); }

void generate_dataset_frame(uint64_t seed, int index, Frame& out, int width, int height) {
  Rng r(seed * 0x9E3779B97F4A7C15ull + static_cast<uint64_t>(index) * 0xD1B54A32D192ED03ull + 12345);
  FrameMeta& m = out.meta;
  m = FrameMeta{};
  m.scenario = static_cast<Scenario>(index % static_cast<int>(Scenario::Count));
  m.lens = static_cast<Lens>(uint_(r, 0, 2));
  m.width = 1600;
  m.height = coin(r, 0.25) ? 1304 : 1200;
  if (width > 0 && height > 0) m.width = width, m.height = height;
  m.jpeg_quality = (m.scenario == Scenario::Jpeg) ? uint_(r, 60, 92) : 0;
  const Camera cam = make_camera(m.lens, m.width, m.height);
  ImageF f(m.width, m.height);
  background(f, r);
  const bool heavy = m.scenario == Scenario::Clutter;
  const int nclutter = heavy ? uint_(r, 60, 160) : uint_(r, 4, 20);
  add_clutter(f, cam, r, nclutter, heavy);
  out.gt.clear();
  // Size classes cycle per frame so every size bucket is populated evenly.
  const int sclass = (index / static_cast<int>(Scenario::Count)) % 4;
  double smin = 8, smax = 600;
  int ntags = uint_(r, 1, 8);
  switch (sclass) {
    case 0: smin = 8; smax = 24; ntags = uint_(r, 4, 8); break;
    case 1: smin = 20; smax = 80; ntags = uint_(r, 3, 8); break;
    case 2: smin = 60; smax = 250; ntags = uint_(r, 1, 5); break;
    default: smin = 150; smax = 600; ntags = uint_(r, 1, 3); break;
  }
  if (width > 0 && height > 0) {
    smax = std::min(smax, 0.45 * std::min(width, height));
    smin = std::min(smin, 0.5 * smax);
  }
  place_tags(f, cam, r, ntags, smin, smax, 80.0, m.scenario == Scenario::Occlusion, out.gt,
             m.scenario == Scenario::LowContrast);
  if (m.scenario == Scenario::Occlusion) occlude(f, r, out.gt);
  degrade_and_quantize(f, m, r, out.img, out.gt);
}

void render_background(ImageF& img, const Camera& cam, Rng& r, bool heavy) {
  background(img, r);
  const double scale = static_cast<double>(img.width) * img.height / (1600.0 * 1200.0);
  const int n = heavy ? uint_(r, 120, 200) : uint_(r, 15, 30);
  add_clutter(img, cam, r, static_cast<int>(n * scale + 0.5), heavy);
}

bool generate_bench_frame(const std::string& scene, uint64_t seed, int index, int width, int height, Frame& out) {
  Rng r(seed * 0x9E3779B97F4A7C15ull + static_cast<uint64_t>(index) * 0xD1B54A32D192ED03ull + 777);
  FrameMeta& m = out.meta;
  m = FrameMeta{};
  m.width = width;
  m.height = height;
  m.lens = Lens::Lens55;
  const Camera cam = make_camera(m.lens, width, height);
  ImageF f(width, height);
  background(f, r);
  out.gt.clear();
  if (scene == "typical") {
    m.scenario = Scenario::Clean;
    { const int nc = uint_(r, 15, 30); add_clutter(f, cam, r, nc, false); }
    const int nt = uint_(r, 3, 5);
    place_tags(f, cam, r, nt, 25, 220, 60, false, out.gt);
  } else if (scene == "clutter") {
    m.scenario = Scenario::Clutter;
    const int nc = uint_(r, 120, 200);
    add_clutter(f, cam, r, nc, true);
    const int nt = uint_(r, 6, 8);
    place_tags(f, cam, r, nt, 15, 200, 70, false, out.gt);
  } else if (scene == "far") {
    m.scenario = Scenario::Clean;
    { const int nc = uint_(r, 15, 30); add_clutter(f, cam, r, nc, false); }
    place_tags(f, cam, r, 8, 9, 22, 50, false, out.gt);
  } else if (scene == "empty") {
    m.scenario = Scenario::Clean;
    { const int nc = uint_(r, 15, 30); add_clutter(f, cam, r, nc, false); }
  } else if (scene == "noisy") {
    // Modelled on the real Orange Pi 5 cam1 frames (SPCA2630, dim room, MJPEG): under-exposed,
    // gamma-lifted shadows, strong sensor grain, then MJPEG compression. Most clusters reaching
    // quad fitting on such frames are noise, not tags. Own degradation (not degrade_and_quantize)
    // so the accuracy dataset's scenarios stay unchanged.
    m.scenario = Scenario::Noise;
    m.jpeg_quality = uint_(r, 70, 85);
    { const int nc = uint_(r, 15, 30); add_clutter(f, cam, r, nc, false); }
    const int nt = uint_(r, 3, 5);
    place_tags(f, cam, r, nt, 20, 200, 60, false, out.gt);
    if (coin(r, 0.5)) gaussian_blur(f, uni(r, 0.3, 0.6));  // optics MTF
    const double gain = uni(r, 0.2, 0.35), gamma = uni(r, 1.8, 2.2), read = uni(r, 1.5, 3.0), shot = uni(r, 0.008, 0.015);
    to_gray8(f, out.img, gain, gamma, read, shot, r);
    jpeg_roundtrip(out.img, m.jpeg_quality);
    return true;
  } else {
    return false;
  }
  degrade_and_quantize(f, m, r, out.img, out.gt);
  return true;
}

bool write_gt(const char* path, const Frame& f) {
  FILE* fp = std::fopen(path, "w");
  if (!fp) return false;
  std::fprintf(fp, "%s %s %d %d %d %zu\n", scenario_name(f.meta.scenario), lens_name(f.meta.lens), f.meta.width,
               f.meta.height, f.meta.jpeg_quality, f.gt.size());
  for (const auto& g : f.gt) {
    std::fprintf(fp, "%d %d %.6f %.4f %d %d", static_cast<int>(g.family), g.id, g.side_px, g.tilt_deg,
                 g.fully_visible ? 1 : 0, g.occluded ? 1 : 0);
    for (int k = 0; k < 4; ++k) std::fprintf(fp, " %.9f %.9f", g.corners[k][0], g.corners[k][1]);
    std::fprintf(fp, "\n");
  }
  std::fclose(fp);
  return true;
}

bool read_gt(const char* path, Frame& f) {
  FILE* fp = std::fopen(path, "r");
  if (!fp) return false;
  char sc[64], ln[64];
  size_t n = 0;
  if (std::fscanf(fp, "%63s %63s %d %d %d %zu", sc, ln, &f.meta.width, &f.meta.height, &f.meta.jpeg_quality, &n) != 6) {
    std::fclose(fp);
    return false;
  }
  f.meta.scenario = Scenario::Clean;
  for (int i = 0; i < static_cast<int>(Scenario::Count); ++i)
    if (std::strcmp(sc, scenario_name(static_cast<Scenario>(i))) == 0) f.meta.scenario = static_cast<Scenario>(i);
  for (int i = 0; i < static_cast<int>(Lens::Count); ++i)
    if (std::strcmp(ln, lens_name(static_cast<Lens>(i))) == 0) f.meta.lens = static_cast<Lens>(i);
  f.gt.resize(n);
  for (auto& g : f.gt) {
    int fam, fv, oc;
    if (std::fscanf(fp, "%d %d %lf %lf %d %d", &fam, &g.id, &g.side_px, &g.tilt_deg, &fv, &oc) != 6) break;
    g.family = static_cast<TagFamily>(fam);
    g.fully_visible = fv;
    g.occluded = oc;
    for (int k = 0; k < 4; ++k)
      if (std::fscanf(fp, "%lf %lf", &g.corners[k][0], &g.corners[k][1]) != 2) break;
  }
  std::fclose(fp);
  return true;
}

}  // namespace orion::synth
