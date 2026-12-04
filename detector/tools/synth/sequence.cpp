#include "sequence.h"

#include <algorithm>
#include <cmath>
#include <limits>

#include "dataset.h"
#include "detmath.h"
#include "prng.h"
#include "synth_impl.h"

namespace orion::synth {

namespace {

constexpr double kDeg = M_PI / 180.0;
constexpr double kBackgroundDist = 8.0;  // m, for translation parallax of the panorama

// 3x3 helpers (row-major).
using M3 = std::array<double, 9>;
M3 mul(const M3& a, const M3& b) {
  M3 r{};
  for (int i = 0; i < 3; ++i)
    for (int j = 0; j < 3; ++j) r[3 * i + j] = a[3 * i] * b[j] + a[3 * i + 1] * b[3 + j] + a[3 * i + 2] * b[6 + j];
  return r;
}
M3 transpose(const M3& a) { return {a[0], a[3], a[6], a[1], a[4], a[7], a[2], a[5], a[8]}; }
M3 rot_y(double a) {
  const double c = detmath::cos(a), s = detmath::sin(a);
  return {c, 0, s, 0, 1, 0, -s, 0, c};
}
M3 rot_x(double a) {
  const double c = detmath::cos(a), s = detmath::sin(a);
  return {1, 0, 0, 0, c, -s, 0, s, c};
}

}  // namespace

SequenceRenderer::SequenceRenderer(const SequenceSpec& spec) : spec_(spec) {
  Rng r(spec.seed * 0x9E3779B97F4A7C15ull + 0x5EC);
  cam_ = Camera::from_hfov(spec.width, spec.height, 70.0);
  const bool heavy = spec.scene == "clutter";

  // Background panorama: column = world azimuth * fx (full turn), rows = image rows + margin.
  const int pw = static_cast<int>(std::ceil(2 * M_PI * cam_.fx));
  pano_ = ImageF(pw, spec.height + 2 * pano_margin_);
  render_background(pano_, cam_, r, heavy);

  // World tags on a ring; unique ids.
  const int ntags = heavy ? 36 : 24;
  std::vector<int> ids;
  while (static_cast<int>(ids.size()) < ntags) {
    const int id = uint_(r, 0, 586);
    if (std::find(ids.begin(), ids.end(), id) == ids.end()) ids.push_back(id);
  }
  for (int i = 0; i < ntags; ++i) {
    TagSpec t;
    t.id = ids[static_cast<size_t>(i)];
    t.size = 0.1651;
    t.black = static_cast<float>(uni(r, 0.03, 0.12));
    t.white = static_cast<float>(uni(r, 0.6, 0.92));
    const double az = (i + uni(r, 0.1, 0.9)) * 2 * M_PI / ntags;  // spread around the ring
    const double rad = loguni(r, 2.0, 8.0);
    const double y = uni(r, -0.5, 0.35);
    const double face = uni(r, -50, 50) * kDeg, pitch = uni(r, -15, 15) * kDeg;
    // Tag frame: z into the tag (away from a camera looking at its front), y down.
    // A tag at azimuth az (world yaw; camera at yaw 0 looks along +z) faces the origin when its
    // z axis points along (sin az, 0, cos az).
    t.pose.R = mul(rot_y(az + face), rot_x(pitch));
    t.pose.t = {rad * detmath::sin(az), y, rad * detmath::cos(az)};
    tags_.push_back(t);
  }

  // Motion profile.
  const double ph1 = uni(r, 0, 2 * M_PI), ph2 = uni(r, 0, 2 * M_PI);
  const double yaw0 = uni(r, 0, 2 * M_PI);
  std::vector<int> bumps;
  for (int k = 0; k < 4; ++k) bumps.push_back(uint_(r, 5, std::max(6, spec.frames - 3)));
  traj_.resize(static_cast<size_t>(spec.frames));
  double x = 0, z = 0, yaw = yaw0;
  const double dt = 1.0 / spec.fps;
  for (int i = 0; i < spec.frames; ++i) {
    const double t = i * dt;
    double vx = 0, vz = 0, w = 0;
    if (spec.motion == "drive") {
      vx = 4.0 * detmath::sin(2 * M_PI * t / 2.0 + ph1);
      vz = 1.5 * detmath::cos(2 * M_PI * t / 2.0 + ph1);
      w = 60 * kDeg * detmath::sin(2 * M_PI * t / 1.3 + ph2);
    } else if (spec.motion == "spin") {
      vx = 0.5 * detmath::sin(ph1 + t);
      w = 720 * kDeg * detmath::sin(2 * M_PI * t / 2.0 + ph2);
    } else if (spec.motion == "mixed") {
      vx = 3.0 * detmath::sin(2 * M_PI * t / 1.7 + ph1);
      vz = 1.0 * detmath::cos(2 * M_PI * t / 2.3 + ph2);
      w = 450 * kDeg * detmath::sin(2 * M_PI * t / 1.1 + ph2);
    }
    CamState& c = traj_[static_cast<size_t>(i)];
    c.x = x, c.z = z, c.yaw = yaw, c.yaw_rate = w, c.vx = vx;
    if (spec.motion == "mixed")
      for (int b : bumps)
        if (i == b || i == b + 1) c.jitter = (i == b ? 6.0 : -4.0);
    // Integrate in the robot frame (vx sideways, vz forward relative to the current heading).
    x += (vx * detmath::cos(yaw) + vz * detmath::sin(yaw)) * dt;
    z += (-vx * detmath::sin(yaw) + vz * detmath::cos(yaw)) * dt;
    yaw += w * dt;
  }
  // Keep away from the tag ring (positions stay within ~1.5 m of the start).
  occluder_ = coin(r, 0.5);
  occ_w_ = uni(r, 30, 140);
  occ_v_ = uni(r, -1500, 1500);  // px / s
  occ_x0_ = uni(r, 0, spec.width);
  occ_val_ = static_cast<float>(uni(r, 0.05, 0.4));
  gain_ = uni(r, 0.95, 1.1);
  gamma_ = uni(r, 1.1, 1.5);
}

int64_t SequenceRenderer::timestamp_us(int i) const {
  return 1000000 + static_cast<int64_t>(std::llround(i * 1e6 / spec_.fps));
}

void SequenceRenderer::render(int i, Gray8& out, std::vector<TagGT>* gt) const {
  const CamState& c = traj_[static_cast<size_t>(std::clamp(i, 0, spec_.frames - 1))];
  const int W = spec_.width, H = spec_.height;
  ImageF f(W, H);
  // Background from the panorama (bilinear).
  const double pw = pano_.width;
  const double shift = -c.x / kBackgroundDist;  // parallax of sideways motion (approx.)
  std::vector<double> col(static_cast<size_t>(W));
  for (int u = 0; u < W; ++u) {
    double th = c.yaw + detmath::atan2(u - cam_.cx, cam_.fx) + shift;
    double pc = th * cam_.fx;
    pc -= std::floor(pc / pw) * pw;
    col[static_cast<size_t>(u)] = pc;
  }
  for (int v = 0; v < H; ++v) {
    const double pr = v + pano_margin_ + c.jitter;
    const int r0 = std::clamp(static_cast<int>(std::floor(pr)), 0, pano_.height - 2);
    const double fr = pr - r0;
    for (int u = 0; u < W; ++u) {
      const double pc = col[static_cast<size_t>(u)];
      const int c0 = static_cast<int>(pc) % pano_.width, c1 = (c0 + 1) % pano_.width;
      const double fc = pc - std::floor(pc);
      const double a = pano_.at(c0, r0) * (1 - fc) + pano_.at(c1, r0) * fc;
      const double b = pano_.at(c0, r0 + 1) * (1 - fc) + pano_.at(c1, r0 + 1) * fc;
      f.at(u, v) = static_cast<float>(a * (1 - fr) + b * fr);
    }
  }
  // Tags, far to near. Camera-to-world rotation: yaw about +y.
  const M3 Rc = rot_y(c.yaw), RcT = transpose(Rc);
  struct Item {
    double dist;
    TagSpec spec;
  };
  std::vector<Item> items;
  for (const TagSpec& tw : tags_) {
    TagSpec t = tw;
    const double d[3] = {tw.pose.t[0] - c.x, tw.pose.t[1], tw.pose.t[2] - c.z};
    t.pose.R = mul(RcT, tw.pose.R);
    for (int k = 0; k < 3; ++k) t.pose.t[k] = RcT[3 * k] * d[0] + RcT[3 * k + 1] * d[1] + RcT[3 * k + 2] * d[2];
    if (t.pose.t[2] < 0.3) continue;
    // Front-facing: tag normal (z axis, into the tag) roughly along the viewing ray.
    const double nx = t.pose.R[2], ny = t.pose.R[5], nz = t.pose.R[8];
    const double dn = (nx * t.pose.t[0] + ny * t.pose.t[1] + nz * t.pose.t[2]) /
                      std::sqrt(t.pose.t[0] * t.pose.t[0] + t.pose.t[1] * t.pose.t[1] + t.pose.t[2] * t.pose.t[2]);
    if (dn < 0.26) continue;  // > 75 deg from frontal
    items.push_back({t.pose.t[2], t});
  }
  std::sort(items.begin(), items.end(), [](const Item& a, const Item& b) { return a.dist > b.dist; });
  if (gt) gt->clear();
  for (const Item& it : items) {
    TagGT g;
    if (render_tag(f, cam_, it.spec, g, 8) && gt) gt->push_back(g);
  }
  // Occluder sweeping across.
  if (occluder_) {
    const double t = i / spec_.fps;
    double x = occ_x0_ + occ_v_ * t;
    const double span = W + 2 * occ_w_;
    x = std::fmod(x + occ_w_, span);
    if (x < 0) x += span;
    x -= occ_w_;
    fill_polygon(f, {{x, -1.0}, {x + occ_w_, -1.0}, {x + occ_w_ + 40, H + 1.0}, {x + 40, H + 1.0}}, occ_val_);
  }
  // Motion blur from the image motion during the exposure (horizontal: yaw + sideways parallax
  // of a point at ~4 m; vertical: bumps).
  const double hx = (cam_.fx * c.yaw_rate + cam_.fx * c.vx / 4.0) * spec_.exposure_s;
  const double hy = c.jitter * 0.3;
  const double len = std::sqrt(hx * hx + hy * hy);
  if (len > 0.5) motion_blur(f, len, detmath::atan2(hy, hx) / kDeg);
  Rng nr(spec_.seed * 0xD1B54A32D192ED03ull + static_cast<uint64_t>(i) * 0x9E3779B97F4A7C15ull + 99);
  out = Gray8(W, H);
  to_gray8(f, out, gain_, gamma_, 1.5, 0.01, nr);
}

void SequenceRenderer::hints(int i, const HintSpec& hs, int ref_frame, std::vector<TagHint>& out) const {
  out.clear();
  const int n = spec_.frames;
  i = std::clamp(i, 0, n - 1);
  if (hs.mode == "garbage") {
    // Junk a broken caller could send: random boxes anywhere (also far off-image), real and unknown
    // ids, duplicates, degenerate / huge / non-finite corners and uncertainties.
    Rng g(spec_.seed * 0x94D049BB133111EBull + static_cast<uint64_t>(i) * 0xBF58476D1CE4E5B9ull + 0x6A7B);
    const int m = uint_(g, 0, 300);
    const double W = spec_.width, H = spec_.height;
    for (int k = 0; k < m; ++k) {
      TagHint h;
      h.id = coin(g, 0.5) ? tags_[static_cast<size_t>(uint_(g, 0, static_cast<int>(tags_.size()) - 1))].id
                          : uint_(g, -5, 600);
      const double cx = uni(g, -W, 2 * W), cy = uni(g, -H, 2 * H), sz = loguni(g, 0.5, 2000);
      for (int c = 0; c < 4; ++c) {
        h.corners[c][0] = cx + uni(g, -sz, sz);
        h.corners[c][1] = cy + uni(g, -sz, sz);
      }
      switch (uint_(g, 0, 9)) {
        case 0: h.corners[uint_(g, 0, 3)][0] = std::numeric_limits<double>::quiet_NaN(); break;
        case 1: h.corners[uint_(g, 0, 3)][1] = std::numeric_limits<double>::infinity(); break;
        case 2: h.corners[uint_(g, 0, 3)][0] = 1e12; break;
        case 3: for (auto& c : h.corners) c[0] = cx, c[1] = cy; break;  // degenerate
        default: break;
      }
      switch (uint_(g, 0, 7)) {
        case 0: h.uncertainty_px = std::numeric_limits<float>::quiet_NaN(); break;
        case 1: h.uncertainty_px = -5.0f; break;
        case 2: h.uncertainty_px = 1e30f; break;
        default: h.uncertainty_px = static_cast<float>(loguni(g, 0.1, 500)); break;
      }
      out.push_back(h);
    }
    return;
  }
  if (hs.mode != "pose" && hs.mode != "gyro") return;
  const int ref = hs.mode == "gyro" ? std::clamp(ref_frame, 0, n - 1) : i;
  // Constant bias of this sequence; timing error per (reference) frame.
  Rng br(spec_.seed * 0x2545F4914F6CDD1Dull + 0xB1A5);
  const double bdir = uni(br, 0, 2 * M_PI);
  const double ysign = coin(br, 0.5) ? 1.0 : -1.0;
  Rng jr(spec_.seed * 0x9E3779B97F4A7C15ull + static_cast<uint64_t>(ref) * 0xD1B54A32D192ED03ull + 0x717);
  const double jit = uni(jr, -hs.time_jitter_s, hs.time_jitter_s);
  // Pose of the reference frame evaluated at the wrong time (linear in the frame's velocities).
  const CamState& r = traj_[static_cast<size_t>(ref)];
  // World velocity of frame ref from the trajectory itself (forward difference).
  const CamState& r1 = traj_[static_cast<size_t>(std::min(ref + 1, n - 1))];
  const CamState& r0 = traj_[static_cast<size_t>(std::max(ref - 1, 0))];
  const double span = std::max(1, std::min(ref + 1, n - 1) - std::max(ref - 1, 0)) / spec_.fps;
  double x = r.x + (r1.x - r0.x) / span * jit + hs.pos_bias_m * detmath::cos(bdir);
  double z = r.z + (r1.z - r0.z) / span * jit + hs.pos_bias_m * detmath::sin(bdir);
  double yaw = r.yaw + r.yaw_rate * jit + ysign * hs.yaw_bias_deg * kDeg;
  if (ref != i) yaw += traj_[static_cast<size_t>(i)].yaw - r.yaw;  // gyro: true yaw change
  const M3 RcT = transpose(rot_y(yaw));
  const double W = spec_.width, H = spec_.height;
  for (const TagSpec& tw : tags_) {
    if (hs.unmapped_every > 0 && tw.id % hs.unmapped_every == 0) continue;  // not in the layout
    Pose p;
    const double d[3] = {tw.pose.t[0] - x, tw.pose.t[1], tw.pose.t[2] - z};
    p.R = mul(RcT, tw.pose.R);
    for (int k = 0; k < 3; ++k) p.t[k] = RcT[3 * k] * d[0] + RcT[3 * k + 1] * d[1] + RcT[3 * k + 2] * d[2];
    if (p.t[2] < 0.3) continue;
    const double nx = p.R[2], ny = p.R[5], nz = p.R[8];
    const double dn = (nx * p.t[0] + ny * p.t[1] + nz * p.t[2]) /
                      std::sqrt(p.t[0] * p.t[0] + p.t[1] * p.t[1] + p.t[2] * p.t[2]);
    if (dn < 0.26) continue;
    TagHint h;
    h.id = tw.id;
    const double half = tw.size / 2;
    const double tc[4][2] = {{-half, half}, {half, half}, {half, -half}, {-half, -half}};
    bool ok = true;
    double x0 = 1e300, y0 = 1e300, x1 = -1e300, y1 = -1e300;
    for (int k = 0; k < 4 && ok; ++k) {
      ok = detail::project_plane_point(cam_, p, tc[k][0], tc[k][1], h.corners[k][0], h.corners[k][1]);
      x0 = std::min(x0, h.corners[k][0]), x1 = std::max(x1, h.corners[k][0]);
      y0 = std::min(y0, h.corners[k][1]), y1 = std::max(y1, h.corners[k][1]);
    }
    if (!ok || x1 < -W || x0 > 2 * W || y1 < -H || y0 > 2 * H) continue;
    const double dist = std::sqrt(p.t[0] * p.t[0] + p.t[2] * p.t[2]);
    h.uncertainty_px = static_cast<float>(cam_.fx * (hs.claim_pos_m / dist + hs.claim_yaw_deg * kDeg) + 2.0);
    out.push_back(h);
  }
  if (hs.wrong_ids && out.size() > 1) {
    const int first = out[0].id;
    for (size_t k = 0; k + 1 < out.size(); ++k) out[k].id = out[k + 1].id;
    out.back().id = first;
  }
}

}  // namespace orion::synth
