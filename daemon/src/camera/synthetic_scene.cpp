#include "camera/synthetic_scene.h"

#include <algorithm>
#include <cmath>
#include <cstring>
#include <memory>
#include <mutex>

#include "orion/tag_family.h"

namespace orion {

CameraModel synthetic_camera_model(int w, int h) {
  // ~70° horizontal FOV wide-angle lens with moderate barrel distortion, principal point off-centre.
  std::vector<double> K = {1150.0 * w / 1600.0, 0, w / 2.0 + 3.5, 0, 1150.0 * w / 1600.0, h / 2.0 - 2.5, 0, 0, 1};
  std::vector<double> d = {-0.08, 0.06, 0.0005, -0.0003, -0.012};
  return CameraModel::from(K, d, w, h);
}

Pose3 synthetic_robot_pose(const SceneParams& p, int k) {
  const double t = double(k) / double(std::max(1, p.frames));
  const double w = 2 * M_PI * t;
  if (p.scene == "static") return {rot_z(M_PI), {7.5, 3.86, 0}};
  if (p.scene == "far") return {rot_z(M_PI + 0.15), {12.5 + 0.2 * std::sin(w), 3.0, 0}};
  if (p.scene == "sweep") {
    // Temporal-tracking test motion: drive sideways across the hub face while turning hard, so
    // tags slide across the image, enter and leave the view on both sides, and change scale.
    const double x = 7.4 + 0.9 * std::sin(2 * w);
    const double y = 3.86 + 2.4 * std::sin(w);
    const double yaw = M_PI + 0.75 * std::sin(w + 0.6);
    return {rot_z(yaw), {x, y, 0}};
  }
  // "field": drive an ellipse 2-3.5 m in front of the blue hub face (tags 19/20 at x=5.23),
  // turning while moving.
  const double x = 7.7 + 0.8 * std::sin(w);
  const double y = 3.86 + 1.0 * std::sin(2 * w);
  const double yaw = M_PI + 0.22 * std::sin(w + 1.0);
  return {rot_z(yaw), {x, y, 0}};
}

std::vector<uint8_t> make_scene_background(const SceneParams& p) {
  std::vector<uint8_t> bg = make_background(p.width, p.height, p.seed);
  if (p.scene != "clutter") return bg;
  // "clutter": a busy pit / stands background full of high-contrast edges, rectangles, checker
  // patches and dark squares with light borders (tag-like quads that do not decode), which is
  // what makes full-frame quad detection expensive.
  uint32_t r = p.seed * 2654435761u + 12345u;
  auto rnd = [&](int lo, int hi) {
    r = r * 1664525u + 1013904223u;
    return lo + int((r >> 8) % uint32_t(std::max(1, hi - lo)));
  };
  const int w = p.width, h = p.height;
  auto fill = [&](int x0, int y0, int x1, int y1, int v) {
    for (int y = std::max(0, y0); y < std::min(h, y1); ++y)
      for (int x = std::max(0, x0); x < std::min(w, x1); ++x) bg[size_t(y) * size_t(w) + size_t(x)] = uint8_t(v);
  };
  const int scale = std::max(1, w / 400);
  for (int i = 0; i < 260; ++i) {   // rectangles of all sizes
    int x = rnd(0, w), y = rnd(0, h), rw = rnd(4, 60) * scale, rh = rnd(4, 60) * scale;
    fill(x, y, x + rw, y + rh, rnd(0, 2) ? rnd(10, 60) : rnd(190, 250));
  }
  for (int i = 0; i < 40; ++i) {    // checker patches
    int x = rnd(0, w), y = rnd(0, h), c = rnd(3, 10) * scale, n = rnd(3, 8);
    for (int a = 0; a < n; ++a)
      for (int b = 0; b < n; ++b) fill(x + a * c, y + b * c, x + (a + 1) * c, y + (b + 1) * c, (a + b) % 2 ? 20 : 235);
  }
  for (int i = 0; i < 120; ++i) {   // tag-like: dark square, light border, random interior
    int x = rnd(0, w), y = rnd(0, h), s = rnd(8, 40) * scale;
    fill(x - s / 4, y - s / 4, x + s + s / 4, y + s + s / 4, 230);
    fill(x, y, x + s, y + s, 25);
    int c = std::max(1, s / 8);
    for (int k = 0; k < 10; ++k) {
      int a = rnd(1, 7), b = rnd(1, 7);
      fill(x + a * c, y + b * c, x + (a + 1) * c, y + (b + 1) * c, 225);
    }
  }
  return bg;
}

std::vector<uint8_t> make_background(int w, int h, uint32_t seed) {
  std::vector<uint8_t> bg(size_t(w) * size_t(h) + 64);
  const double ph = seed * 0.37;
  for (int y = 0; y < h; ++y)
    for (int x = 0; x < w; ++x) {
      double v = 105 + 30 * std::sin(x * 0.004 + ph) * std::cos(y * 0.006 - ph) + 20.0 * y / h +
                 12 * std::sin((x + 2 * y) * 0.013 + ph);
      bg[size_t(y) * size_t(w) + size_t(x)] = uint8_t(std::clamp(v, 0.0, 255.0));
    }
  return bg;
}

namespace {

struct TagDraw {
  Pose3 field_T_tag;
  Pose3 tag_T_field;
  int grid = 8;
  std::vector<uint8_t> cells;
  int x0, y0, x1, y1;   // pixel bbox (inclusive-exclusive)
};

constexpr uint8_t kBlack = 25, kWhite = 225;

// Precomputed undistorted rays (OpenCV normalized coords) at pixel centres, per resolution.
struct RayMap {
  int w = 0, h = 0;
  std::vector<float> xy;   // 2 per pixel
};

std::shared_ptr<const RayMap> ray_map(const CameraModel& cam) {
  static std::mutex mu;
  static std::vector<std::pair<CameraModel, std::shared_ptr<const RayMap>>> cache;
  std::lock_guard lk(mu);
  for (const auto& [m, r] : cache)
    if (m.width == cam.width && m.height == cam.height && m.fx == cam.fx && m.fy == cam.fy && m.cx == cam.cx &&
        m.cy == cam.cy && m.d == cam.d)
      return r;
  auto rm = std::make_shared<RayMap>();
  rm->w = cam.width;
  rm->h = cam.height;
  rm->xy.resize(size_t(rm->w) * size_t(rm->h) * 2);
  for (int y = 0; y < rm->h; ++y)
    for (int x = 0; x < rm->w; ++x) {
      double xn, yn;
      cam.undistort_normalized(x, y, xn, yn);
      rm->xy[(size_t(y) * size_t(rm->w) + size_t(x)) * 2] = float(xn);
      rm->xy[(size_t(y) * size_t(rm->w) + size_t(x)) * 2 + 1] = float(yn);
    }
  if (cache.size() > 4) cache.erase(cache.begin());
  cache.emplace_back(cam, rm);
  return rm;
}

// Shade one ray (camera WPILib direction in field frame from origin O). Returns <0 for no hit.
double shade(const std::vector<TagDraw>& tags, const Vec3& O, const Vec3& D, double tag_size) {
  double best_l = 1e30;
  double val = -1;
  const double cell = tag_size / 8.0;   // FRC size is the black square (8 cells for 36h11)
  for (const auto& t : tags) {
    const double cs = tag_size / double(t.grid);
    Vec3 o = t.tag_T_field * O;
    Vec3 d = t.tag_T_field.R * D;
    if (d.x >= -1e-12) continue;   // parallel or hitting the back
    double l = -o.x / d.x;
    if (l <= 0 || l >= best_l) continue;
    Vec3 p = o + d * l;
    // Face coordinates: col from viewer-left edge (+y is viewer-right), row from top (+z up).
    double u = (p.y + tag_size / 2) / cs;
    double v = (tag_size / 2 - p.z) / cs;
    double margin = 1.0 * cell / cs;   // one-cell white quiet zone
    if (u < -margin || v < -margin || u >= t.grid + margin || v >= t.grid + margin) continue;
    best_l = l;
    if (u < 0 || v < 0 || u >= t.grid || v >= t.grid) {
      val = kWhite;
    } else {
      int cu = int(u), cv = int(v);
      val = t.cells[size_t(cv) * size_t(t.grid) + size_t(cu)] ? kWhite : kBlack;
    }
  }
  return val;
}

void render_tags(const std::vector<TagDraw>& tags, double tag_size, const CameraModel& cam, const Pose3& field_T_cam,
                 int ss, std::vector<uint8_t>& out, const std::vector<uint8_t>* bg) {
  auto rmp = ray_map(cam);
  const RayMap& rm = *rmp;
  const int w = cam.width, h = cam.height;
  const Mat3 R = field_T_cam.R * kCvToWpiCam;   // cv camera ray -> field
  const Vec3 O = field_T_cam.t;
  std::vector<uint8_t> done(size_t(w) * size_t(h), 0);
  for (const auto& t : tags) {
    for (int y = t.y0; y < t.y1; ++y)
      for (int x = t.x0; x < t.x1; ++x) {
        size_t idx = size_t(y) * size_t(w) + size_t(x);
        if (done[idx]) continue;
        done[idx] = 1;
        // Local ray Jacobian from neighbouring pixel centres.
        int xr = std::min(x + 1, w - 1), xl = std::max(x - 1, 0), yd = std::min(y + 1, h - 1), yu = std::max(y - 1, 0);
        const float* c = &rm.xy[idx * 2];
        double jx0 = (rm.xy[(size_t(y) * w + xr) * 2] - rm.xy[(size_t(y) * w + xl) * 2]) / double(xr - xl);
        double jx1 = (rm.xy[(size_t(y) * w + xr) * 2 + 1] - rm.xy[(size_t(y) * w + xl) * 2 + 1]) / double(xr - xl);
        double jy0 = (rm.xy[(size_t(yd) * w + x) * 2] - rm.xy[(size_t(yu) * w + x) * 2]) / double(yd - yu);
        double jy1 = (rm.xy[(size_t(yd) * w + x) * 2 + 1] - rm.xy[(size_t(yu) * w + x) * 2 + 1]) / double(yd - yu);
        double sum = 0;
        int hits = 0;
        const double base = bg ? (*bg)[idx] : 128.0;
        for (int sy = 0; sy < ss; ++sy)
          for (int sx = 0; sx < ss; ++sx) {
            double dx = (sx + 0.5) / ss - 0.5, dy = (sy + 0.5) / ss - 0.5;
            double xn = c[0] + dx * jx0 + dy * jy0;
            double yn = c[1] + dx * jx1 + dy * jy1;
            Vec3 D = R * Vec3{xn, yn, 1.0};
            double v = shade(tags, O, D, tag_size);
            if (v >= 0) {
              sum += v;
              ++hits;
            } else {
              sum += base;
            }
          }
        if (hits) out[idx] = uint8_t(std::clamp(sum / (ss * ss) + 0.5, 0.0, 255.0));
      }
  }
}

bool project_bbox(const CameraModel& cam, const Pose3& cam_T_field_wpi, const Pose3& field_T_tag, double ext,
                  int& x0, int& y0, int& x1, int& y1) {
  double minx = 1e9, miny = 1e9, maxx = -1e9, maxy = -1e9;
  for (int i = 0; i < 4; ++i) {
    double sy = (i & 1) ? ext : -ext, sz = (i & 2) ? ext : -ext;
    Vec3 pw = cam_T_field_wpi * (field_T_tag * Vec3{0, sy, sz});
    Vec3 pc = kCvToWpiCam.transposed() * pw;
    if (pc.z < 0.05) return false;
    double u, v;
    cam.distort_project(pc.x / pc.z, pc.y / pc.z, u, v);
    if (!std::isfinite(u) || !std::isfinite(v)) return false;
    minx = std::min(minx, u); maxx = std::max(maxx, u);
    miny = std::min(miny, v); maxy = std::max(maxy, v);
  }
  x0 = std::max(0, int(std::floor(minx)) - 3);
  y0 = std::max(0, int(std::floor(miny)) - 3);
  x1 = std::min(cam.width, int(std::ceil(maxx)) + 4);
  y1 = std::min(cam.height, int(std::ceil(maxy)) + 4);
  return x1 > x0 && y1 > y0 && (x1 - x0) < cam.width && (y1 - y0) < cam.height;
}

void add_noise(std::vector<uint8_t>& img, size_t n, double sigma, uint32_t seed) {
  if (sigma <= 0) return;
  uint32_t s = seed * 2654435761u + 12345u;
  auto rnd = [&] {
    s ^= s << 13;
    s ^= s >> 17;
    s ^= s << 5;
    return s;
  };
  // Sum of 4 uniforms ~ Gaussian; scaled to sigma.
  const double k = sigma / std::sqrt(4.0 / 12.0) / 256.0;
  for (size_t i = 0; i < n; ++i) {
    uint32_t r = rnd();
    double g = double((r & 0xff) + ((r >> 8) & 0xff) + ((r >> 16) & 0xff) + (r >> 24)) - 4 * 127.5;
    int v = int(img[i] + g * k + 0.5);
    img[i] = uint8_t(std::clamp(v, 0, 255));
  }
}

}  // namespace

void render_scene(const SceneParams& p, const CameraModel& cam, const FieldLayout& layout, const Pose3& field_T_cam,
                  int frame_index, std::vector<uint8_t>& out, const std::vector<uint8_t>& background) {
  const size_t n = size_t(cam.width) * size_t(cam.height);
  out.resize(n + 64);
  std::memcpy(out.data(), background.data(), n);
  std::fill(out.begin() + long(n), out.end(), 0);
  std::vector<TagDraw> tags;
  if (p.scene != "empty") {
    const Pose3 cam_T_field = field_T_cam.inverse();
    const double ext = p.tag_size_m / 8.0 * 5.0;   // half extent incl. quiet zone
    for (const auto& ft : layout.tags) {
      Vec3 to_cam = field_T_cam.t - ft.pose.t;
      if (to_cam.dot(ft.pose.R.col(0)) <= 0.05) continue;   // facing away
      if (to_cam.norm() > 20) continue;
      TagDraw d;
      if (!project_bbox(cam, cam_T_field, ft.pose, ext, d.x0, d.y0, d.x1, d.y1)) continue;
      if (!tag_cells(p.family, ft.id, d.grid, d.cells)) continue;
      d.field_T_tag = ft.pose;
      d.tag_T_field = ft.pose.inverse();
      tags.push_back(std::move(d));
    }
  }
  render_tags(tags, p.tag_size_m, cam, field_T_cam, p.supersample, out, &background);
  add_noise(out, n, p.noise_sigma, p.seed * 7919u + uint32_t(frame_index));
}

void render_single_tag(int id, double tag_size, const CameraModel& cam, const Pose3& cam_T_tag,
                       std::vector<uint8_t>& out, int ss) {
  const size_t n = size_t(cam.width) * size_t(cam.height);
  out.assign(n + 64, 128);
  TagDraw d;
  Pose3 ident;
  if (!project_bbox(cam, ident, cam_T_tag, tag_size / 8.0 * 5.0, d.x0, d.y0, d.x1, d.y1)) return;
  if (!tag_cells(TagFamily::Tag36h11, id, d.grid, d.cells)) return;
  d.field_T_tag = cam_T_tag;
  d.tag_T_field = cam_T_tag.inverse();
  std::vector<TagDraw> tags{std::move(d)};
  render_tags(tags, tag_size, cam, ident, ss, out, nullptr);
}

}  // namespace orion
