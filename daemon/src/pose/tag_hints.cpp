#include "pose/tag_hints.h"

#include <algorithm>
#include <cmath>

namespace orion {

void TagHintProjector::configure(const CameraModel* model, const FieldLayout* layout, double tag_size_m) {
  model_ = model;
  layout_ = layout;
  tag_size_ = tag_size_m;
  tags_.clear();
  if (!model || !layout) return;
  const double h = tag_size_m / 2.0;
  // Detector corner order (same object points as the pose solver / ippe_square).
  const Vec3 corner_cv[4] = {{-h, h, 0}, {h, h, 0}, {h, -h, 0}, {-h, -h, 0}};
  tags_.reserve(layout->tags.size());
  for (const auto& ft : layout->tags) {
    TagGeom g;
    g.id = ft.id;
    for (int i = 0; i < 4; ++i) g.corners[i] = ft.pose * (kCvToWpiTag * corner_cv[i]);
    g.center = ft.pose.t;
    g.normal = ft.pose.R.col(0);   // WPILib tag frame: +x out of the visible face
    tags_.push_back(g);
  }
  // Largest undistorted normalized radius of the image border (corners and edge midpoints).
  double r = 0;
  const double W = std::max(1, model->width), H = std::max(1, model->height);
  const double pts[8][2] = {{0, 0}, {W, 0}, {0, H}, {W, H}, {W / 2, 0}, {W / 2, H}, {0, H / 2}, {W, H / 2}};
  for (const auto& p : pts) {
    double x, y;
    model->undistort_normalized(p[0], p[1], x, y);
    if (std::isfinite(x) && std::isfinite(y)) r = std::max(r, std::hypot(x, y));
  }
  img_r_ = r > 0 ? r : 1.0;
  max_r_ = 1.3 * img_r_;
}

int TagHintProjector::project(const Pose3& field_T_camera, const HintParams& p, const int* allowed, size_t n_allowed,
                              TagHint* out, int cap, HintStats* stats) const {
  if (!configured() || cap <= 0) return 0;
  HintStats st;
  const CameraModel& m = *model_;
  // field -> OpenCV optical camera frame.
  const Pose3 field_T_cvcam{field_T_camera.R * kCvToWpiCam, field_T_camera.t};
  const Pose3 cvcam_T_field = field_T_cvcam.inverse();
  const double f = m.focal();
  const double W = m.width, H = m.height;
  const double grow = p.margin_frac * W;
  const double cos_max = std::cos(p.max_incidence_deg * M_PI / 180.0);
  const double max_r2 = max_r_ * max_r_, img_r2 = img_r_ * img_r_;
  const Vec3 cam_c = field_T_camera.t;
  int n = 0;
  for (const TagGeom& g : tags_) {
    if (n_allowed > 0 && std::find(allowed, allowed + n_allowed, g.id) == allowed + n_allowed) continue;
    ++st.considered;
    // Facing: angle between the face normal and the tag->camera direction.
    const Vec3 to_cam = cam_c - g.center;
    const double dist = to_cam.norm();
    if (!(dist > 1e-6) || to_cam.dot(g.normal) <= cos_max * dist) {
      ++st.facing_away;
      continue;
    }
    TagHint h;
    h.id = g.id;
    bool ok = true;
    int why = 0;   // 1 behind, 2 distortion
    for (int i = 0; i < 4 && ok; ++i) {
      const Vec3 c = cvcam_T_field * g.corners[i];
      if (!(c.z > p.min_depth_m)) {
        ok = false;
        why = 1;
        break;
      }
      const double x = c.x / c.z, y = c.y / c.z;
      const double r2 = x * x + y * y;
      if (!(r2 <= max_r2)) {
        ok = false;
        why = 2;
        break;
      }
      m.distort_project(x, y, h.corners[i][0], h.corners[i][1]);
      if (r2 > img_r2) {
        // Outside the calibrated area: high-order distortion may fold back. Trust it only if
        // it round-trips.
        double xu, yu;
        m.undistort_normalized(h.corners[i][0], h.corners[i][1], xu, yu);
        if (!(std::fabs(xu - x) + std::fabs(yu - y) < 1e-4 * (1.0 + std::sqrt(r2)))) {
          ok = false;
          why = 2;
        }
      }
    }
    if (!ok) {
      (why == 1 ? st.behind : st.distortion)++;
      continue;
    }
    double x0 = h.corners[0][0], x1 = x0, y0 = h.corners[0][1], y1 = y0, min_side = 1e30;
    for (int i = 0; i < 4; ++i) {
      const int j = (i + 1) & 3;
      x0 = std::min(x0, h.corners[i][0]);
      x1 = std::max(x1, h.corners[i][0]);
      y0 = std::min(y0, h.corners[i][1]);
      y1 = std::max(y1, h.corners[i][1]);
      min_side = std::min(min_side, std::hypot(h.corners[j][0] - h.corners[i][0], h.corners[j][1] - h.corners[i][1]));
    }
    if (x1 < -grow || y1 < -grow || x0 > W + grow || y0 > H + grow) {
      ++st.outside;
      continue;
    }
    if (!(min_side >= p.min_side_px)) {
      ++st.too_small;
      continue;
    }
    const double a = p.pos_sigma_m / dist, b = p.yaw_sigma_rad;
    const double u = f * std::sqrt(a * a + b * b);
    h.uncertainty_px = std::clamp(float(u), p.min_uncertainty_px, p.max_uncertainty_px);
    if (!std::isfinite(h.uncertainty_px)) h.uncertainty_px = p.max_uncertainty_px;
    if (n < cap) out[n++] = h;
  }
  if (stats) *stats = st;
  return n;
}

}  // namespace orion
