#include <algorithm>
#include <cmath>

#include "backend.h"

namespace orion::detail {

namespace {

// Orientation of triplet (p, q, r): >0 counter-clockwise, <0 clockwise, 0 collinear.
double orient(const double* p, const double* q, const double* r) {
  return (q[0] - p[0]) * (r[1] - p[1]) - (q[1] - p[1]) * (r[0] - p[0]);
}

bool on_segment(const double* p, const double* q, const double* r) {
  return std::min(p[0], r[0]) <= q[0] && q[0] <= std::max(p[0], r[0]) &&
         std::min(p[1], r[1]) <= q[1] && q[1] <= std::max(p[1], r[1]);
}

bool segments_intersect(const double* p1, const double* p2, const double* q1, const double* q2) {
  const double o1 = orient(p1, p2, q1), o2 = orient(p1, p2, q2);
  const double o3 = orient(q1, q2, p1), o4 = orient(q1, q2, p2);
  if (((o1 > 0 && o2 < 0) || (o1 < 0 && o2 > 0)) && ((o3 > 0 && o4 < 0) || (o3 < 0 && o4 > 0)))
    return true;
  if (o1 == 0 && on_segment(p1, q1, p2)) return true;
  if (o2 == 0 && on_segment(p1, q2, p2)) return true;
  if (o3 == 0 && on_segment(q1, p1, q2)) return true;
  if (o4 == 0 && on_segment(q1, p2, q2)) return true;
  return false;
}

// Even-odd point in polygon test.
bool point_in_quad(const double q[4][2], const double* p) {
  bool inside = false;
  for (int i = 0, j = 3; i < 4; j = i++) {
    if ((q[i][1] > p[1]) != (q[j][1] > p[1])) {
      const double x = q[j][0] + (p[1] - q[j][1]) * (q[i][0] - q[j][0]) / (q[i][1] - q[j][1]);
      if (p[0] < x) inside = !inside;
    }
  }
  return inside;
}

}  // namespace

bool quads_overlap(const double a[4][2], const double b[4][2]) {
  for (int i = 0; i < 4; ++i)
    for (int j = 0; j < 4; ++j)
      if (segments_intersect(a[i], a[(i + 1) & 3], b[j], b[(j + 1) & 3])) return true;
  return point_in_quad(a, b[0]) || point_in_quad(b, a[0]);
}

bool prefer_detection(const Detection& a, const Detection& b) {
  if (a.hamming != b.hamming) return a.hamming < b.hamming;
  if (a.decision_margin != b.decision_margin) return a.decision_margin > b.decision_margin;
  for (int i = 0; i < 4; ++i) {
    if (a.corners[i][0] != b.corners[i][0]) return a.corners[i][0] < b.corners[i][0];
    if (a.corners[i][1] != b.corners[i][1]) return a.corners[i][1] < b.corners[i][1];
  }
  return true;
}

void dedup_detections(std::vector<Detection>& dets) {
  if (dets.size() < 2) return;
  // Mark losers; O(n^2) over detections of the same id only (n is tiny in practice).
  size_t n = dets.size();
  for (size_t i = 0; i < n; ++i) {
    for (size_t j = i + 1; j < n;) {
      if (dets[i].id == dets[j].id && quads_overlap(dets[i].corners, dets[j].corners)) {
        if (prefer_detection(dets[i], dets[j])) {
          dets.erase(dets.begin() + static_cast<long>(j));
          --n;
          continue;
        }
        dets.erase(dets.begin() + static_cast<long>(i));
        --n;
        j = i + 1;
        if (i >= n) break;
        continue;
      }
      ++j;
    }
  }
}

double shortest_side(const double c[4][2]) {
  double m = 1e300;
  for (int i = 0; i < 4; ++i) {
    const double dx = c[(i + 1) & 3][0] - c[i][0], dy = c[(i + 1) & 3][1] - c[i][1];
    m = std::min(m, std::sqrt(dx * dx + dy * dy));
  }
  return m;
}

// ---- corner covariance -------------------------------------------------------------------------
// Calibrated on the 2000-frame accuracy dataset (orion-dataset --frames 2000 --seed 1) against
// ground truth; DESIGN.md "Corner covariance" has the per-bucket tables. m2 = squared Mahalanobis
// corner error (ideal: mean 2, 95 % of corners inside m2 <= 5.99).
//  * Fitted corners: the propagated edge-fit covariance alone is optimistic (median m2 4.5, 57 %
//    inside the 95 % ellipse: correlated bilinear samples, model mismatch) and its error is
//    dominated by blur- and saturation-dependent bias (defocus / motion / high exposure). Grid fit
//    of k, sigma0 = c0 + c1 * blur + c2 * sat: k 1.9, c0 0.01, c1 0.06, c2 0.10 gives all fitted
//    corners mean m2 1.48, 94.8 % inside; worst buckets defocus 86.4 %, 250+ px 87.2 %, 8-12 px
//    87.0 % (k alone at best 84 % overall with high exposure at 64 %).
//  * Fallback, plain refine_edges corners (reference backend): sigma = 0.24 + 0.002 * side gives
//    mean m2 2.03, 95.2 % inside (constant 0.40: 94.9 % but 250+ px 81 %).
//  * Fallback after an unconfident sub-pixel fit: sigma = 0.40 + 0.0125 * side, 97.3 % inside,
//    mean m2 0.96 (constant: 91.6 %, 40-100 px 62 %).
//  * refine_edges off (reference backend, refine=0): x1.0 gives 94.3 % inside, mean m2 2.37;
//    x1.1 is used.
CornerCovModel& corner_cov_model() {
  static CornerCovModel m{
      1.9,     // fit_scale
      0.01,    // fit_floor
      0.06,    // fit_floor_blur
      0.10,    // fit_floor_sat
      0.24,    // fb_a
      0.002,   // fb_b
      0.40,    // fb_fit_a
      0.0125,  // fb_fit_b
      1.1,     // fb_unrefined
      0.02,    // min_sd
      5.0,     // max_sd
  };
  return m;
}

namespace {
// Clamp the eigenvalues of a symmetric 2x2 {xx, xy, yy} to [lo, hi] (variances).
void clamp_cov(double c[3], double lo, double hi) {
  const double a = c[0], b = c[1], d = c[2];
  const double m = 0.5 * (a + d), r = std::sqrt(0.25 * (a - d) * (a - d) + b * b);
  double l1 = m + r, l2 = m - r;
  const double c1 = std::clamp(l1, lo, hi), c2 = std::clamp(l2, lo, hi);
  if (c1 == l1 && c2 == l2) return;
  // Eigenvector of l1: (b, l1 - a) or (l1 - d, b), whichever is better conditioned.
  double vx = b, vy = l1 - a;
  if (std::fabs(l1 - d) > std::fabs(vy)) vx = l1 - d, vy = b;
  const double n = std::sqrt(vx * vx + vy * vy);
  if (!(n > 1e-300)) {  // isotropic (b == 0, a == d)
    c[0] = c[2] = c1;
    c[1] = 0;
    return;
  }
  vx /= n, vy /= n;
  // C = c1 v v^T + c2 w w^T, w = (-vy, vx)
  c[0] = c1 * vx * vx + c2 * vy * vy;
  c[1] = (c1 - c2) * vx * vy;
  c[2] = c1 * vy * vy + c2 * vx * vx;
}
}  // namespace

void set_fitted_corner_cov(Detection& d, int k, const double cov[3], double blur, double saturation) {
  const CornerCovModel& m = corner_cov_model();
  if (!(std::isfinite(cov[0]) && std::isfinite(cov[1]) && std::isfinite(cov[2]) && std::isfinite(blur) &&
        std::isfinite(saturation)))
    return;
  const double s0 = m.fit_floor + m.fit_floor_blur * blur + m.fit_floor_sat * saturation;
  const double k2 = m.fit_scale * m.fit_scale, f2 = s0 * s0;
  double c[3] = {k2 * cov[0] + f2, k2 * cov[1], k2 * cov[2] + f2};
  clamp_cov(c, m.min_sd * m.min_sd, m.max_sd * m.max_sd);
  if (!(std::isfinite(c[0]) && std::isfinite(c[1]) && std::isfinite(c[2]))) return;
  d.corner_cov[k][0] = c[0];
  d.corner_cov[k][1] = c[1];
  d.corner_cov[k][2] = c[2];
  d.corner_cov_fitted = static_cast<uint8_t>(d.corner_cov_fitted | (1u << k));
}

void fill_fallback_corner_cov(Detection& d, bool refine_edges, bool subpixel_tried) {
  const CornerCovModel& m = corner_cov_model();
  double side = shortest_side(d.corners);
  if (!std::isfinite(side)) side = 0;
  double sd = subpixel_tried ? m.fb_fit_a + m.fb_fit_b * side : m.fb_a + m.fb_b * side;
  if (!refine_edges) sd *= m.fb_unrefined;
  sd = std::clamp(sd, m.min_sd, m.max_sd);
  for (int k = 0; k < 4; ++k) {
    if (d.corner_cov_fitted & (1u << k)) continue;
    d.corner_cov[k][0] = d.corner_cov[k][2] = sd * sd;
    d.corner_cov[k][1] = 0;
  }
}

void filter_and_sort(const DetectorConfig& cfg, std::vector<Detection>& dets) {
  auto bad = [&](const Detection& d) {
    if (d.decision_margin < cfg.min_decision_margin) return true;
    if (d.hamming > cfg.max_hamming) return true;
    if (cfg.min_tag_side_px > 0 && shortest_side(d.corners) < cfg.min_tag_side_px) return true;
    if (!cfg.allowed_ids.empty() &&
        std::find(cfg.allowed_ids.begin(), cfg.allowed_ids.end(), d.id) == cfg.allowed_ids.end())
      return true;
    return false;
  };
  dets.erase(std::remove_if(dets.begin(), dets.end(), bad), dets.end());
  std::sort(dets.begin(), dets.end(), [](const Detection& a, const Detection& b) {
    if (a.id != b.id) return a.id < b.id;
    if (a.decision_margin != b.decision_margin) return a.decision_margin > b.decision_margin;
    for (int i = 0; i < 4; ++i) {
      if (a.corners[i][0] != b.corners[i][0]) return a.corners[i][0] < b.corners[i][0];
      if (a.corners[i][1] != b.corners[i][1]) return a.corners[i][1] < b.corners[i][1];
    }
    return false;
  });
}

}  // namespace orion::detail
