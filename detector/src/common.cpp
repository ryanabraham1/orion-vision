#include <algorithm>
#include <cmath>

#include "backend.h"

namespace hyperion::detail {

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

}  // namespace hyperion::detail
