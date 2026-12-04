#include "eval.h"

#include <algorithm>
#include <cmath>

namespace orion::synth {

namespace {
bool inside(const double q[4][2], double x, double y) {
  bool in = false;
  for (int i = 0, j = 3; i < 4; j = i++) {
    if ((q[i][1] > y) != (q[j][1] > y)) {
      const double xi = q[j][0] + (y - q[j][1]) * (q[i][0] - q[j][0]) / (q[i][1] - q[j][1]);
      if (x < xi) in = !in;
    }
  }
  return in;
}
}  // namespace

FrameResult match_frame(const Frame& f, const std::vector<Detection>& dets) {
  FrameResult r;
  r.gt_match.assign(f.gt.size(), -1);
  r.gt_err.assign(f.gt.size(), {0, 0, 0, 0});
  r.gt_m2.assign(f.gt.size(), {0, 0, 0, 0});
  r.gt_fitted.assign(f.gt.size(), 0);
  r.gt_cov.assign(f.gt.size(), {});
  r.gt_margin.assign(f.gt.size(), 0.0f);
  for (size_t d = 0; d < dets.size(); ++d) {
    const Detection& det = dets[d];
    int hit = -1;
    for (size_t g = 0; g < f.gt.size(); ++g)
      if (f.gt[g].family == TagFamily::Tag36h11 && inside(f.gt[g].corners, det.center[0], det.center[1])) {
        hit = static_cast<int>(g);
        break;
      }
    if (hit < 0) {
      ++r.false_pos;
      continue;
    }
    if (f.gt[hit].id != det.id) {
      ++r.wrong_id;
      continue;
    }
    if (r.gt_match[hit] >= 0) {
      ++r.false_pos;  // duplicate
      continue;
    }
    r.gt_match[hit] = static_cast<int>(d);
    for (int k = 0; k < 4; ++k) {
      const double ex = det.corners[k][0] - f.gt[hit].corners[k][0], ey = det.corners[k][1] - f.gt[hit].corners[k][1];
      r.gt_err[hit][k] = std::hypot(ex, ey);
      const double a = det.corner_cov[k][0], b = det.corner_cov[k][1], c = det.corner_cov[k][2];
      const double dt = a * c - b * b;
      r.gt_m2[hit][k] = dt > 0 ? (c * ex * ex - 2 * b * ex * ey + a * ey * ey) / dt : 1e30;
      const double v[5] = {ex, ey, a, b, c};
      for (int j = 0; j < 5; ++j) r.gt_cov[hit][5 * k + j] = v[j];
    }
    r.gt_fitted[hit] = det.corner_cov_fitted;
    r.gt_margin[hit] = det.decision_margin;
  }
  return r;
}

std::string size_bucket(double s) {
  if (s < 12) return "size/08-12px";
  if (s < 20) return "size/12-20px";
  if (s < 40) return "size/20-40px";
  if (s < 100) return "size/40-100px";
  if (s < 250) return "size/100-250px";
  return "size/250+px";
}

std::string tilt_bucket(double t) {
  if (t < 30) return "tilt/00-30";
  if (t < 50) return "tilt/30-50";
  if (t < 65) return "tilt/50-65";
  return "tilt/65-80";
}

void accumulate(DatasetStats& s, const Frame& f, const FrameResult& r, const FrameResult* other) {
  const std::string fb[] = {"all", std::string("scenario/") + scenario_name(f.meta.scenario),
                            std::string("lens/") + lens_name(f.meta.lens)};
  for (const auto& b : fb) {
    s.buckets[b].false_pos += r.false_pos;
    s.buckets[b].wrong_id += r.wrong_id;
  }
  for (size_t g = 0; g < f.gt.size(); ++g) {
    const std::string tb[] = {fb[0], fb[1], fb[2], size_bucket(f.gt[g].side_px), tilt_bucket(f.gt[g].tilt_deg)};
    for (const auto& b : tb) {
      BucketStats& st = s.buckets[b];
      ++st.gt;
      if (r.gt_match[g] >= 0) {
        ++st.found;
        for (double e : r.gt_err[g]) st.err.push_back(e);
        for (int k = 0; k < 4; ++k) (r.gt_fitted[g] & (1u << k) ? st.m2_fit : st.m2_fb).push_back(r.gt_m2[g][k]);
        if (other && other->gt_match[g] >= 0)
          for (double e : r.gt_err[g]) st.err_common.push_back(e);
      }
    }
  }
  s.total_us += r.detect_us;
  ++s.frames;
}

double rmse(const std::vector<double>& e) {
  if (e.empty()) return 0;
  double a = 0;
  for (double v : e) a += v * v;
  return std::sqrt(a / e.size());
}

double percentile(std::vector<double> e, double p) {
  if (e.empty()) return 0;
  const size_t k = std::min(e.size() - 1, static_cast<size_t>(p * (e.size() - 1) + 0.5));
  std::nth_element(e.begin(), e.begin() + k, e.end());
  return e[k];
}

}  // namespace orion::synth
