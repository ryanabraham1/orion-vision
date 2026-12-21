#include "objdet/tracker.h"

#include <algorithm>
#include <cmath>

namespace orion::objdet {

void BoxTracker::reset() { tracks_.clear(); }

void BoxTracker::update(const std::vector<Detection>& dets, int64_t t_us, std::vector<TrackAssignment>& out) {
  out.assign(dets.size(), TrackAssignment{});
  // Time going backwards (clock step, camera reopened): start over.
  for (const Track& t : tracks_)
    if (t_us < t.t) {
      tracks_.clear();
      break;
    }
  // Tracks not seen for longer than the coast time are gone; a detection in the same place later
  // is a new object.
  tracks_.erase(std::remove_if(tracks_.begin(), tracks_.end(),
                               [&](const Track& t) { return t_us - t.t > max_coast_us; }),
                tracks_.end());
  pairs_.clear();
  for (size_t ti = 0; ti < tracks_.size(); ++ti) {
    Track& t = tracks_[ti];
    t.matched = false;
    const float dt = float(double(t_us - t.t) * 1e-6);
    Detection pred;
    pred.x1 = t.x1 + t.vx * dt;
    pred.x2 = t.x2 + t.vx * dt;
    pred.y1 = t.y1 + t.vy * dt;
    pred.y2 = t.y2 + t.vy * dt;
    const float pcx = 0.5f * (pred.x1 + pred.x2), pcy = 0.5f * (pred.y1 + pred.y2);
    const float pdiag = std::hypot(pred.x2 - pred.x1, pred.y2 - pred.y1);
    for (size_t di = 0; di < dets.size(); ++di) {
      const Detection& d = dets[di];
      if (d.cls != t.cls) continue;
      float score = box_iou(pred, d);
      if (score < 0.05f) {
        // No overlap (a small object moving fast): fall back to the centre distance relative to
        // the box size, ranked below every real overlap.
        const float dcx = 0.5f * (d.x1 + d.x2) - pcx, dcy = 0.5f * (d.y1 + d.y2) - pcy;
        const float diag = std::max(pdiag, std::hypot(d.x2 - d.x1, d.y2 - d.y1));
        const float rel = diag > 0 ? std::hypot(dcx, dcy) / diag : 1e9f;
        // A track seen once has no velocity yet, so its prediction is where it was: search wider.
        const float gate = t.age <= 1 ? 2.5f : 1.5f;
        if (rel >= gate) continue;
        score = 0.05f * (1.0f - rel / gate);
      }
      pairs_.push_back({score, int(ti), int(di)});
    }
  }
  std::sort(pairs_.begin(), pairs_.end(), [](const Pair& a, const Pair& b) {
    if (a.score != b.score) return a.score > b.score;
    if (a.track != b.track) return a.track < b.track;
    return a.det < b.det;
  });
  det_used_.assign(dets.size(), 0);
  for (const Pair& p : pairs_) {
    Track& t = tracks_[size_t(p.track)];
    if (t.matched || det_used_[size_t(p.det)]) continue;
    const Detection& d = dets[size_t(p.det)];
    const float dt = float(double(t_us - t.t) * 1e-6);
    if (dt > 1e-4f) {
      const float vx = (0.5f * (d.x1 + d.x2) - 0.5f * (t.x1 + t.x2)) / dt;
      const float vy = (0.5f * (d.y1 + d.y2) - 0.5f * (t.y1 + t.y2)) / dt;
      // Smoothed: one noisy box must not throw the next prediction off.
      const float a = t.age > 1 ? 0.5f : 1.0f;
      t.vx += a * (vx - t.vx);
      t.vy += a * (vy - t.vy);
    }
    t.x1 = d.x1;
    t.y1 = d.y1;
    t.x2 = d.x2;
    t.y2 = d.y2;
    t.t = t_us;
    t.age = std::min<uint32_t>(t.age + 1, 65535);
    t.matched = true;
    det_used_[size_t(p.det)] = 1;
    out[size_t(p.det)] = {t.id, uint16_t(t.age)};
  }
  for (size_t di = 0; di < dets.size(); ++di) {
    if (det_used_[di]) continue;
    const Detection& d = dets[di];
    Track t;
    t.id = next_id_++;
    if (next_id_ == 0) next_id_ = 1;
    t.cls = d.cls;
    t.x1 = d.x1;
    t.y1 = d.y1;
    t.x2 = d.x2;
    t.y2 = d.y2;
    t.t = t_us;
    t.age = 1;
    t.matched = true;
    tracks_.push_back(t);
    out[di] = {t.id, 1};
  }
}

}  // namespace orion::objdet
