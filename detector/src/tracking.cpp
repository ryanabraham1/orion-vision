// Temporal tag tracking (orion/tracking.h): exact pipeline inside predicted windows, with
// same-frame full-frame fallback whenever a tracked tag is not provably re-found.
//
// Per frame:
//   1. Decide whether this frame must be a full scan (disabled / unsupported config / first frame
//      / size change / timestamp gap or backwards / nothing tracked / periodic interval).
//   2. Otherwise build one window per track (constant-velocity prediction of the corners from the
//      last two detections, grown by the tag size, the predicted motion and the exactness pad),
//      plus the rotating band; merge overlapping windows; too many / too large => full scan.
//   3. Run the backend's exact window mode: detections that are provably bit-identical to the
//      full-frame result come back separately from "unprovable" ones (DESIGN.md §10).
//   4. Every actively tracked tag (predicted in view) must be among the provable detections.
//      Otherwise (default) an enlarged neighbourhood around each such tag is re-searched in the
//      same frame within the per-frame work bound; tags still missing are left out of this
//      frame's result and the next frame is a full scan. With strict_rerun the same frame is
//      re-run in full instead (TagLost / NotProvable). The reported result is filter_and_sort() of
//      the provable detections — exactly what Detector::detect() reports for those tags.
//   5. Update tracks: matched tracks move; new provable tags start tracks; unprovable sightings
//      start "candidate" windows for the next frame; tracks missing on a full scan coast for
//      max_missed_frames.
//
// Map-guided hints (detect() with TagHint, DESIGN.md §10.1): a track remembers the hint corners
// at its last three observations; with a hint now and at its last observation it is predicted as
// c + (hint_now - hint_then) + residual velocity * dt. Hinted tags without a track get speculative
// windows (run after the re-search, from the remaining work budget). Hints never decide a full
// scan, are only recorded on full-scan frames, and never shrink the safety nets: the lost-tag
// re-search and the out-of-view test use the plain constant-velocity prediction, so arbitrary
// hints cost time only. A hint-predicted track lost in its window suspends hints for
// hint_suspend_frames frames. With no hints every step is exactly the plain path.
#include "orion/tracking.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>

#include "backend.h"

namespace orion {

namespace {

using Clock = std::chrono::steady_clock;

// Pixels the exact window mode needs between a tag's outer components and the window border
// (4 px unknown band + 32 px "deep" margin, see FastBackend::provable_cluster) plus the 4-px tile
// alignment slack.
constexpr double kExactPad = 40.0;
constexpr size_t kTrackReserve = 256;
constexpr size_t kHintReserve = 256;  // hints beyond this per frame are ignored (no allocation)
constexpr double kHintCoordLimit = 1e5;  // px; hints with corners further out are rejected

struct Track {
  int id = -1;
  double c[4][2] = {};   // corners at time t
  double pc[4][2] = {};   // corners at time pt (if has_prev)
  double ppc[4][2] = {};  // corners at time ppt (if has_prev2)
  int64_t t = 0, pt = 0, ppt = 0;
  bool has_prev = false, has_prev2 = false;
  int missed = 0;          // consecutive frames not found (coasting if > 0)
  bool candidate = false;  // seeded from an unprovable sighting; never reported as tracked
  // Hint corners that applied at t, pt, ppt (valid flags hv, phv, pphv).
  double h[4][2] = {}, ph[4][2] = {}, pph[4][2] = {};
  bool hv = false, phv = false, pphv = false;
  bool active() const { return missed == 0 && !candidate; }
};

// Prediction of one track (see Impl::predict).
struct Pred {
  double p[4][2];
  double motion = 0;       // plain: predicted motion; hinted: residual motion
  double hint_motion = 0;  // hinted: max corner motion of the hint between t and now
  double acc = 0;
  bool hinted = false;
  bool implausible = false;  // a hint was available but disagreed with the track (plain used)
};

void bbox(const double c[4][2], double& x0, double& y0, double& x1, double& y1) {
  x0 = y0 = 1e300;
  x1 = y1 = -1e300;
  for (int k = 0; k < 4; ++k) {
    x0 = std::min(x0, c[k][0]);
    x1 = std::max(x1, c[k][0]);
    y0 = std::min(y0, c[k][1]);
    y1 = std::max(y1, c[k][1]);
  }
}

bool identical(const Detection& a, const Detection& b) {
  return a.id == b.id && a.hamming == b.hamming && a.decision_margin == b.decision_margin &&
         std::memcmp(a.corners, b.corners, sizeof a.corners) == 0 &&
         std::memcmp(a.center, b.center, sizeof a.center) == 0 &&
         std::memcmp(a.homography, b.homography, sizeof a.homography) == 0 &&
         std::memcmp(a.corner_cov, b.corner_cov, sizeof a.corner_cov) == 0 && a.corner_cov_fitted == b.corner_cov_fitted;
}

void add_timings(DetectorTimings& a, const DetectorTimings& b) {
  a.preprocess_us += b.preprocess_us;
  a.threshold_us += b.threshold_us;
  a.segment_us += b.segment_us;
  a.quads_us += b.quads_us;
  a.refine_us += b.refine_us;
  a.decode_us += b.decode_us;
  a.num_clusters += b.num_clusters;
  a.num_quads += b.num_quads;
  a.num_points += b.num_points;
  a.capped |= b.capped;
}

}  // namespace

struct TrackingDetector::Impl {
  DetectorConfig cfg;
  TrackingConfig tc;
  DetectorBackend kind = DetectorBackend::Reference;
  std::unique_ptr<detail::Backend> backend;
  DetectorTimings timings;
  TrackingFrameInfo info;

  std::vector<Track> tracks, next;
  std::vector<Roi> rois;
  std::vector<Roi> shown;  // windows of the last frame (without the band), for last_rois()
  Roi band_roi;
  bool has_band = false;
  std::vector<Detection> raw, unprov, full_raw, raw2, unprov2;
  std::vector<uint8_t> used, in_view, in_view_plain;
  std::vector<size_t> lost;
  std::vector<double> gvx, gvy;
  double gv[2] = {0, 0};  // global image velocity (px/us, median over tracks with velocity)
  bool gv_valid = false;
  TrackingFallback pending = TrackingFallback::None;  // full scan requested for the next frame
  // Predicted window per track (index into tracks), for matching.
  std::vector<double> pred;  // 4 per track: predicted centre x, y, match radius, side
  // Plain (constant-velocity) predicted centre + radius per track when the window was hinted
  // (match accepts either), else a copy of pred's.
  std::vector<double> pred_plain;  // 3 per track
  std::vector<double> pred_c;      // 8 per track: predicted corners (hint residual)
  // Per track: 0 plain; 1 hint-predicted window; 2 hint-predicted but plain window (hinted out of
  // view); 3 hint and own prediction disagree: plain window (the hinted one kept in hint_win).
  std::vector<uint8_t> hinted;
  std::vector<Roi> hint_win;  // per track with hinted == 3: the hinted window alone
  std::vector<Roi> rois_plain;  // hinted frames: the windows tracking without hints would use

  // Map-guided hints of the current frame (validated copy; empty when ignored).
  std::vector<TagHint> hints;
  bool use_hints_now = false;
  bool prev_confirmed = false;  // previous frame confirmed the hints
  bool spec_dropped = false;    // a speculative window did not fit the work budget this frame
  uint32_t suspend_left = 0;
  // Map-trusted mode (TrackingConfig::trust_hints).
  bool hints_given = false;    // this frame came with a usable prediction (possibly zero hints)
  bool trusted = false;        // trust earned (a full scan agreed with the hints) and not broken
  bool trusted_frame = false;  // this frame runs trusted: no band, no NoTracks full scan
  uint32_t trust_suspend = 0;  // frames before trust can be re-earned
  TrustBreak brk = TrustBreak::None;
  struct SpecCand {
    Roi r;
    float unc;
    int id;
  };
  std::vector<SpecCand> spec_cand;
  std::vector<Roi> spec, research_shown;
  std::vector<int> spec_ids;
  std::vector<double> resid;
  // Rotating band: index into the bands of the count in force (band_count).
  int band_count = 0;

  // Pixel-valued TrackingConfig parameters are specified at 1600 px image width (image motion and
  // tag sizes in pixels scale with the resolution); this is image width / 1600.
  double px_scale = 1.0;
  bool need_full = true;
  int w = 0, h = 0;
  int64_t last_ts = 0;
  bool have_ts = false;
  uint32_t since_full = 0;
  int band_next = 0;

  Impl() {
    tracks.reserve(kTrackReserve);
    next.reserve(kTrackReserve);
    rois.reserve(kTrackReserve + 1);
    shown.reserve(kTrackReserve + 1);
    used.reserve(kTrackReserve * 4);
    in_view.reserve(kTrackReserve);
    in_view_plain.reserve(kTrackReserve);
    lost.reserve(kTrackReserve);
    gvx.reserve(kTrackReserve);
    gvy.reserve(kTrackReserve);
    pred.reserve(kTrackReserve * 4);
    pred_plain.reserve(kTrackReserve * 3);
    pred_c.reserve(kTrackReserve * 8);
    hinted.reserve(kTrackReserve);
    hint_win.reserve(kTrackReserve);
    rois_plain.reserve(kTrackReserve + 1);
    hints.reserve(kHintReserve);
    spec_cand.reserve(kHintReserve);
    spec.reserve(kHintReserve);
    spec_ids.reserve(kHintReserve);
    research_shown.reserve(kTrackReserve);
    resid.reserve(kTrackReserve);
  }

  void reset_state() {
    tracks.clear();
    shown.clear();
    has_band = false;
    pending = TrackingFallback::None;
    need_full = true;
    have_ts = false;
    since_full = 0;
    band_next = 0;
    band_count = 0;
    hints.clear();
    prev_confirmed = false;
    suspend_left = 0;
    hints_given = false;
    trusted = trusted_frame = false;
    trust_suspend = 0;
    brk = TrustBreak::None;
  }

  void break_trust(TrustBreak why) {
    trusted = false;
    trust_suspend = static_cast<uint32_t>(std::max(0, tc.trust_suspend_frames));
    brk = why;
  }

  // After a full scan: do the hints explain everything it reported? A reported tag without a
  // hint, or one outside the window its hint would have been searched in, means the map / pose
  // cannot be trusted. Earns trust when they agree, breaks it when they do not.
  void check_trust(const std::vector<Detection>& out, double W, double H) {
    if (!tc.trust_hints || !hints_given) return;
    TrustBreak bad = TrustBreak::None;
    for (const Detection& d : out) {
      const TagHint* hh = hint_rec(d.id);
      if (!hh) {
        bad = TrustBreak::UnhintedTag;
        break;
      }
      Roi r;
      double x0, y0, x1, y1;
      bbox(d.corners, x0, y0, x1, y1);
      if (!hint_window(*hh, W, H, r) || x0 < r.x0 || y0 < r.y0 || x1 > r.x1 || y1 > r.y1) bad = TrustBreak::HintWrong;
    }
    if (bad != TrustBreak::None) {
      if (trusted || trust_suspend == 0) break_trust(bad);  // also a failed attempt to (re-)earn it
    } else if (!trusted && trust_suspend == 0) {
      trusted = true;
      brk = TrustBreak::None;
    }
  }

  // Constant-velocity prediction of the corners of `tr` at time `ts`. Returns the predicted
  // motion (px, max over corners); `accel` = displacement the last observed acceleration would add
  // over the same interval (0.5 |a| dt^2, px), the expected size of the prediction error.
  // A track without velocity yet (seen once) moves with the global image velocity `g` (if given);
  // its window also spans the last box and +-1/4 of that motion (the lost-tag re-search covers
  // larger deviations).
  static double predict(const Track& tr, int64_t ts, double p[4][2], double* accel = nullptr,
                        const double* g = nullptr) {
    double motion = 0, acc = 0;
    const double dt1 = static_cast<double>(tr.t - tr.pt), dt2 = static_cast<double>(tr.pt - tr.ppt);
    const double dt = static_cast<double>(ts - tr.t);
    for (int k = 0; k < 4; ++k) {
      double vx = 0, vy = 0;
      if (!(tr.has_prev && dt1 > 0) && g) {
        vx = g[0], vy = g[1];
        acc = std::max(acc, 0.0625 * std::hypot(vx, vy) * std::fabs(dt));  // window: +-1/4 of it
      }
      if (tr.has_prev && dt1 > 0) {
        vx = (tr.c[k][0] - tr.pc[k][0]) / dt1;
        vy = (tr.c[k][1] - tr.pc[k][1]) / dt1;
        if (tr.has_prev2 && dt2 > 0) {
          const double ax = (vx - (tr.pc[k][0] - tr.ppc[k][0]) / dt2) / (0.5 * (dt1 + dt2));
          const double ay = (vy - (tr.pc[k][1] - tr.ppc[k][1]) / dt2) / (0.5 * (dt1 + dt2));
          acc = std::max(acc, 0.5 * std::hypot(ax, ay) * dt * dt);
        }
      }
      p[k][0] = tr.c[k][0] + vx * dt;
      p[k][1] = tr.c[k][1] + vy * dt;
      motion = std::max(motion, std::hypot(p[k][0] - tr.c[k][0], p[k][1] - tr.c[k][1]));
    }
    if (accel) *accel = acc;
    return motion;
  }

  // Hint-guided prediction (track has a hint now `hn` and one at its last observation):
  //   p = c + (hn - h) + r * dt,  r = ((c - pc) - (h - ph)) / dt1 if the previous observation also
  // had a hint, else 0 (the transitional frame: plain velocity is not double-counted). The
  // acceleration term is computed on the residual in the same way.
  static void predict_hinted(const Track& tr, int64_t ts, const double (*hn)[2], Pred& o) {
    const double dt1 = static_cast<double>(tr.t - tr.pt), dt2 = static_cast<double>(tr.pt - tr.ppt);
    const double dt = static_cast<double>(ts - tr.t);
    const bool r1 = tr.has_prev && dt1 > 0 && tr.phv;
    const bool r2 = r1 && tr.has_prev2 && dt2 > 0 && tr.pphv;
    o.motion = o.hint_motion = o.acc = 0;
    o.hinted = true;
    for (int k = 0; k < 4; ++k) {
      double rx = 0, ry = 0;
      if (r1) {
        rx = ((tr.c[k][0] - tr.pc[k][0]) - (tr.h[k][0] - tr.ph[k][0])) / dt1;
        ry = ((tr.c[k][1] - tr.pc[k][1]) - (tr.h[k][1] - tr.ph[k][1])) / dt1;
        if (r2) {
          const double qx = ((tr.pc[k][0] - tr.ppc[k][0]) - (tr.ph[k][0] - tr.pph[k][0])) / dt2;
          const double qy = ((tr.pc[k][1] - tr.ppc[k][1]) - (tr.ph[k][1] - tr.pph[k][1])) / dt2;
          const double ax = (rx - qx) / (0.5 * (dt1 + dt2)), ay = (ry - qy) / (0.5 * (dt1 + dt2));
          o.acc = std::max(o.acc, 0.5 * std::hypot(ax, ay) * dt * dt);
        }
      }
      const double hx = hn[k][0] - tr.h[k][0], hy = hn[k][1] - tr.h[k][1];
      o.p[k][0] = tr.c[k][0] + hx + rx * dt;
      o.p[k][1] = tr.c[k][1] + hy + ry * dt;
      o.hint_motion = std::max(o.hint_motion, std::hypot(hx, hy));
      o.motion = std::max(o.motion, std::hypot(rx * dt, ry * dt));
    }
  }

  // Hint corners for tag `id` on this frame, or nullptr.
  const double (*hint_for(int id) const)[2] {
    for (const TagHint& hh : hints)
      if (hh.id == id) return hh.corners;
    return nullptr;
  }
  const TagHint* hint_rec(int id) const {
    for (const TagHint& hh : hints)
      if (hh.id == id) return &hh;
    return nullptr;
  }

  // Prediction of track i for this frame: hinted if allowed and possible, else plain. A hinted
  // prediction whose centre is further from the track's own (constant-velocity) prediction than
  // the lost-tag re-search radius is implausible (garbage, a pose jump): plain is used instead.
  void predict_track(size_t i, int64_t ts, bool allow_hints, Pred& o) const {
    const Track& tr = tracks[i];
    o.implausible = false;
    o.hint_motion = 0;
    o.motion = predict(tr, ts, o.p, &o.acc, gv_valid ? gv : nullptr);
    o.hinted = false;
    if (!(allow_hints && tr.hv)) return;
    const auto* hn = hint_for(tr.id);
    if (!hn) return;
    Pred q;
    predict_hinted(tr, ts, hn, q);
    if (tr.has_prev) {
      double a0, b0, a1, b1, cx = 0, cy = 0;
      bbox(tr.c, a0, b0, a1, b1);
      for (int k = 0; k < 4; ++k) cx += 0.25 * (q.p[k][0] - o.p[k][0]), cy += 0.25 * (q.p[k][1] - o.p[k][1]);
      if (!(std::hypot(cx, cy) <= tc.lost_search_px * px_scale + std::max(a1 - a0, b1 - b0))) {
        o.implausible = true;
        return;
      }
    }
    o = q;
  }

  // Full-frame detection: exactly Detector::detect() (raw kept for track updates).
  void run_full(const ImageU8& img, std::vector<Detection>& out) {
    full_raw.clear();
    DetectorTimings t{};
    backend->detect(img, nullptr, 0, full_raw, t);
    add_timings(timings, t);
    out.assign(full_raw.begin(), full_raw.end());
    detail::filter_and_sort(cfg, out, backend->margin_scale());
  }

  // Index of the detection in `dets` matching track `ti` (same id, nearest to the prediction,
  // within the match radius), or -1.
  // A hinted track (hinted[ti] != 0) also matches around its plain prediction (a wrong hint never
  // loses a match).
  int match(size_t ti, const std::vector<Detection>& dets, const std::vector<uint8_t>* taken) const {
    const Track& tr = tracks[ti];
    const double px = pred[4 * ti], py = pred[4 * ti + 1], rad = pred[4 * ti + 2];
    const double qx = pred_plain[3 * ti], qy = pred_plain[3 * ti + 1], qrad = pred_plain[3 * ti + 2];
    int best = -1;
    double bd = 1e300;
    for (size_t i = 0; i < dets.size(); ++i) {
      if (dets[i].id != tr.id || (taken && (*taken)[i])) continue;
      const double d1 = std::hypot(dets[i].center[0] - px, dets[i].center[1] - py);
      double d = d1 <= rad ? d1 : 1e300;
      if (hinted[ti]) {
        const double d2 = std::hypot(dets[i].center[0] - qx, dets[i].center[1] - qy);
        if (d2 <= qrad) d = std::min(d, d2);
      }
      if (d < 1e300 && d <= bd) {
        bd = d;
        best = static_cast<int>(i);
      }
    }
    return best;
  }

  // Median centre velocity of the tracks that have one (camera rotation moves all tags alike).
  void compute_global_velocity() {
    gvx.clear();
    gvy.clear();
    for (const Track& tr : tracks) {
      if (!tr.has_prev || tr.missed || tr.t <= tr.pt) continue;
      double vx = 0, vy = 0;
      for (int k = 0; k < 4; ++k) vx += tr.c[k][0] - tr.pc[k][0], vy += tr.c[k][1] - tr.pc[k][1];
      const double dt = 4.0 * static_cast<double>(tr.t - tr.pt);
      gvx.push_back(vx / dt);
      gvy.push_back(vy / dt);
    }
    gv_valid = !gvx.empty();
    if (!gv_valid) return;
    const auto mid = static_cast<long>(gvx.size() / 2);
    std::nth_element(gvx.begin(), gvx.begin() + mid, gvx.end());
    std::nth_element(gvy.begin(), gvy.begin() + mid, gvy.end());
    gv[0] = gvx[static_cast<size_t>(mid)];
    gv[1] = gvy[static_cast<size_t>(mid)];
  }

  // Predictions for matching. `allow_hints`: hinted where possible (tracked frames); plain
  // otherwise (full-scan frames: hints have no effect there beyond being recorded).
  void compute_predictions(int64_t ts, bool allow_hints) {
    compute_global_velocity();
    pred.resize(4 * tracks.size());
    pred_plain.resize(3 * tracks.size());
    pred_c.resize(8 * tracks.size());
    hinted.assign(tracks.size(), 0);
    for (size_t i = 0; i < tracks.size(); ++i) {
      double x0, y0, x1, y1;
      bbox(tracks[i].c, x0, y0, x1, y1);
      const double side = std::max(x1 - x0, y1 - y0);
      // A track without its own velocity can have moved anywhere within the re-search
      // neighbourhood (ids are unique in practice; the radius only separates duplicates).
      const double young = tracks[i].has_prev ? 0.0 : tc.lost_search_px * px_scale + side;
      for (int pass = 0; pass < 2; ++pass) {
        Pred o;
        predict_track(i, ts, pass == 0 && allow_hints, o);
        if (pass == 1 && !hinted[i]) break;
        double cx = 0, cy = 0;
        for (int k = 0; k < 4; ++k) cx += o.p[k][0] / 4, cy += o.p[k][1] / 4;
        const double rad = 0.5 * side + o.motion + o.hint_motion + 4.0 * o.acc + 16.0 +
                           0.5 * side * tracks[i].missed + young;
        if (pass == 0) {
          hinted[i] = o.hinted;
          pred[4 * i] = cx;
          pred[4 * i + 1] = cy;
          pred[4 * i + 2] = rad;
          pred[4 * i + 3] = side;
          std::memcpy(&pred_c[8 * i], o.p, sizeof o.p);
        }
        pred_plain[3 * i] = cx;
        pred_plain[3 * i + 1] = cy;
        pred_plain[3 * i + 2] = rad;
      }
    }
  }

  // Hint of this frame for tag `id` recorded with an observation.
  void record_hint(Track& t) const {
    const double(*hn)[2] = hint_for(t.id);
    t.hv = hn != nullptr;
    if (hn) std::memcpy(t.h, hn, sizeof t.h);
  }

  void start_track(const Detection& d, int64_t ts, bool candidate) {
    Track t;
    t.id = d.id;
    std::memcpy(t.c, d.corners, sizeof t.c);
    t.t = ts;
    t.candidate = candidate;
    record_hint(t);
    next.push_back(t);
  }

  void move_track(const Track& old, const Detection& d, int64_t ts) {
    Track t = old;
    std::memcpy(t.ppc, old.pc, sizeof t.ppc);
    t.ppt = old.pt;
    t.has_prev2 = old.has_prev;
    std::memcpy(t.pc, old.c, sizeof t.pc);
    t.pt = old.t;
    t.has_prev = true;
    std::memcpy(t.c, d.corners, sizeof t.c);
    t.t = ts;
    t.missed = 0;
    t.candidate = false;
    std::memcpy(t.pph, old.ph, sizeof t.pph);
    t.pphv = old.phv;
    std::memcpy(t.ph, old.h, sizeof t.ph);
    t.phv = old.hv;
    record_hint(t);
    next.push_back(t);
  }

  // Track update after a full-frame scan (`raw` = all detections, `out` = reported).
  void update_after_full(const std::vector<Detection>& out, int64_t ts) {
    next.clear();
    used.assign(full_raw.size(), 0);
    compute_predictions(ts, false);
    for (size_t i = 0; i < tracks.size(); ++i) {
      const int m = match(i, full_raw, &used);
      if (m >= 0) {
        used[static_cast<size_t>(m)] = 1;
        move_track(tracks[i], full_raw[static_cast<size_t>(m)], ts);
      } else if (!tracks[i].candidate && tracks[i].missed < tc.max_missed_frames) {
        Track t = tracks[i];
        ++t.missed;
        next.push_back(t);
      }
    }
    uint32_t added = 0;
    for (const Detection& d : out) {  // new tracks only from reported detections
      bool known = false;
      for (size_t i = 0; i < full_raw.size() && !known; ++i)
        known = used[i] && full_raw[i].id == d.id && identical(full_raw[i], d);
      if (!known) {
        start_track(d, ts, false);
        ++added;
      }
    }
    info.new_tags = added;
    drop_stale_coasting();
    tracks.swap(next);
    set_confirmed(out, false);
  }

  // hints_confirmed: at least one hinted tag reported, every reported tag hinted, none lost.
  void set_confirmed(const std::vector<Detection>& out, bool any_lost) {
    bool any = false, all = !out.empty();
    for (const Detection& d : out) {
      const bool h = hint_for(d.id) != nullptr;
      any = any || h;
      all = all && h;
    }
    info.hints_confirmed = !hints.empty() && any && all && !any_lost;
  }

  // Validated copy of this frame's hints (empty if ignored): finite corners within
  // kHintCoordLimit, id >= 0, first hint per id wins, at most kHintReserve.
  void take_hints(const TagHint* h, size_t n) {
    hints.clear();
    use_hints_now = false;
    hints_given = false;
    if (!tc.use_hints || !h) return;
    if (suspend_left > 0) return;
    hints_given = true;  // non-null with n == 0: "pose known, no tag predicted" (map-trusted mode)
    if (n == 0) return;
    for (size_t i = 0; i < n && hints.size() < kHintReserve; ++i) {
      const TagHint& x = h[i];
      bool ok = x.id >= 0;
      for (int k = 0; k < 4 && ok; ++k)
        ok = std::isfinite(x.corners[k][0]) && std::isfinite(x.corners[k][1]) &&
             std::fabs(x.corners[k][0]) <= kHintCoordLimit && std::fabs(x.corners[k][1]) <= kHintCoordLimit;
      if (!ok || hint_for(x.id)) continue;
      TagHint c = x;
      c.uncertainty_px = std::isfinite(x.uncertainty_px) ? std::clamp(x.uncertainty_px, 0.0f, 1e4f) : 1e4f;
      hints.push_back(c);
    }
    use_hints_now = !hints.empty();
  }

  // A coasting / candidate track whose id is again tracked (matched or new) is redundant.
  void drop_stale_coasting() {
    size_t n = 0;
    for (size_t i = 0; i < next.size(); ++i) {
      bool stale = false;
      if (!next[i].active())
        for (size_t j = 0; j < next.size() && !stale; ++j) stale = j != i && next[j].active() && next[j].id == next[i].id;
      if (!stale) next[n++] = next[i];
    }
    next.resize(n);
  }

  void frame_full(const ImageU8& img, int64_t ts, std::vector<Detection>& out, TrackingMode mode,
                  TrackingFallback reason) {
    run_full(img, out);
    info.mode = mode;
    info.reason = reason;
    info.pixel_fraction += 1.0f;
    since_full = 0;
    need_full = false;
    pending = TrackingFallback::None;
    update_after_full(out, ts);
  }

  void detect(const ImageU8& img, int64_t ts, const TagHint* hint_in, size_t num_hints, std::vector<Detection>& out) {
    out.clear();
    const auto t0 = Clock::now();
    timings = DetectorTimings{};
    info = TrackingFrameInfo{};
    shown.clear();
    has_band = false;
    info.pixel_fraction = 0.0f;
    const bool suspended = suspend_left > 0;
    take_hints(hint_in, num_hints);
    if (suspended) --suspend_left;
    info.hints_suspended = suspend_left;
    if (!img.data || img.width <= 0 || img.height <= 0 || img.stride < img.width) {
      info.pixel_fraction = 0.0f;
      hints.clear();
      finish(t0);
      return;
    }
    // Map-trusted mode: leave it when this frame has no usable prediction.
    if (trust_suspend > 0) --trust_suspend;
    else if (!trusted) brk = TrustBreak::None;
    if (!tc.trust_hints) trusted = false, trust_suspend = 0, brk = TrustBreak::None;
    if (trusted && !hints_given) break_trust(suspended || suspend_left > 0 ? TrustBreak::HintWrong : TrustBreak::NoHints);
    trusted_frame = trusted;
    TrackingFallback why = TrackingFallback::None;
    if (!tc.enabled) why = TrackingFallback::Disabled;
    else if (!backend->exact_supported()) why = TrackingFallback::Unsupported;
    else if (img.width != w || img.height != h) why = need_full ? TrackingFallback::FirstFrame : TrackingFallback::SizeChanged;
    else if (need_full) why = TrackingFallback::FirstFrame;
    else if (have_ts && ts <= last_ts) why = TrackingFallback::TimeBackwards;
    else if (have_ts && ts - last_ts > tc.max_frame_gap_us) why = TrackingFallback::TimeGap;
    else if (pending != TrackingFallback::None) why = pending;
    else if (trusted_frame) {
      // No full scan because nothing is tracked (the hinted windows are the search); a safety scan
      // every trusted_full_scan_interval frames. A track seen once that has no hint cannot be
      // predicted: full scan, as untrusted.
      const uint32_t n = since_full + 1;
      if ((tc.trusted_full_scan_interval > 0 && n >= static_cast<uint32_t>(tc.trusted_full_scan_interval)) ||
          (tc.full_scan_interval > 0 && n >= static_cast<uint32_t>(tc.full_scan_interval)))
        why = TrackingFallback::Interval;
      else if (std::any_of(tracks.begin(), tracks.end(),
                           [&](const Track& t) { return t.active() && !t.has_prev && !(t.hv && hint_for(t.id)); }))
        why = TrackingFallback::FirstFrame;
    } else if (tc.trust_hints && hints_given && trust_suspend == 0 && tc.trusted_full_scan_interval > 0 &&
               since_full + 1 >= static_cast<uint32_t>(tc.trusted_full_scan_interval))
      why = TrackingFallback::Interval;  // not trusted (yet / any more): a full scan to (re-)earn it
    else if (std::none_of(tracks.begin(), tracks.end(), [](const Track& t) { return t.active(); }))
      why = TrackingFallback::NoTracks;
    // Tracks but no motion known yet (all seen once, e.g. right after a full scan that started
    // them): one more full scan establishes velocities (a fast-moving new tag cannot be predicted).
    else if (std::none_of(tracks.begin(), tracks.end(), [](const Track& t) { return t.active() && t.has_prev; }))
      why = TrackingFallback::FirstFrame;
    else if (tc.full_scan_interval > 0 && since_full + 1 >= static_cast<uint32_t>(tc.full_scan_interval))
      why = TrackingFallback::Interval;
    if (img.width != w || img.height != h) {
      tracks.clear();
      w = img.width;
      h = img.height;
      px_scale = w / 1600.0;
    }
    if (why == TrackingFallback::Disabled || why == TrackingFallback::Unsupported) {
      hints.clear();  // ignored
      use_hints_now = false;
      prev_confirmed = false;
      trusted = trusted_frame = false;
      trust_suspend = 0;
      brk = TrustBreak::None;
      run_full(img, out);  // plain Detector behaviour; no tracking state kept
      tracks.clear();
      need_full = true;
      info.mode = TrackingMode::Full;
      info.reason = why;
      info.pixel_fraction = 1.0f;
      last_ts = ts;
      have_ts = true;
      finish(t0);
      return;
    }
    if (why == TrackingFallback::None) why = try_tracked(img, ts, out);
    if (why != TrackingFallback::None) {
      const bool tried = info.num_rois > 0 || info.band >= 0;
      frame_full(img, ts, out, tried ? TrackingMode::FallbackFull : TrackingMode::Full, why);
      check_trust(out, img.width, img.height);
    }
    info.hints_trusted = trusted_frame;
    info.trust_break_reason = brk;
    last_ts = ts;
    have_ts = true;
    info.num_hints = static_cast<uint32_t>(hints.size());
    info.hints_suspended = suspend_left;
    prev_confirmed = info.hints_confirmed;
    finish(t0);
  }

  void finish(Clock::time_point t0) {
    size_t n = 0;
    for (const Track& t : tracks) n += t.active();
    info.num_tracks = static_cast<uint32_t>(n);
    info.frames_since_full = since_full;
    info.total_us = static_cast<uint32_t>(
        std::chrono::duration_cast<std::chrono::microseconds>(Clock::now() - t0).count());
    timings.total_us = info.total_us;
  }

  // Window of a track from prediction `o` (see TrackingConfig); false if predicted out of view.
  bool track_window(size_t i, const Pred& o, double W, double H, Roi& r) const {
    double x0, y0, x1, y1, a0, b0, a1, b1;
    bbox(o.p, x0, y0, x1, y1);
    bbox(tracks[i].c, a0, b0, a1, b1);
    const double side = std::max(a1 - a0, b1 - b0);
    // A track with its own velocity: the predicted box (the margins below cover the prediction
    // error); a young track predicted with the global velocity: also the last box.
    if (!tracks[i].has_prev && !o.hinted)
      x0 = std::min(x0, a0), y0 = std::min(y0, b0), x1 = std::max(x1, a1), y1 = std::max(y1, b1);
    // Prediction error budget: tag size (shape change, roll), a fraction of the motion, 4x the
    // last observed acceleration's displacement, more while coasting; plus the exactness pad.
    // Hinted: a fraction of the hint motion (timing error) and velocity_margin of the residual.
    const double m = o.hinted ? tc.roi_margin * side * (1 + tracks[i].missed) + tc.hint_motion_margin * o.hint_motion +
                                    tc.velocity_margin * o.motion + 4.0 * o.acc + kExactPad
                              : tc.roi_margin * side * (1 + tracks[i].missed) + tc.velocity_margin * o.motion +
                                    4.0 * o.acc + kExactPad;
    const double cx = 0.5 * (x0 + x1), cy = 0.5 * (y0 + y1);
    const double half_min = 0.5 * tc.min_roi_px * px_scale;
    x0 = std::min(x0 - m, cx - half_min), x1 = std::max(x1 + m, cx + half_min);
    y0 = std::min(y0 - m, cy - half_min), y1 = std::max(y1 + m, cy + half_min);
    if (x1 < 0 || y1 < 0 || x0 > W || y0 > H) return false;  // predicted out of view (expected exit)
    r.x0 = static_cast<int>(std::floor(std::max(0.0, x0)));
    r.y0 = static_cast<int>(std::floor(std::max(0.0, y0)));
    r.x1 = static_cast<int>(std::ceil(std::min(W, x1)));
    r.y1 = static_cast<int>(std::ceil(std::min(H, y1)));
    return true;
  }

  // Speculative window of a hint (hint box grown by roi_margin * side + 3 * uncertainty + pad,
  // clamped); false if it misses the image or the predicted tag is below min_tag_side_px.
  bool hint_window(const TagHint& hh, double W, double H, Roi& r) const {
    double x0, y0, x1, y1;
    bbox(hh.corners, x0, y0, x1, y1);
    if (detail::shortest_side(hh.corners) < cfg.min_tag_side_px) return false;
    const double side = std::max(x1 - x0, y1 - y0);
    const double m = tc.roi_margin * side + 3.0 * hh.uncertainty_px + kExactPad;
    x0 -= m, y0 -= m, x1 += m, y1 += m;
    if (x1 <= 0 || y1 <= 0 || x0 >= W || y0 >= H) return false;
    r.x0 = static_cast<int>(std::floor(std::max(0.0, x0)));
    r.y0 = static_cast<int>(std::floor(std::max(0.0, y0)));
    r.x1 = static_cast<int>(std::ceil(std::min(W, x1)));
    r.y1 = static_cast<int>(std::ceil(std::min(H, y1)));
    return r.x1 > r.x0 && r.y1 > r.y0;
  }

  static double roi_area(const Roi& r) { return static_cast<double>(r.x1 - r.x0) * (r.y1 - r.y0); }

  // Band k of nb (with the overlap), full image width.
  Roi band_rect(int k, int nb, double W, double H) const {
    const double bh = H / nb, ov = 0.5 * std::max(0, tc.band_overlap_px) * px_scale;
    Roi b;
    b.x0 = 0;
    b.x1 = static_cast<int>(W);
    b.y0 = static_cast<int>(std::floor(std::max(0.0, k * bh - ov)));
    b.y1 = static_cast<int>(std::ceil(std::min(H, (k + 1) * bh + ov)));
    return b;
  }

  // Area of the windows not inside band b (a window inside the band is redundant: it already
  // carries the exactness pad, and the band's left / right sides are image edges); with
  // `drop`, removes them from v.
  static double outside_area(std::vector<Roi>& v, const Roi* b, bool drop) {
    double a = 0;
    size_t n = 0;
    for (const Roi& r : v) {
      if (b && r.y0 >= b->y0 && r.y1 <= b->y1) continue;
      a += roi_area(r);
      if (drop) v[n++] = r;
    }
    if (drop) v.resize(n);
    return a;
  }

  // Windows (+ band) only. Returns None on success (out filled), else the fallback reason.
  //
  // Hints never decide whether a frame is a full scan and never take budget from the re-search:
  // every fallback decision (max_rois, area, work bound) is made on the windows tracking without
  // hints would use (plain prediction for every track) and the nominal scan_bands band. The
  // hint-predicted windows (and the thinner hinted band) are used only if they, plus a re-search
  // reserve for every hint-predicted track, fit max_frame_work; otherwise the frame runs exactly
  // as without hints (the speculative windows still use what budget is left).
  TrackingFallback try_tracked(const ImageU8& img, int64_t ts, std::vector<Detection>& out) {
    compute_predictions(ts, use_hints_now);
    const int sb = trusted_frame ? 0 : tc.scan_bands;  // map-trusted: windows only
    rois.clear();
    rois_plain.clear();
    in_view.assign(tracks.size(), 0);
    in_view_plain.assign(tracks.size(), 0);
    hint_win.resize(tracks.size());
    const double W = img.width, H = img.height;
    bool hint_miss = false;
    double reserve = 0;
    for (size_t i = 0; i < tracks.size(); ++i) {
      Pred o;
      predict_track(i, ts, use_hints_now, o);
      Roi r;
      bool ok = track_window(i, o, W, H, r);
      Roi rp = r;
      bool okp = ok;
      if (o.hinted) {
        Pred q;
        predict_track(i, ts, false, q);
        const bool okq = track_window(i, q, W, H, rp);
        okp = okq;
        if (!ok) {
          // A hint never declares an exit: the plain window (matching still accepts both
          // predictions; the track does not count as hint-predicted).
          r = rp;
          ok = okq;
          hinted[i] = 2;
        } else if (okq) {
          // The hint disagrees with the track's own prediction (its quad + pad is not inside the
          // hinted window): use the plain window, exactly as without hints, so a wrong hint can
          // neither lose the tag nor take work budget from the re-search; where the tag is found
          // tells whether the hint was wrong (below).
          double x0, y0, x1, y1;
          bbox(q.p, x0, y0, x1, y1);
          if (!(x0 - kExactPad >= r.x0 && y0 - kExactPad >= r.y0 && x1 + kExactPad <= r.x1 &&
                y1 + kExactPad <= r.y1)) {
            hint_win[i] = r;
            // Map-trusted: the hints are the better prediction; search both windows.
            r = trusted_frame ? Roi{std::min(r.x0, rp.x0), std::min(r.y0, rp.y0), std::max(r.x1, rp.x1), std::max(r.y1, rp.y1)}
                              : rp;
            hinted[i] = 3;
          }
        }
      }
      hint_miss = hint_miss || (tracks[i].active() && o.implausible);
      if (okp) {
        in_view_plain[i] = 1;
        rois_plain.push_back(rp);
      }
      if (!ok) continue;
      in_view[i] = 1;
      rois.push_back(r);
      Roi rr;
      (void)rr;  // (a re-search reserve per hint-predicted track left the hinted windows almost unused)
    }
    // Fallback decisions: the plain windows (merge pairs whose union is not larger than the two
    // together; limits) and the nominal band.
    // Map-trusted (with hints): the hint-predicted windows decide instead, and need no reserve.
    const bool plain_decides = !(trusted_frame && use_hints_now);
    merge_rois(rois_plain);
    double area = 0;
    for (const Roi& r : rois_plain) area += roi_area(r);
    if (plain_decides && static_cast<int>(rois_plain.size()) > tc.max_rois) return TrackingFallback::TooManyRois;
    if (plain_decides && area > tc.max_roi_area_fraction * W * H) return TrackingFallback::RoiAreaTooLarge;
    // Band position in nominal units (band_next counts bands of band_count).
    const int k_nom = sb > 0 ? (band_count > 0 && band_count != sb
                                               ? static_cast<int>(static_cast<int64_t>(band_next) * sb / band_count)
                                               : band_next) % sb
                                        : 0;
    Roi b_nom{};
    if (sb > 0) b_nom = band_rect(k_nom, sb, W, H);
    const double work_plain =
        sb > 0 ? outside_area(rois_plain, &b_nom, false) + roi_area(b_nom) : area;
    if (plain_decides && work_plain > tc.max_frame_work * W * H) return TrackingFallback::RoiAreaTooLarge;

    // Hint-predicted windows and the hinted band, if they and the re-search reserve fit.
    uint32_t nhinted = 0;
    for (size_t i = 0; i < tracks.size(); ++i) nhinted += in_view[i] && hinted[i] == 1;
    int nb = sb;
    bool use_hinted = false;
    Roi b{};
    if (use_hints_now) {
      const int nbh = sb > 0 && prev_confirmed && tc.hinted_scan_bands > 0 ? tc.hinted_scan_bands : sb;
      merge_rois();
      double ah = 0;
      for (const Roi& r : rois) ah += roi_area(r);
      double work = ah;
      Roi bh{};
      if (nbh > 0) {
        const int kh = (band_count > 0 && band_count != nbh
                            ? static_cast<int>(static_cast<int64_t>(band_next) * nbh / band_count)
                            : band_next) % nbh;
        bh = band_rect(kh, nbh, W, H);
        work = outside_area(rois, &bh, false) + roi_area(bh);
      }
      if (!plain_decides) {
        if (static_cast<int>(rois.size()) > tc.max_rois) return TrackingFallback::TooManyRois;
        if (ah > tc.max_roi_area_fraction * W * H) return TrackingFallback::RoiAreaTooLarge;
        use_hinted = true;
        nb = nbh;
      } else if (static_cast<int>(rois.size()) <= tc.max_rois && ah <= tc.max_roi_area_fraction * W * H &&
                 work + reserve <= tc.max_frame_work * W * H) {
        use_hinted = true;
        nb = nbh;
      }
    }
    if (!use_hinted) {
      // Exactly as without hints; hint-predicted tracks get their plain window (matching still
      // accepts both predictions).
      rois.swap(rois_plain);
      in_view.swap(in_view_plain);
      for (size_t i = 0; i < tracks.size(); ++i)
        if (hinted[i] == 1) hinted[i] = 2;
      nhinted = 0;
    }
    info.hinted_tracks = nhinted;
    bool band = false;
    if (nb > 0) {
      // Count changed: keep the scan position (rounded down: overlap, never a gap), so the
      // whole image is covered within one rotation of the count now in force.
      if (band_count > 0 && band_count != nb) band_next = static_cast<int>(static_cast<int64_t>(band_next) * nb / band_count);
      band_count = nb;
      const int k = band_next % nb;
      b = band_rect(k, nb, W, H);
      area = outside_area(rois, &b, true) + roi_area(b);
      if (area > tc.max_frame_work * W * H) return TrackingFallback::RoiAreaTooLarge;  // not reached
      shown.assign(rois.begin(), rois.end());
      band_roi = b;
      has_band = true;
      band = true;
      rois.push_back(b);
      info.band = k;
    } else {
      area = 0;
      for (const Roi& r : rois) area += roi_area(r);
      if (area > tc.max_frame_work * W * H) return TrackingFallback::RoiAreaTooLarge;
      shown.assign(rois.begin(), rois.end());
    }
    info.num_rois = static_cast<uint32_t>(shown.size());  // windows; the band is info.band
    info.pixel_fraction = static_cast<float>(area / (W * H));
    const size_t n_track_rois = shown.size();

    raw.clear();
    unprov.clear();
    DetectorTimings t{};
    if (!rois.empty()) backend->detect_exact(img, rois.data(), rois.size(), raw, unprov, t);  // none: trusted, nothing tracked
    add_timings(timings, t);
    dedup_raw();

    // Every actively tracked tag predicted in view must be re-found provably.
    used.assign(raw.size(), 0);
    lost.clear();
    for (size_t i = 0; i < tracks.size(); ++i) {
      if (!tracks[i].active() || !in_view[i]) continue;
      const int m = match(i, raw, &used);
      if (m >= 0) used[static_cast<size_t>(m)] = 1;
      else lost.push_back(i);
    }
    if (!lost.empty() && tc.strict_rerun) {
      for (size_t i : lost)
        if (match(i, unprov, nullptr) >= 0) return TrackingFallback::NotProvable;
      return TrackingFallback::TagLost;
    }
    research_shown.clear();
    spec_dropped = false;
    if (!lost.empty()) research(img, ts, area);
    // A hint-predicted track missing from its window but found by the re-search: the hint was
    // wrong (a tag that is really gone - occluded, left - says nothing about the hints). Like an
    // implausible hint, this makes the tracker ignore hints for hint_suspend_frames frames.
    for (size_t i : lost)
      if (hinted[i] == 1 && match(i, raw, nullptr) >= 0) hint_miss = true;
    // A disputed track (hint and own prediction disagreed) found where the hinted window alone
    // could not have proven it (quad + exactness pad not inside it): the hint was wrong.
    for (size_t i = 0; i < tracks.size() && !hint_miss; ++i) {
      if (hinted[i] != 3 || !tracks[i].active()) continue;
      const int m = match(i, raw, nullptr);
      if (m < 0) continue;
      double x0, y0, x1, y1;
      bbox(raw[static_cast<size_t>(m)].corners, x0, y0, x1, y1);
      const Roi& r = hint_win[i];
      auto inside = [](double lo, double hi, int a, int b, int lim) {
        return (a == 0 || lo - kExactPad >= a) && (b == lim || hi + kExactPad <= b);
      };
      hint_miss = !(inside(x0, x1, r.x0, r.x1, img.width) && inside(y0, y1, r.y0, r.y1, img.height));
    }
    if (hint_miss && tc.hint_suspend_frames > 0) suspend_left = static_cast<uint32_t>(tc.hint_suspend_frames);
    area = static_cast<double>(info.pixel_fraction) * W * H;
    if (use_hints_now) {
      speculative(img, area, band ? &b : nullptr);
    } else {  // not the windows of the last frame with hints
      spec.clear();
      spec_ids.clear();
    }
    // last_rois(): track windows, speculative windows, re-search windows.
    shown.resize(n_track_rois);
    shown.insert(shown.end(), spec.begin(), spec.end());
    shown.insert(shown.end(), research_shown.begin(), research_shown.end());
    info.num_rois = static_cast<uint32_t>(shown.size());

    // Success: report, then update tracks.
    out.assign(raw.begin(), raw.end());
    detail::filter_and_sort(cfg, out, backend->margin_scale());
    band_next = nb > 0 ? (band_next + 1) % nb : 0;
    ++since_full;
    info.mode = TrackingMode::Tracked;
    info.reason = TrackingFallback::None;

    next.clear();
    used.assign(raw.size(), 0);
    resid.clear();
    for (size_t i = 0; i < tracks.size(); ++i) {
      const int m = match(i, raw, &used);
      if (m >= 0) {
        used[static_cast<size_t>(m)] = 1;
        if ((hinted[i] == 1 || hinted[i] == 3) && tracks[i].active()) {
          double e = 0;
          for (int k = 0; k < 4; ++k)
            e += 0.25 * std::hypot(raw[static_cast<size_t>(m)].corners[k][0] - pred_c[8 * i + 2 * k],
                                   raw[static_cast<size_t>(m)].corners[k][1] - pred_c[8 * i + 2 * k + 1]);
          resid.push_back(e);
        }
        move_track(tracks[i], raw[static_cast<size_t>(m)], ts);
      } else {
        // Coasting / candidate tracks, expected exits and lost tags (default policy) start coasting.
        Track tr = tracks[i];
        ++tr.missed;
        if (!tr.candidate && tr.missed <= tc.max_missed_frames) next.push_back(tr);
      }
    }
    if (!resid.empty()) {
      const auto mid = static_cast<long>(resid.size() / 2);
      std::nth_element(resid.begin(), resid.begin() + mid, resid.end());
      info.hint_residual_px = static_cast<float>(resid[static_cast<size_t>(mid)]);
    }
    uint32_t added = 0, hint_added = 0;
    for (const Detection& d : out) {
      bool known = false;
      for (size_t i = 0; i < raw.size() && !known; ++i) known = used[i] && identical(raw[i], d);
      if (!known) {
        start_track(d, ts, false);
        ++added;
        for (size_t j = 0; j < spec.size(); ++j)
          if (spec_ids[j] == d.id && d.center[0] >= spec[j].x0 && d.center[0] < spec[j].x1 &&
              d.center[1] >= spec[j].y0 && d.center[1] < spec[j].y1) {
            ++hint_added;
            break;
          }
      }
    }
    // Unprovable sightings (e.g. a new tag cut by the band border): window next frame.
    for (const Detection& d : unprov) {
      if (d.decision_margin < backend->margin_scale() * cfg.min_decision_margin || d.hamming > cfg.max_hamming) continue;
      bool known = false;
      for (const Track& tr : next)
        known = known || (tr.id == d.id && std::hypot(tr.c[0][0] - d.corners[0][0], tr.c[0][1] - d.corners[0][1]) <
                                               2 * detail::shortest_side(d.corners) + 32);
      if (!known) start_track(d, ts, true);
    }
    info.new_tags = added;
    info.hint_new_tags = hint_added;
    drop_stale_coasting();
    tracks.swap(next);
    // A speculative window dropped for budget: the hints did not cover every predicted new tag,
    // so the thinner hinted band would not be safe (a large new tag no longer fits in one band).
    set_confirmed(out, !lost.empty() || spec_dropped);
    return TrackingFallback::None;
  }

  // Speculative windows for hinted tags without an active / candidate track, within
  // max_hint_work of the image and the remaining max_frame_work budget; the ones with the largest
  // uncertainty are dropped first. `spent` = pixels already processed this frame.
  void speculative(const ImageU8& img, double spent, const Roi* band) {
    spec.clear();
    spec_ids.clear();
    spec_cand.clear();
    spec_dropped = false;
    const double W = img.width, H = img.height;
    for (const TagHint& hh : hints) {
      // Not for tags with an active or candidate track (they have their window); a coasting track
      // keeps its own window and also gets the hint's box here.
      bool tracked = false;
      for (const Track& tr : tracks) tracked = tracked || (tr.id == hh.id && (tr.active() || tr.candidate));
      if (tracked) continue;
      Roi r;
      if (!hint_window(hh, W, H, r)) continue;
      if (band && r.y0 >= band->y0 && r.y1 <= band->y1) continue;  // the band searches it anyway
      spec_cand.push_back({r, hh.uncertainty_px, hh.id});
    }
    if (spec_cand.empty()) return;
    std::sort(spec_cand.begin(), spec_cand.end(), [](const SpecCand& a, const SpecCand& b) {
      return a.unc != b.unc ? a.unc < b.unc : a.id < b.id;
    });
    // Map-trusted: the hinted windows are the only search for new tags, so only the frame bound.
    double budget = std::min(trusted_frame ? 1e300 : static_cast<double>(tc.max_hint_work) * W * H,
                             tc.max_frame_work * W * H - spent);
    rois.clear();
    for (const SpecCand& c : spec_cand) {
      const double a = roi_area(c.r);
      if (a > budget) {
        spec_dropped = true;
        continue;
      }
      budget -= a;
      spent += a;
      rois.push_back(c.r);
      spec.push_back(c.r);
      spec_ids.push_back(c.id);
    }
    if (rois.empty()) return;
    raw2.clear();
    unprov2.clear();
    DetectorTimings t{};
    backend->detect_exact(img, rois.data(), rois.size(), raw2, unprov2, t);
    add_timings(timings, t);
    raw.insert(raw.end(), raw2.begin(), raw2.end());
    unprov.insert(unprov.end(), unprov2.begin(), unprov2.end());
    dedup_raw();
    info.hint_rois = static_cast<uint32_t>(spec.size());
    info.pixel_fraction = static_cast<float>(spent / (W * H));
  }

  // Overlapping windows can report the same tag twice; provable copies are identical. Removes
  // later copies only (indices of earlier entries are kept).
  void dedup_raw() {
    for (size_t i = 0; i < raw.size(); ++i)
      for (size_t j = raw.size(); j-- > i + 1;)
        if (identical(raw[i], raw[j])) raw.erase(raw.begin() + static_cast<long>(j));
  }

  // Bounded same-frame re-search of an enlarged neighbourhood around each lost track (`lost`),
  // within the remaining work budget. `spent` = pixels already processed this frame. Tracks
  // still not found make the next frame a full scan.
  // Re-search window of track i: last + plain predicted box grown by max(lost_search_px, side,
  // motion) + 4 acc + pad (plain constant-velocity prediction: a wrong hint never shrinks it).
  bool research_roi(size_t i, int64_t ts, double W, double H, Roi& r) const {
    double p[4][2], acc = 0;
    const double motion = predict(tracks[i], ts, p, &acc, gv_valid ? gv : nullptr);
    double x0, y0, x1, y1, a0, b0, a1, b1;
    bbox(p, x0, y0, x1, y1);
    bbox(tracks[i].c, a0, b0, a1, b1);
    const double side = std::max(a1 - a0, b1 - b0);
    x0 = std::min(x0, a0), y0 = std::min(y0, b0), x1 = std::max(x1, a1), y1 = std::max(y1, b1);
    const double m = std::max({tc.lost_search_px * px_scale, side, motion}) + 4.0 * acc + kExactPad;
    r.x0 = static_cast<int>(std::floor(std::max(0.0, x0 - m)));
    r.y0 = static_cast<int>(std::floor(std::max(0.0, y0 - m)));
    r.x1 = static_cast<int>(std::ceil(std::min(W, x1 + m)));
    r.y1 = static_cast<int>(std::ceil(std::min(H, y1 + m)));
    return r.x1 > r.x0 && r.y1 > r.y0;
  }

  void research(const ImageU8& img, int64_t ts, double spent) {
    const double W = img.width, H = img.height;
    double budget = tc.max_frame_work * W * H - spent;
    rois.clear();
    bool skipped = false;
    // Hint-predicted tracks first: their re-search is what the hinted windows reserved budget for.
    // (In place: std::stable_partition may allocate.)
    for (size_t k = 0, front = 0; k < lost.size(); ++k)
      if (hinted[lost[k]] == 1) {
        std::rotate(lost.begin() + static_cast<long>(front), lost.begin() + static_cast<long>(k),
                    lost.begin() + static_cast<long>(k) + 1);
        ++front;
      }
    for (size_t i : lost) {
      Roi r;
      if (!research_roi(i, ts, W, H, r)) continue;
      const double a = static_cast<double>(r.x1 - r.x0) * (r.y1 - r.y0);
      if (a > budget) {
        skipped = true;
        continue;
      }
      budget -= a;
      spent += a;
      rois.push_back(r);
    }
    if (!rois.empty()) {
      raw2.clear();
      unprov2.clear();
      DetectorTimings t{};
      backend->detect_exact(img, rois.data(), rois.size(), raw2, unprov2, t);
      add_timings(timings, t);
      raw.insert(raw.end(), raw2.begin(), raw2.end());
      unprov.insert(unprov.end(), unprov2.begin(), unprov2.end());
      dedup_raw();
      used.resize(raw.size(), 0);
      research_shown.assign(rois.begin(), rois.end());
      info.research_rois = static_cast<uint32_t>(rois.size());
      info.pixel_fraction = static_cast<float>(spent / (W * H));
    }
    // Still missing: if the whole neighbourhood was searched and nothing (not even an unprovable
    // copy) was seen there, the tag is absent there (gone, occluded, or not decodable on this
    // frame - the full-frame detector would not find it there either): it coasts. Otherwise
    // (unprovable sighting, or its re-search did not fit the work bound) the next frame is full.
    uint32_t still = 0;
    bool unprovable = false;
    for (size_t i : lost) {
      const int m = match(i, raw, &used);
      if (m >= 0) {
        used[static_cast<size_t>(m)] = 1;
        continue;
      }
      ++still;
      unprovable = unprovable || match(i, unprov, nullptr) >= 0;
    }
    info.lost_tags = still;
    if (unprovable || skipped) pending = unprovable ? TrackingFallback::NotProvable : TrackingFallback::TagLost;
  }

  // Merge two windows when their bounding box is not larger than the two areas together (heavy
  // overlap); otherwise overlapping windows stay separate (a tag found in both comes out
  // identical twice and is de-duplicated).
  void merge_rois() { merge_rois(rois); }
  static void merge_rois(std::vector<Roi>& rois) {
    auto area = [](const Roi& r) { return static_cast<double>(r.x1 - r.x0) * (r.y1 - r.y0); };
    bool merged = true;
    while (merged) {
      merged = false;
      for (size_t i = 0; i < rois.size() && !merged; ++i)
        for (size_t j = i + 1; j < rois.size() && !merged; ++j) {
          Roi u{std::min(rois[i].x0, rois[j].x0), std::min(rois[i].y0, rois[j].y0), std::max(rois[i].x1, rois[j].x1),
                std::max(rois[i].y1, rois[j].y1)};
          if (area(u) <= area(rois[i]) + area(rois[j])) {
            rois[i] = u;
            rois.erase(rois.begin() + static_cast<long>(j));
            merged = true;
          }
        }
    }
  }
};

TrackingDetector::TrackingDetector(const DetectorConfig& config, const TrackingConfig& tracking)
    : impl_(std::make_unique<Impl>()) {
  impl_->cfg = config;
  impl_->tc = tracking;
  detail::apply_backend_config(config, impl_->backend, impl_->kind);
}

TrackingDetector::~TrackingDetector() = default;

void TrackingDetector::set_config(const DetectorConfig& config) {
  impl_->cfg = config;
  detail::apply_backend_config(config, impl_->backend, impl_->kind);
  impl_->reset_state();
}

void TrackingDetector::set_tracking_config(const TrackingConfig& tracking) {
  impl_->tc = tracking;
  impl_->reset_state();
}

const DetectorConfig& TrackingDetector::config() const { return impl_->cfg; }
const TrackingConfig& TrackingDetector::tracking_config() const { return impl_->tc; }

int TrackingDetector::detect(const ImageU8& image, int64_t timestamp_us, std::vector<Detection>& out) {
  impl_->detect(image, timestamp_us, nullptr, 0, out);
  return static_cast<int>(out.size());
}

int TrackingDetector::detect(const ImageU8& image, int64_t timestamp_us, const TagHint* hints, size_t num_hints,
                             std::vector<Detection>& out) {
  impl_->detect(image, timestamp_us, hints, num_hints, out);
  return static_cast<int>(out.size());
}

void TrackingDetector::reset() { impl_->reset_state(); }

const DetectorTimings& TrackingDetector::last_timings() const { return impl_->timings; }
const TrackingFrameInfo& TrackingDetector::last_frame_info() const { return impl_->info; }
const std::vector<Roi>& TrackingDetector::last_rois() const { return impl_->shown; }
bool TrackingDetector::last_band(Roi& band) const {
  if (impl_->has_band) band = impl_->band_roi;
  return impl_->has_band;
}
DetectorBackend TrackingDetector::backend() const { return impl_->kind; }
const char* TrackingDetector::backend_name() const {
  return impl_->kind == DetectorBackend::Fast ? "fast" : "reference";
}

const char* tracking_mode_name(TrackingMode mode) {
  switch (mode) {
    case TrackingMode::Full: return "full";
    case TrackingMode::Tracked: return "tracked";
    case TrackingMode::FallbackFull: return "fallback_full";
  }
  return "?";
}

const char* tracking_fallback_name(TrackingFallback reason) {
  switch (reason) {
    case TrackingFallback::None: return "none";
    case TrackingFallback::Disabled: return "disabled";
    case TrackingFallback::Unsupported: return "unsupported";
    case TrackingFallback::FirstFrame: return "first_frame";
    case TrackingFallback::SizeChanged: return "size_changed";
    case TrackingFallback::TimeGap: return "time_gap";
    case TrackingFallback::TimeBackwards: return "time_backwards";
    case TrackingFallback::NoTracks: return "no_tracks";
    case TrackingFallback::Interval: return "interval";
    case TrackingFallback::TooManyRois: return "too_many_rois";
    case TrackingFallback::RoiAreaTooLarge: return "roi_area";
    case TrackingFallback::TagLost: return "tag_lost";
    case TrackingFallback::NotProvable: return "not_provable";
  }
  return "?";
}

}  // namespace orion
