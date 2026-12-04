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

struct Track {
  int id = -1;
  double c[4][2] = {};   // corners at time t
  double pc[4][2] = {};   // corners at time pt (if has_prev)
  double ppc[4][2] = {};  // corners at time ppt (if has_prev2)
  int64_t t = 0, pt = 0, ppt = 0;
  bool has_prev = false, has_prev2 = false;
  int missed = 0;          // consecutive frames not found (coasting if > 0)
  bool candidate = false;  // seeded from an unprovable sighting; never reported as tracked
  bool active() const { return missed == 0 && !candidate; }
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
  std::vector<uint8_t> used, in_view;
  std::vector<size_t> lost;
  std::vector<double> gvx, gvy;
  double gv[2] = {0, 0};  // global image velocity (px/us, median over tracks with velocity)
  bool gv_valid = false;
  TrackingFallback pending = TrackingFallback::None;  // full scan requested for the next frame
  // Predicted window per track (index into tracks), for matching.
  std::vector<double> pred;  // 4 per track: predicted centre x, y, match radius, side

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
    lost.reserve(kTrackReserve);
    gvx.reserve(kTrackReserve);
    gvy.reserve(kTrackReserve);
    pred.reserve(kTrackReserve * 4);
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

  // Full-frame detection: exactly Detector::detect() (raw kept for track updates).
  void run_full(const ImageU8& img, std::vector<Detection>& out) {
    full_raw.clear();
    DetectorTimings t{};
    backend->detect(img, nullptr, 0, full_raw, t);
    add_timings(timings, t);
    out.assign(full_raw.begin(), full_raw.end());
    detail::filter_and_sort(cfg, out);
  }

  // Index of the detection in `dets` matching track `ti` (same id, nearest to the prediction,
  // within the match radius), or -1.
  int match(size_t ti, const std::vector<Detection>& dets, const std::vector<uint8_t>* taken) const {
    const Track& tr = tracks[ti];
    const double px = pred[4 * ti], py = pred[4 * ti + 1], rad = pred[4 * ti + 2];
    int best = -1;
    double bd = rad;
    for (size_t i = 0; i < dets.size(); ++i) {
      if (dets[i].id != tr.id || (taken && (*taken)[i])) continue;
      const double d = std::hypot(dets[i].center[0] - px, dets[i].center[1] - py);
      if (d <= bd) {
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

  void compute_predictions(int64_t ts) {
    compute_global_velocity();
    pred.resize(4 * tracks.size());
    for (size_t i = 0; i < tracks.size(); ++i) {
      double p[4][2];
      double acc = 0;
      const double motion = predict(tracks[i], ts, p, &acc, gv_valid ? gv : nullptr);
      double x0, y0, x1, y1;
      bbox(tracks[i].c, x0, y0, x1, y1);
      const double side = std::max(x1 - x0, y1 - y0);
      double cx = 0, cy = 0;
      for (int k = 0; k < 4; ++k) cx += p[k][0] / 4, cy += p[k][1] / 4;
      pred[4 * i] = cx;
      pred[4 * i + 1] = cy;
      // A track without its own velocity can have moved anywhere within the re-search
      // neighbourhood (ids are unique in practice; the radius only separates duplicates).
      const double young = tracks[i].has_prev ? 0.0 : tc.lost_search_px * px_scale + side;
      pred[4 * i + 2] = 0.5 * side + motion + 4.0 * acc + 16.0 + 0.5 * side * tracks[i].missed + young;
      pred[4 * i + 3] = side;
    }
  }

  void start_track(const Detection& d, int64_t ts, bool candidate) {
    Track t;
    t.id = d.id;
    std::memcpy(t.c, d.corners, sizeof t.c);
    t.t = ts;
    t.candidate = candidate;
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
    next.push_back(t);
  }

  // Track update after a full-frame scan (`raw` = all detections, `out` = reported).
  void update_after_full(const std::vector<Detection>& out, int64_t ts) {
    next.clear();
    used.assign(full_raw.size(), 0);
    compute_predictions(ts);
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

  void detect(const ImageU8& img, int64_t ts, std::vector<Detection>& out) {
    out.clear();
    const auto t0 = Clock::now();
    timings = DetectorTimings{};
    info = TrackingFrameInfo{};
    shown.clear();
    has_band = false;
    info.pixel_fraction = 0.0f;
    if (!img.data || img.width <= 0 || img.height <= 0 || img.stride < img.width) {
      info.pixel_fraction = 0.0f;
      finish(t0);
      return;
    }
    TrackingFallback why = TrackingFallback::None;
    if (!tc.enabled) why = TrackingFallback::Disabled;
    else if (!backend->exact_supported()) why = TrackingFallback::Unsupported;
    else if (img.width != w || img.height != h) why = need_full ? TrackingFallback::FirstFrame : TrackingFallback::SizeChanged;
    else if (need_full) why = TrackingFallback::FirstFrame;
    else if (have_ts && ts <= last_ts) why = TrackingFallback::TimeBackwards;
    else if (have_ts && ts - last_ts > tc.max_frame_gap_us) why = TrackingFallback::TimeGap;
    else if (pending != TrackingFallback::None) why = pending;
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
    }
    last_ts = ts;
    have_ts = true;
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

  // Windows (+ band) only. Returns None on success (out filled), else the fallback reason.
  TrackingFallback try_tracked(const ImageU8& img, int64_t ts, std::vector<Detection>& out) {
    compute_predictions(ts);
    rois.clear();
    in_view.assign(tracks.size(), 0);
    const double W = img.width, H = img.height;
    for (size_t i = 0; i < tracks.size(); ++i) {
      double p[4][2], acc = 0;
      const double motion = predict(tracks[i], ts, p, &acc, gv_valid ? gv : nullptr);
      double x0, y0, x1, y1, a0, b0, a1, b1;
      bbox(p, x0, y0, x1, y1);
      bbox(tracks[i].c, a0, b0, a1, b1);
      const double side = std::max(a1 - a0, b1 - b0);
      // A track with its own velocity: the predicted box (the margins below cover the prediction
      // error); a young track predicted with the global velocity: also the last box.
      if (!tracks[i].has_prev)
        x0 = std::min(x0, a0), y0 = std::min(y0, b0), x1 = std::max(x1, a1), y1 = std::max(y1, b1);
      // Prediction error budget: tag size (shape change, roll), a fraction of the motion, 4x the
      // last observed acceleration's displacement, more while coasting; plus the exactness pad.
      const double m = tc.roi_margin * side * (1 + tracks[i].missed) + tc.velocity_margin * motion + 4.0 * acc +
                       kExactPad;
      const double cx = 0.5 * (x0 + x1), cy = 0.5 * (y0 + y1);
      const double half_min = 0.5 * tc.min_roi_px * px_scale;
      x0 = std::min(x0 - m, cx - half_min), x1 = std::max(x1 + m, cx + half_min);
      y0 = std::min(y0 - m, cy - half_min), y1 = std::max(y1 + m, cy + half_min);
      if (x1 < 0 || y1 < 0 || x0 > W || y0 > H) continue;  // predicted out of view (expected exit)
      in_view[i] = 1;
      Roi r;
      r.x0 = static_cast<int>(std::floor(std::max(0.0, x0)));
      r.y0 = static_cast<int>(std::floor(std::max(0.0, y0)));
      r.x1 = static_cast<int>(std::ceil(std::min(W, x1)));
      r.y1 = static_cast<int>(std::ceil(std::min(H, y1)));
      rois.push_back(r);
    }
    // Windows only: merge pairs whose union is not larger than the two together; limits.
    merge_rois();
    double area = 0;
    for (const Roi& r : rois) area += static_cast<double>(r.x1 - r.x0) * (r.y1 - r.y0);
    if (static_cast<int>(rois.size()) > tc.max_rois) return TrackingFallback::TooManyRois;
    if (area > tc.max_roi_area_fraction * W * H) return TrackingFallback::RoiAreaTooLarge;
    if (tc.scan_bands > 0) {
      const int k = band_next % tc.scan_bands;
      const double bh = H / tc.scan_bands, ov = 0.5 * std::max(0, tc.band_overlap_px) * px_scale;
      Roi b;
      b.x0 = 0;
      b.x1 = img.width;
      b.y0 = static_cast<int>(std::floor(std::max(0.0, k * bh - ov)));
      b.y1 = static_cast<int>(std::ceil(std::min(H, (k + 1) * bh + ov)));
      // A window inside the band is redundant (it already carries the exactness pad, and the
      // band's left / right sides are image edges).
      size_t n = 0;
      for (const Roi& r : rois)
        if (!(r.y0 >= b.y0 && r.y1 <= b.y1)) rois[n++] = r;
      rois.resize(n);
      area = 0;
      for (const Roi& r : rois) area += static_cast<double>(r.x1 - r.x0) * (r.y1 - r.y0);
      area += static_cast<double>(b.x1 - b.x0) * (b.y1 - b.y0);
      if (area > tc.max_frame_work * W * H) return TrackingFallback::RoiAreaTooLarge;
      shown.assign(rois.begin(), rois.end());
      band_roi = b;
      has_band = true;
      rois.push_back(b);
      info.band = k;
    } else {
      if (area > tc.max_frame_work * W * H) return TrackingFallback::RoiAreaTooLarge;
      shown.assign(rois.begin(), rois.end());
    }
    info.num_rois = static_cast<uint32_t>(shown.size());  // windows; the band is info.band
    info.pixel_fraction = static_cast<float>(area / (W * H));

    raw.clear();
    unprov.clear();
    DetectorTimings t{};
    backend->detect_exact(img, rois.data(), rois.size(), raw, unprov, t);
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
    if (!lost.empty()) research(img, ts, area);

    // Success: report, then update tracks.
    out.assign(raw.begin(), raw.end());
    detail::filter_and_sort(cfg, out);
    band_next = tc.scan_bands > 0 ? (band_next + 1) % tc.scan_bands : 0;
    ++since_full;
    info.mode = TrackingMode::Tracked;
    info.reason = TrackingFallback::None;

    next.clear();
    used.assign(raw.size(), 0);
    for (size_t i = 0; i < tracks.size(); ++i) {
      const int m = match(i, raw, &used);
      if (m >= 0) {
        used[static_cast<size_t>(m)] = 1;
        move_track(tracks[i], raw[static_cast<size_t>(m)], ts);
      } else {
        // Coasting / candidate tracks, expected exits and lost tags (default policy) start coasting.
        Track tr = tracks[i];
        ++tr.missed;
        if (!tr.candidate && tr.missed <= tc.max_missed_frames) next.push_back(tr);
      }
    }
    uint32_t added = 0;
    for (const Detection& d : out) {
      bool known = false;
      for (size_t i = 0; i < raw.size() && !known; ++i) known = used[i] && identical(raw[i], d);
      if (!known) {
        start_track(d, ts, false);
        ++added;
      }
    }
    // Unprovable sightings (e.g. a new tag cut by the band border): window next frame.
    for (const Detection& d : unprov) {
      if (d.decision_margin < cfg.min_decision_margin || d.hamming > cfg.max_hamming) continue;
      bool known = false;
      for (const Track& tr : next)
        known = known || (tr.id == d.id && std::hypot(tr.c[0][0] - d.corners[0][0], tr.c[0][1] - d.corners[0][1]) <
                                               2 * detail::shortest_side(d.corners) + 32);
      if (!known) start_track(d, ts, true);
    }
    info.new_tags = added;
    drop_stale_coasting();
    tracks.swap(next);
    return TrackingFallback::None;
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
  void research(const ImageU8& img, int64_t ts, double spent) {
    const double W = img.width, H = img.height;
    double budget = tc.max_frame_work * W * H - spent;
    rois.clear();
    bool skipped = false;
    for (size_t i : lost) {
      double p[4][2], acc = 0;
      const double motion = predict(tracks[i], ts, p, &acc, gv_valid ? gv : nullptr);
      double x0, y0, x1, y1, a0, b0, a1, b1;
      bbox(p, x0, y0, x1, y1);
      bbox(tracks[i].c, a0, b0, a1, b1);
      const double side = std::max(a1 - a0, b1 - b0);
      x0 = std::min(x0, a0), y0 = std::min(y0, b0), x1 = std::max(x1, a1), y1 = std::max(y1, b1);
      const double m = std::max({tc.lost_search_px * px_scale, side, motion}) + 4.0 * acc + kExactPad;
      Roi r;
      r.x0 = static_cast<int>(std::floor(std::max(0.0, x0 - m)));
      r.y0 = static_cast<int>(std::floor(std::max(0.0, y0 - m)));
      r.x1 = static_cast<int>(std::ceil(std::min(W, x1 + m)));
      r.y1 = static_cast<int>(std::ceil(std::min(H, y1 + m)));
      if (r.x1 <= r.x0 || r.y1 <= r.y0) continue;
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
      shown.insert(shown.end(), rois.begin(), rois.end());
      info.num_rois += static_cast<uint32_t>(rois.size());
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
  void merge_rois() {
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
  impl_->detect(image, timestamp_us, out);
  return static_cast<int>(out.size());
}

// STUB (map-guided hints not implemented yet): ignores the hints.
int TrackingDetector::detect(const ImageU8& image, int64_t timestamp_us, const TagHint* /*hints*/,
                             size_t /*num_hints*/, std::vector<Detection>& out) {
  return detect(image, timestamp_us, out);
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
