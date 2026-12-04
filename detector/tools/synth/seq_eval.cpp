#include "seq_eval.h"

#include <chrono>
#include <cstdio>
#include <cstring>
#include <algorithm>
#include <map>

namespace orion::synth {

bool same_detection(const Detection& a, const Detection& b) {
  return a.id == b.id && a.hamming == b.hamming && a.decision_margin == b.decision_margin &&
         std::memcmp(a.corners, b.corners, sizeof a.corners) == 0 &&
         std::memcmp(a.center, b.center, sizeof a.center) == 0 &&
         std::memcmp(a.homography, b.homography, sizeof a.homography) == 0 &&
         std::memcmp(a.corner_cov, b.corner_cov, sizeof a.corner_cov) == 0 && a.corner_cov_fitted == b.corner_cov_fitted;
}

void SeqStats::add(const SeqStats& o) {
  frames += o.frames;
  for (int i = 0; i < 3; ++i) mode_count[i] += o.mode_count[i];
  for (int i = 0; i < 13; ++i) reason_count[i] += o.reason_count[i];
  tracked_lost += o.tracked_lost;
  lost_genuine += o.lost_genuine;
  lost_window += o.lost_window;
  lost_outside += o.lost_outside;
  lost_inside += o.lost_inside;
  not_identical += o.not_identical;
  full_tags += o.full_tags;
  both_tags += o.both_tags;
  delays.insert(delays.end(), o.delays.begin(), o.delays.end());
  never_found += o.never_found;
  never_found_len.insert(never_found_len.end(), o.never_found_len.begin(), o.never_found_len.end());
  pixel_fraction_sum += o.pixel_fraction_sum;
  rois_sum += o.rois_sum;
  full_us.insert(full_us.end(), o.full_us.begin(), o.full_us.end());
  track_us.insert(track_us.end(), o.track_us.begin(), o.track_us.end());
  modes.insert(modes.end(), o.modes.begin(), o.modes.end());
  hints_sum += o.hints_sum;
  hinted_tracks_sum += o.hinted_tracks_sum;
  hint_rois_sum += o.hint_rois_sum;
  hint_residual_sum += o.hint_residual_sum;
  hint_residual_n += o.hint_residual_n;
  hint_new_tags += o.hint_new_tags;
  confirmed_frames += o.confirmed_frames;
  suspended_frames += o.suspended_frames;
  trusted_frames += o.trusted_frames;
  for (int i = 0; i < 4; ++i) trust_breaks[i] += o.trust_breaks[i];
  trusted_missed_hinted += o.trusted_missed_hinted;
  trusted_missed_unhinted += o.trusted_missed_unhinted;
  unhinted_unseen_max = std::max(unhinted_unseen_max, o.unhinted_unseen_max);
  for (const auto& n : o.notes)
    if (notes.size() < 20) notes.push_back(n);
  for (const auto& n : o.diag)
    if (diag.size() < 10) diag.push_back(n);
}

namespace {
// Is the quad (+40 px exactness pad on sides that are not image edges) inside one of `rects`?
bool covered(const Detection& f, const std::vector<Roi>& rects, int W, int H) {
  double x0 = 1e9, y0 = 1e9, x1 = -1e9, y1 = -1e9;
  for (int k = 0; k < 4; ++k) {
    x0 = std::min(x0, f.corners[k][0]), x1 = std::max(x1, f.corners[k][0]);
    y0 = std::min(y0, f.corners[k][1]), y1 = std::max(y1, f.corners[k][1]);
  }
  auto ok = [](double lo, double hi, int a, int b, int lim) {
    return (a == 0 || lo - 40 >= a) && (b == lim || hi + 40 <= b);
  };
  for (const Roi& r : rects)
    if (ok(x0, x1, r.x0, r.x1, W) && ok(y0, y1, r.y0, r.y1, H)) return true;
  return false;
}
}  // namespace

void eval_sequence(const SequenceSpec& spec, const DetectorConfig& cfg, const TrackingConfig& tc, SeqStats& st,
                   const HintSpec& hs) {
  SequenceRenderer seq(spec);
  Detector full(cfg);
  TrackingDetector trk(cfg, tc);
  Gray8 img;
  std::vector<Detection> fd, td, prev_td;
  std::vector<TagHint> hv;
  const bool use_hints = hs.mode != "none";
  TrustBreak prev_break = TrustBreak::None;
  std::map<int, int> unseen;  // unhinted tag id -> consecutive frames in full frame but unreported
  int ref_frame = 0;  // gyro mode: last frame with a detection (vision pose fix)
  struct Episode {
    int start = -1;
    bool done = false;
  };
  std::map<int, Episode> ep;  // by id (ids are unique within a sequence)
  using Clock = std::chrono::steady_clock;
  for (int i = 0; i < seq.frames(); ++i) {
    seq.render(i, img);
    if (use_hints) seq.hints(i, hs, ref_frame, hv);
    auto t0 = Clock::now();
    full.detect(img.view(), fd);
    auto t1 = Clock::now();
    // Non-null even when empty: "pose known, no tag predicted" (map-trusted mode).
    static const TagHint no_hint{};
    if (use_hints) trk.detect(img.view(), seq.timestamp_us(i), hv.empty() ? &no_hint : hv.data(), hv.size(), td);
    else trk.detect(img.view(), seq.timestamp_us(i), td);
    auto t2 = Clock::now();
    if (!td.empty()) ref_frame = i;
    st.full_us.push_back(std::chrono::duration<double, std::micro>(t1 - t0).count());
    st.track_us.push_back(std::chrono::duration<double, std::micro>(t2 - t1).count());
    const TrackingFrameInfo& fi = trk.last_frame_info();
    ++st.frames;
    ++st.mode_count[static_cast<int>(fi.mode)];
    ++st.reason_count[static_cast<int>(fi.reason)];
    st.modes.push_back(static_cast<uint8_t>(fi.mode));
    st.pixel_fraction_sum += fi.pixel_fraction;
    st.rois_sum += fi.num_rois;
    st.hints_sum += fi.num_hints;
    st.hinted_tracks_sum += fi.hinted_tracks;
    st.hint_rois_sum += fi.hint_rois;
    st.hint_new_tags += static_cast<int>(fi.hint_new_tags);
    if (fi.hinted_tracks > 0 && fi.mode == TrackingMode::Tracked) {
      st.hint_residual_sum += fi.hint_residual_px;
      ++st.hint_residual_n;
    }
    st.confirmed_frames += fi.hints_confirmed;
    st.suspended_frames += fi.hints_suspended > 0;
    st.trusted_frames += fi.hints_trusted;
    if (fi.trust_break_reason != TrustBreak::None && prev_break == TrustBreak::None)
      ++st.trust_breaks[static_cast<int>(fi.trust_break_reason)];
    prev_break = fi.trust_break_reason;
    char note[256];
    // (b) identity of everything the tracker reports.
    for (const Detection& d : td) {
      bool ok = false;
      for (const Detection& f : fd) ok = ok || same_detection(d, f);
      if (!ok) {
        ++st.not_identical;
        std::snprintf(note, sizeof note, "%s/%s seed %llu frame %d: tag %d not identical to full frame (mode %s)",
                      spec.scene.c_str(), spec.motion.c_str(), (unsigned long long)spec.seed, i, d.id,
                      tracking_mode_name(fi.mode));
        if (st.notes.size() < 20) st.notes.push_back(note);
      }
    }
    // (a) and new-tag delays.
    auto has = [](const std::vector<Detection>& v, int id) {
      for (const Detection& d : v)
        if (d.id == id) return true;
      return false;
    };
    for (const Detection& f : fd) {
      ++st.full_tags;
      const bool in_t = has(td, f.id);
      st.both_tags += in_t;
      bool f_hinted = false;
      for (const TagHint& hh : hv) f_hinted = f_hinted || hh.id == f.id;
      if (fi.hints_trusted && !in_t) ++(f_hinted ? st.trusted_missed_hinted : st.trusted_missed_unhinted);
      if (use_hints && !f_hinted) {
        int& u = unseen[f.id];
        u = in_t ? 0 : u + 1;
        st.unhinted_unseen_max = std::max(st.unhinted_unseen_max, u);
      }
      Episode& e = ep[f.id];
      if (e.start < 0) e = Episode{i, false};
      if (!e.done && in_t) {
        st.delays.push_back(i - e.start);
        e.done = true;
        if (i - e.start > 10 && st.diag.size() < 10) {
          std::snprintf(note, sizeof note, "%s/%s seed %llu: slow new tag %d, in full frame from frame %d, reported at %d (hints %u, hint windows %u, band %d)",
                        spec.scene.c_str(), spec.motion.c_str(), (unsigned long long)spec.seed, f.id, e.start, i,
                        fi.num_hints, fi.hint_rois, fi.band);
          st.diag.push_back(note);
        }
      }
      if (!in_t && has(prev_td, f.id)) {
        ++st.tracked_lost;
        std::vector<Roi> rects = trk.last_rois();
        Roi b;
        if (trk.last_band(b)) rects.push_back(b);
        std::snprintf(note, sizeof note,
                      "%s/%s seed %llu frame %d: tracked tag %d lost (mode %s, reason %s; lost %u research %u; %s; "
                      "at %.0f,%.0f)",
                      spec.scene.c_str(), spec.motion.c_str(), (unsigned long long)spec.seed, i, f.id,
                      tracking_mode_name(fi.mode), tracking_fallback_name(fi.reason), fi.lost_tags, fi.research_rois,
                      covered(f, rects, img.width, img.height) ? "inside a searched window (unprovable)"
                                                               : "outside all searched windows",
                      f.center[0], f.center[1]);
        if (st.notes.size() < 20) st.notes.push_back(note);
      }
    }
    for (auto& [id, e] : ep) {
      if (e.start >= 0 && !has(fd, id)) {
        if (!e.done) {
          ++st.never_found;
          st.never_found_len.push_back(i - e.start);
        }
        e = Episode{};
      }
    }
    if (fi.mode == TrackingMode::FallbackFull &&
        (fi.reason == TrackingFallback::TagLost || fi.reason == TrackingFallback::NotProvable)) {
      bool gone = false;
      for (const Detection& p : prev_td) gone = gone || !has(fd, p.id);
      ++(gone ? st.lost_genuine : st.lost_window);
      if (!gone) {
        std::vector<Roi> rects = trk.last_rois();
        Roi b;
        if (trk.last_band(b)) rects.push_back(b);
        bool outside = false;
        for (const Detection& p : prev_td)
          for (const Detection& f : fd)
            if (f.id == p.id && !covered(f, rects, img.width, img.height)) outside = true;
        ++(outside ? st.lost_outside : st.lost_inside);
      }
    }
    prev_td = td;
  }
  for (auto& [id, e] : ep)
    if (e.start >= 0 && !e.done) {
      ++st.never_found;
      st.never_found_len.push_back(seq.frames() - e.start);
    }
}

}  // namespace orion::synth
