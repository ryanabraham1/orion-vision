// Temporal tracking (orion/tracking.h):
//   1. exact window mode: provable window detections are bit-identical to the full frame, and a
//      tag deep inside a window is always provable (incl. windows not on the tile grid, windows
//      touching image edges, clutter);
//   2. never-lose / identity property over random short sequences (default and strict policy),
//      against full-frame detection of every frame;
//   3. fallback triggers (first frame, time backwards / gap, size change, config change,
//      disabled, unsupported config, nothing tracked, interval) and search-geometry accessors;
//   4. determinism (1 vs 2 threads, repeated runs);
//   5. no heap allocation in detect() after warm-up (also with hints);
//   6. map-guided hints: identity / never-lose with pose, gyro, adversarial and garbage hints on
//      all motions; no-hint equivalence; a speculative window finds an entering tag on its first
//      frame; suspension after a hint-predicted track is lost; band coverage when the band count
//      switches.
#include <atomic>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <new>

#include "backend.h"
#include "check.h"
#include "dataset.h"
#include "orion/tracking.h"
#include "prng.h"
#include "seq_eval.h"
#include "sequence.h"

static std::atomic<long> g_allocs{0};
static std::atomic<bool> g_count{false};
static bool g_pattern_fit = false;  // --pattern-fit: every test with DetectorConfig::pattern_fit

void* operator new(std::size_t n) {
  if (g_count.load(std::memory_order_relaxed)) g_allocs.fetch_add(1, std::memory_order_relaxed);
  if (void* p = std::malloc(n ? n : 1)) return p;
  throw std::bad_alloc();
}
void* operator new[](std::size_t n) {
  if (g_count.load(std::memory_order_relaxed)) g_allocs.fetch_add(1, std::memory_order_relaxed);
  if (void* p = std::malloc(n ? n : 1)) return p;
  throw std::bad_alloc();
}
void operator delete(void* p) noexcept { std::free(p); }
void operator delete[](void* p) noexcept { std::free(p); }
void operator delete(void* p, std::size_t) noexcept { std::free(p); }
void operator delete[](void* p, std::size_t) noexcept { std::free(p); }

using namespace orion;
using synth::same_detection;

namespace {

double scale() {
  const char* s = std::getenv("ORION_ROBUST_SCALE");
  const double v = s ? std::atof(s) : 1.0;
  return v > 0 ? v : 1.0;
}

void quad_bbox(const Detection& d, double& x0, double& y0, double& x1, double& y1) {
  x0 = y0 = 1e300;
  x1 = y1 = -1e300;
  for (int k = 0; k < 4; ++k) {
    x0 = std::min(x0, d.corners[k][0]), x1 = std::max(x1, d.corners[k][0]);
    y0 = std::min(y0, d.corners[k][1]), y1 = std::max(y1, d.corners[k][1]);
  }
}

// 1. Exact window mode against the full frame.
void test_window_identity() {
  DetectorConfig cfg;
  cfg.backend = DetectorBackend::Fast;
  cfg.pattern_fit = g_pattern_fit;
  std::unique_ptr<detail::Backend> be;
  DetectorBackend kind;
  detail::apply_backend_config(cfg, be, kind);
  CHECK(be->exact_supported());
  const char* scenes[] = {"typical", "clutter", "far"};
  const int n = std::max(3, static_cast<int>(12 * scale()));
  int provable = 0, deep = 0;
  for (int i = 0; i < n; ++i) {
    synth::Frame f;
    synth::generate_bench_frame(scenes[i % 3], 4242, i, 1600, 1200, f);
    std::vector<Detection> full, raw, unprov;
    DetectorTimings t{};
    be->detect(f.img.view(), nullptr, 0, full, t);
    for (size_t k = 0; k < full.size(); ++k) {
      double x0, y0, x1, y1;
      quad_bbox(full[k], x0, y0, x1, y1);
      const double side = std::max(x1 - x0, y1 - y0);
      // Odd window offsets (not on the 4-px grid) and margins from tight to generous.
      for (double margin : {3.0, 0.25 * side + 41, 0.5 * side + 43}) {
        Roi r;
        r.x0 = std::max(0, static_cast<int>(x0 - margin) - static_cast<int>(k % 3));
        r.y0 = std::max(0, static_cast<int>(y0 - margin) - 1);
        r.x1 = std::min(f.img.width, static_cast<int>(x1 + margin) + 2);
        r.y1 = std::min(f.img.height, static_cast<int>(y1 + margin) + static_cast<int>(k % 2));
        raw.clear();
        unprov.clear();
        be->detect_exact(f.img.view(), &r, 1, raw, unprov, t);
        for (const Detection& d : raw) {
          bool ok = false;
          for (const Detection& g : full) ok = ok || same_detection(d, g);
          CHECK_MSG(ok, "frame %d tag %d: provable window detection differs from full frame", i, d.id);
          provable += ok;
        }
        if (margin > 0.5 * side + 42) {
          bool found = false;
          for (const Detection& d : raw) found = found || same_detection(d, full[k]);
          // Deep inside the window (>= 0.5 side + 40 px pad) => provable (barring work caps).
          CHECK_MSG(found || t.capped, "frame %d tag %d not provable in window with margin %.0f", i, full[k].id,
                    margin);
          deep += found;
        }
      }
    }
  }
  std::printf("window identity: %d provable window detections identical, %d deep tags all provable\n", provable,
              deep);
  CHECK(deep > 0);
}

// 2. Never-lose / identity over random short sequences.
void test_sequences() {
  const int count = std::max(1, static_cast<int>(3 * scale()));
  const char* motions[] = {"drive", "spin", "mixed", "static"};
  for (bool strict : {false, true}) {
    synth::SeqStats total;
    for (int k = 0; k < count; ++k)
      for (const char* scene : {"typical", "clutter"})
        for (const char* mo : motions) {
          synth::SequenceSpec sp;
          sp.scene = scene;
          sp.motion = mo;
          sp.seed = 777000 + static_cast<uint64_t>(k);
          sp.frames = 30;
          sp.width = 800;
          sp.height = 600;
          DetectorConfig cfg;
          cfg.backend = DetectorBackend::Fast;
          cfg.pattern_fit = g_pattern_fit;
          TrackingConfig tc;
          tc.strict_rerun = strict;
          synth::SeqStats st;
          synth::eval_sequence(sp, cfg, tc, st);
          total.add(st);
        }
    std::printf("sequences (%s): %d frames, modes full %d tracked %d fallback %d, lost %d, not identical %d\n",
                strict ? "strict" : "default", total.frames, total.mode_count[0], total.mode_count[1],
                total.mode_count[2], total.tracked_lost, total.not_identical);
    for (const auto& n : total.notes) std::printf("  %s\n", n.c_str());
    CHECK(total.not_identical == 0);
    CHECK(total.tracked_lost == 0);
    CHECK(total.mode_count[1] > 0);
    if (!strict) CHECK(total.mode_count[2] == 0);  // default policy never re-runs a frame
  }
}

struct Seq {
  std::vector<synth::Gray8> frames;
  std::vector<int64_t> ts;
  std::shared_ptr<synth::SequenceRenderer> renderer;  // for hints
};

Seq render(const char* scene, const char* motion, int n, int w, int h, uint64_t seed) {
  synth::SequenceSpec sp;
  sp.scene = scene;
  sp.motion = motion;
  sp.seed = seed;
  sp.frames = n;
  sp.width = w;
  sp.height = h;
  Seq s;
  s.renderer = std::make_shared<synth::SequenceRenderer>(sp);
  s.frames.resize(static_cast<size_t>(n));
  for (int i = 0; i < n; ++i) {
    s.renderer->render(i, s.frames[static_cast<size_t>(i)]);
    s.ts.push_back(s.renderer->timestamp_us(i));
  }
  return s;
}

// 3. Fallback triggers and accessors.
void test_triggers() {
  Seq s = render("typical", "drive", 12, 800, 600, 31337);
  DetectorConfig cfg;
  cfg.backend = DetectorBackend::Fast;
  cfg.pattern_fit = g_pattern_fit;
  TrackingDetector trk(cfg, {});
  std::vector<Detection> out;
  auto run = [&](int i, int64_t ts) {
    trk.detect(s.frames[static_cast<size_t>(i)].view(), ts, out);
    return trk.last_frame_info();
  };
  TrackingFrameInfo fi = run(0, s.ts[0]);
  CHECK(fi.mode == TrackingMode::Full && fi.reason == TrackingFallback::FirstFrame);
  CHECK(trk.last_rois().empty());
  Roi b;
  CHECK(!trk.last_band(b));
  CHECK(fi.num_tracks > 0);
  fi = run(1, s.ts[1]);  // no velocity yet => one more full scan
  CHECK(fi.mode == TrackingMode::Full && fi.reason == TrackingFallback::FirstFrame);
  fi = run(2, s.ts[2]);
  CHECK_MSG(fi.mode == TrackingMode::Tracked, "mode %s reason %s", tracking_mode_name(fi.mode),
            tracking_fallback_name(fi.reason));
  CHECK(fi.num_rois == trk.last_rois().size());
  CHECK(trk.last_band(b) == (fi.band >= 0));
  if (fi.band >= 0) CHECK(b.x0 == 0 && b.x1 == 800 && b.y0 >= 0 && b.y1 <= 600 && b.y1 > b.y0);
  for (const Roi& r : trk.last_rois()) CHECK(r.x0 >= 0 && r.y0 >= 0 && r.x1 <= 800 && r.y1 <= 600 && r.x1 > r.x0);
  CHECK(fi.pixel_fraction > 0 && fi.pixel_fraction < 1);
  fi = run(3, s.ts[2]);
  CHECK(fi.reason == TrackingFallback::TimeBackwards && fi.mode == TrackingMode::Full);
  fi = run(4, s.ts[2] + 500000);
  CHECK(fi.reason == TrackingFallback::TimeGap);
  // Size change.
  synth::Gray8 small(640, 480);
  std::memset(small.buf.data(), 128, small.buf.size());
  fi = run(5, s.ts[5]);
  trk.detect(small.view(), s.ts[5] + 16000, out);
  CHECK(trk.last_frame_info().reason == TrackingFallback::SizeChanged);
  // Nothing tracked (uniform image).
  trk.detect(small.view(), s.ts[5] + 32000, out);
  CHECK(trk.last_frame_info().reason == TrackingFallback::NoTracks);
  // Config changes reset.
  trk.set_config(cfg);
  fi = run(6, s.ts[6]);
  CHECK(fi.reason == TrackingFallback::FirstFrame);
  trk.reset();
  fi = run(7, s.ts[7]);
  CHECK(fi.reason == TrackingFallback::FirstFrame);
  // Interval.
  TrackingConfig tc;
  tc.full_scan_interval = 3;
  trk.set_tracking_config(tc);
  int intervals = 0;
  for (int i = 0; i < 12; ++i)
    intervals += run(i, s.ts[static_cast<size_t>(i)] + 10000000).reason == TrackingFallback::Interval;
  CHECK(intervals >= 2);
  // Disabled: plain detector.
  tc = TrackingConfig{};
  tc.enabled = false;
  trk.set_tracking_config(tc);
  Detector det(cfg);
  std::vector<Detection> ref;
  for (int i = 0; i < 4; ++i) {
    fi = run(i, s.ts[static_cast<size_t>(i)] + 20000000);
    det.detect(s.frames[static_cast<size_t>(i)].view(), ref);
    CHECK(fi.reason == TrackingFallback::Disabled && fi.mode == TrackingMode::Full);
    CHECK(out.size() == ref.size());
    for (size_t k = 0; k < std::min(out.size(), ref.size()); ++k) CHECK(same_detection(out[k], ref[k]));
  }
  // Unsupported configuration (decimation).
  DetectorConfig dec = cfg;
  dec.quad_decimate = 2.0f;
  TrackingDetector td(dec, {});
  for (int i = 0; i < 3; ++i) {
    td.detect(s.frames[static_cast<size_t>(i)].view(), s.ts[static_cast<size_t>(i)], out);
    CHECK(td.last_frame_info().reason == TrackingFallback::Unsupported);
  }
  // Reference backend: unsupported too.
  DetectorConfig refc;
  refc.backend = DetectorBackend::Reference;
  TrackingDetector tr(refc, {});
  tr.detect(s.frames[0].view(), s.ts[0], out);
  tr.detect(s.frames[1].view(), s.ts[1], out);
  CHECK(tr.last_frame_info().reason == TrackingFallback::Unsupported);
  CHECK(std::strcmp(tracking_mode_name(TrackingMode::FallbackFull), "fallback_full") == 0);
  CHECK(std::strcmp(tracking_fallback_name(TrackingFallback::RoiAreaTooLarge), "roi_area") == 0);
}

// 4. Determinism: 1 vs 2 threads and repeated runs give identical results and identical modes.
// 5. No allocation after warm-up.
void test_determinism_and_alloc() {
  Seq s = render("clutter", "mixed", 40, 1280, 720, 4711);
  std::vector<std::vector<Detection>> res[3];
  std::vector<int> modes[3];
  for (int run = 0; run < 3; ++run) {
    DetectorConfig cfg;
    cfg.backend = DetectorBackend::Fast;
    cfg.pattern_fit = g_pattern_fit;
    cfg.threads = run == 1 ? 2 : 1;
    TrackingDetector trk(cfg, {});
    std::vector<Detection> out;
    out.reserve(64);
    for (size_t i = 0; i < s.frames.size(); ++i) {
      trk.detect(s.frames[i].view(), s.ts[i], out);
      res[run].push_back(out);
      modes[run].push_back(static_cast<int>(trk.last_frame_info().mode) * 100 +
                           static_cast<int>(trk.last_frame_info().reason));
    }
    if (run == 2) {
      // Warm-up done (whole sequence once); replay it after reset() with allocation counting.
      for (int warm = 0; warm < 2; ++warm) {
        trk.reset();
        for (size_t i = 0; i < s.frames.size(); ++i) trk.detect(s.frames[i].view(), s.ts[i], out);
      }
      trk.reset();
      g_allocs = 0;
      g_count = true;
      for (size_t i = 0; i < s.frames.size(); ++i) {
        trk.detect(s.frames[i].view(), s.ts[i], out);
        (void)trk.last_rois();
      }
      g_count = false;
      std::printf("alloc: %ld allocations in %zu tracking detect() calls after warm-up\n", g_allocs.load(),
                  s.frames.size());
      CHECK(g_allocs.load() == 0);
      // With hints (pose, gyro-like stale and garbage), after a warm-up pass with each.
      for (const char* mode : {"pose", "garbage"}) {
        synth::HintSpec hs;
        hs.mode = mode;
        std::vector<std::vector<TagHint>> hv(s.frames.size());
        for (size_t i = 0; i < s.frames.size(); ++i) s.renderer->hints(static_cast<int>(i), hs, 0, hv[i]);
        for (int warm = 0; warm < 2; ++warm) {
          trk.reset();
          for (size_t i = 0; i < s.frames.size(); ++i) trk.detect(s.frames[i].view(), s.ts[i], hv[i].data(), hv[i].size(), out);
        }
        trk.reset();
        uint32_t hinted = 0;
        g_allocs = 0;
        g_count = true;
        for (size_t i = 0; i < s.frames.size(); ++i) {
          trk.detect(s.frames[i].view(), s.ts[i], hv[i].data(), hv[i].size(), out);
          hinted += trk.last_frame_info().hinted_tracks + trk.last_frame_info().hint_rois;
        }
        g_count = false;
        std::printf("alloc (%s hints): %ld allocations after warm-up (%u hinted windows)\n", mode, g_allocs.load(),
                    hinted);
        CHECK(g_allocs.load() == 0);
      }
    }
  }
  for (int run = 1; run < 3; ++run) {
    CHECK(modes[run] == modes[0]);
    for (size_t i = 0; i < s.frames.size(); ++i) {
      CHECK(res[run][i].size() == res[0][i].size());
      for (size_t k = 0; k < std::min(res[run][i].size(), res[0][i].size()); ++k)
        CHECK(same_detection(res[run][i][k], res[0][i][k]));
    }
  }
  int tracked = 0;
  for (int m : modes[0]) tracked += m / 100 == 1;
  std::printf("determinism: %zu frames (%d tracked) identical across 1/2 threads and runs\n", s.frames.size(),
              tracked);
  CHECK(tracked > 0);
}


// 6a. Identity / never-lose with hints of every kind, on all motions and both scenes.
void test_hint_sequences() {
  const int count = std::max(1, static_cast<int>(2 * scale()));
  const char* motions[] = {"drive", "spin", "mixed", "static"};
  for (const char* mode : {"pose", "gyro", "adversarial", "garbage"}) {
    synth::SeqStats total;
    synth::HintSpec hs;
    hs.mode = mode;
    if (std::strcmp(mode, "adversarial") == 0) {
      hs.mode = "pose";
      hs.pos_bias_m = 1.0;
      hs.yaw_bias_deg = 20.0;
      hs.wrong_ids = true;
    }
    for (int k = 0; k < count; ++k)
      for (const char* scene : {"typical", "clutter"})
        for (const char* mo : motions) {
          synth::SequenceSpec sp;
          sp.scene = scene;
          sp.motion = mo;
          sp.seed = 778000 + static_cast<uint64_t>(k);
          sp.frames = 30;
          sp.width = 800;
          sp.height = 600;
          DetectorConfig cfg;
          cfg.backend = DetectorBackend::Fast;
          cfg.pattern_fit = g_pattern_fit;
          synth::SeqStats st;
          synth::eval_sequence(sp, cfg, {}, st, hs);
          total.add(st);
        }
    std::printf("hint sequences (%s): %d frames, modes full %d tracked %d fallback %d, lost %d, not identical %d, "
                "hinted tracks %.0f, hint windows %.0f, hint new tags %d, confirmed %d, suspended %d\n",
                mode, total.frames, total.mode_count[0], total.mode_count[1], total.mode_count[2], total.tracked_lost,
                total.not_identical, total.hinted_tracks_sum, total.hint_rois_sum, total.hint_new_tags,
                total.confirmed_frames, total.suspended_frames);
    for (const auto& n : total.notes) std::printf("  %s\n", n.c_str());
    CHECK(total.not_identical == 0);
    CHECK(total.tracked_lost == 0);
    CHECK(total.mode_count[1] > 0);
    CHECK(total.mode_count[2] == 0);
    CHECK(total.hints_sum > 0);
    if (hs.mode == "pose" && !hs.wrong_ids) CHECK(total.hinted_tracks_sum > 0 && total.confirmed_frames > 0);
  }
}

bool same_info(const TrackingFrameInfo& a, const TrackingFrameInfo& b) {
  return a.mode == b.mode && a.reason == b.reason && a.num_rois == b.num_rois && a.band == b.band &&
         a.pixel_fraction == b.pixel_fraction && a.num_tracks == b.num_tracks && a.new_tags == b.new_tags &&
         a.frames_since_full == b.frames_since_full && a.lost_tags == b.lost_tags &&
         a.research_rois == b.research_rois && a.num_hints == b.num_hints && a.hinted_tracks == b.hinted_tracks &&
         a.hint_rois == b.hint_rois && a.hint_new_tags == b.hint_new_tags &&
         a.hint_residual_px == b.hint_residual_px && a.hints_confirmed == b.hints_confirmed &&
         a.hints_suspended == b.hints_suspended && a.hints_trusted == b.hints_trusted &&
         a.trust_break_reason == b.trust_break_reason;
}

// 6b. Without hints (none passed, an empty list, or use_hints = false) the tracker is exactly the
// hint-less tracker: same detections, frame info and search geometry on every frame.
void test_hint_no_hint_equivalence() {
  Seq s = render("clutter", "mixed", 40, 800, 600, 9090);
  DetectorConfig cfg;
  cfg.backend = DetectorBackend::Fast;
  cfg.pattern_fit = g_pattern_fit;
  TrackingConfig off;
  off.use_hints = false;
  TrackingDetector a(cfg, {}), b(cfg, {}), c(cfg, off);
  std::vector<Detection> oa, ob, oc;
  synth::HintSpec hs;
  hs.mode = "pose";
  std::vector<TagHint> hv;
  int tracked = 0;
  for (size_t i = 0; i < s.frames.size(); ++i) {
    s.renderer->hints(static_cast<int>(i), hs, 0, hv);
    a.detect(s.frames[i].view(), s.ts[i], oa);
    b.detect(s.frames[i].view(), s.ts[i], hv.data(), 0, ob);
    c.detect(s.frames[i].view(), s.ts[i], hv.data(), hv.size(), oc);
    for (TrackingDetector* t : {&b, &c}) {
      const std::vector<Detection>& o = t == &b ? ob : oc;
      CHECK(o.size() == oa.size());
      for (size_t k = 0; k < std::min(o.size(), oa.size()); ++k) CHECK(same_detection(o[k], oa[k]));
      CHECK(same_info(t->last_frame_info(), a.last_frame_info()));
      CHECK(t->last_frame_info().num_hints == 0 && t->last_frame_info().hinted_tracks == 0);
      const auto& ra = a.last_rois();
      const auto& rb = t->last_rois();
      CHECK(ra.size() == rb.size());
      for (size_t k = 0; k < std::min(ra.size(), rb.size()); ++k)
        CHECK(ra[k].x0 == rb[k].x0 && ra[k].y0 == rb[k].y0 && ra[k].x1 == rb[k].x1 && ra[k].y1 == rb[k].y1);
    }
    tracked += a.last_frame_info().mode == TrackingMode::Tracked;
  }
  std::printf("no-hint equivalence: %zu frames (%d tracked) identical incl. frame info and windows\n",
              s.frames.size(), tracked);
  CHECK(tracked > 0);
}

// 6c. Exact hints: a tag entering the view is found on its first frame by its speculative window,
// where the hint-less tracker relies on the band. Spin sequences (tags sweep in fast).
void test_hint_entering_tag() {
  int first_frame_hint = 0, episodes_none = 0, episodes_hint = 0, zero_none = 0, zero_hint = 0;
  for (uint64_t seed = 0; seed < 4; ++seed) {
    synth::SequenceSpec sp;
    sp.scene = "typical";
    sp.motion = "spin";
    sp.seed = 5150 + seed;
    sp.frames = 40;
    sp.width = 800;
    sp.height = 600;
    DetectorConfig cfg;
    cfg.backend = DetectorBackend::Fast;
    cfg.pattern_fit = g_pattern_fit;
    TrackingConfig tc;
    tc.scan_bands = 0;  // no band: only the speculative windows can find a new tag on a tracked frame
    synth::HintSpec exact;
    exact.mode = "pose";
    exact.pos_bias_m = exact.yaw_bias_deg = exact.time_jitter_s = 0;
    synth::SeqStats none, hinted;
    synth::eval_sequence(sp, cfg, tc, none);
    synth::eval_sequence(sp, cfg, tc, hinted, exact);
    CHECK(none.tracked_lost == 0 && none.not_identical == 0);
    CHECK(hinted.tracked_lost == 0 && hinted.not_identical == 0);
    first_frame_hint += hinted.hint_new_tags;
    episodes_none += static_cast<int>(none.delays.size());
    episodes_hint += static_cast<int>(hinted.delays.size());
    for (int d : none.delays) zero_none += d == 0;
    for (int d : hinted.delays) zero_hint += d == 0;
  }
  std::printf("entering tags (spin, no band): first-frame finds %d/%d without hints, %d/%d with exact hints "
              "(%d via speculative windows)\n",
              zero_none, episodes_none, zero_hint, episodes_hint, first_frame_hint);
  CHECK(first_frame_hint > 0);
  CHECK(zero_hint > zero_none);
}

// 6d. A hint jump (wrong pose): the hints disagree with the tracks (or a hint-predicted track is
// missing from its window and re-found by the re-search). Every tag is still reported, and hints
// are then ignored for hint_suspend_frames frames.
void test_hint_suspension() {
  Seq s = render("typical", "drive", 40, 800, 600, 2468);
  DetectorConfig cfg;
  cfg.backend = DetectorBackend::Fast;
  cfg.pattern_fit = g_pattern_fit;
  TrackingConfig tc;
  tc.hint_suspend_frames = 5;
  tc.scan_bands = 0;
  TrackingDetector trk(cfg, tc);
  Detector full(cfg);
  std::vector<Detection> out, fd, prev;
  synth::HintSpec hs;
  hs.mode = "pose";
  std::vector<TagHint> hv;
  int lost_at = -1, suspended = 0, resumed = -1;
  for (size_t i = 0; i < s.frames.size(); ++i) {
    s.renderer->hints(static_cast<int>(i), hs, 0, hv);
    if (i >= 15)
      for (TagHint& h : hv)
        for (auto& c : h.corners) c[0] += 300, c[1] -= 120;  // the pose jumps
    trk.detect(s.frames[i].view(), s.ts[i], hv.data(), hv.size(), out);
    full.detect(s.frames[i].view(), fd);
    const TrackingFrameInfo& fi = trk.last_frame_info();
    for (const Detection& d : out) {
      bool ok = false;
      for (const Detection& f : fd) ok = ok || same_detection(d, f);
      CHECK(ok);
    }
    for (const Detection& p : prev)
      for (const Detection& f : fd)
        if (f.id == p.id) {
          bool in = false;
          for (const Detection& d : out) in = in || d.id == f.id;
          CHECK_MSG(in, "frame %zu: tracked tag %d lost", i, f.id);
        }
    prev = out;
    if (lost_at < 0 && fi.hints_suspended == 5) {
      lost_at = static_cast<int>(i);
      CHECK(i >= 15);
    } else if (lost_at >= 0 && resumed < 0) {
      if (fi.num_hints == 0) {
        ++suspended;
        CHECK(fi.hints_suspended == static_cast<uint32_t>(5 - suspended));
        CHECK(fi.hinted_tracks == 0 && fi.hint_rois == 0);
      } else {
        resumed = static_cast<int>(i);
      }
    }
  }
  std::printf("suspension: hint-predicted track lost at frame %d, hints ignored for %d frames, resumed at %d\n",
              lost_at, suspended, resumed);
  CHECK(lost_at >= 15);
  CHECK(suspended == 5);
  CHECK(resumed == lost_at + 6);
}

// 6d'. When the hints stop (no pose any more), so do their speculative windows: last_rois() is what was
// searched on this frame, so its area is the frame's pixel fraction.
void test_hint_windows_end_with_hints() {
  Seq s = render("typical", "spin", 40, 800, 600, 5150);
  DetectorConfig cfg;
  cfg.backend = DetectorBackend::Fast;
  cfg.pattern_fit = g_pattern_fit;
  TrackingConfig tc;
  tc.scan_bands = 0;
  TrackingDetector trk(cfg, tc);
  std::vector<Detection> out;
  synth::HintSpec hs;
  hs.mode = "pose";
  std::vector<TagHint> hv;
  int checked = 0;
  uint32_t speculative = 0;
  for (size_t i = 0; i < s.frames.size(); ++i) {
    s.renderer->hints(static_cast<int>(i), hs, 0, hv);
    const bool hinted = i % 6 < 3;
    trk.detect(s.frames[i].view(), s.ts[i], hinted ? hv.data() : nullptr, hinted ? hv.size() : 0, out);
    const TrackingFrameInfo& fi = trk.last_frame_info();
    speculative += fi.hint_rois;
    if (fi.mode != TrackingMode::Tracked) continue;
    double area = 0;
    for (const Roi& r : trk.last_rois()) area += static_cast<double>(r.x1 - r.x0) * (r.y1 - r.y0);
    CHECK_MSG(std::fabs(area / (800.0 * 600.0) - fi.pixel_fraction) < 1e-4, "frame %zu (%s): windows cover %.4f, searched %.4f",
              i, hinted ? "hints" : "no hints", area / (800.0 * 600.0), static_cast<double>(fi.pixel_fraction));
    if (!hinted) ++checked;
  }
  CHECK(speculative > 0);
  CHECK(checked > 5);
}

// 6e. The rotating band keeps covering the whole image while its count switches between
// scan_bands and hinted_scan_bands (hints given / withheld in a random pattern): every row is
// scanned within hinted_scan_bands + 1 consecutive tracked frames, and the band index is valid.
void test_hint_band_switching() {
  Seq s = render("typical", "static", 90, 800, 600, 1357);
  DetectorConfig cfg;
  cfg.backend = DetectorBackend::Fast;
  cfg.pattern_fit = g_pattern_fit;
  TrackingConfig tc;
  TrackingDetector trk(cfg, tc);
  std::vector<Detection> out;
  synth::HintSpec hs;
  hs.mode = "pose";
  hs.pos_bias_m = hs.yaw_bias_deg = hs.time_jitter_s = 0;
  std::vector<TagHint> hv;
  synth::Rng r(99);
  std::vector<int> last_seen(600, -1);  // last tracked-frame index that scanned each row
  int k = 0, switches = 0, prev_h = -1, worst = 0;
  for (size_t i = 0; i < s.frames.size(); ++i) {
    const bool give = synth::coin(r, 0.6);
    s.renderer->hints(static_cast<int>(i), hs, 0, hv);
    trk.detect(s.frames[i].view(), s.ts[i], hv.data(), give ? hv.size() : 0, out);
    const TrackingFrameInfo& fi = trk.last_frame_info();
    if (fi.mode != TrackingMode::Tracked) {
      std::fill(last_seen.begin(), last_seen.end(), k);  // a full scan covers everything
      ++k;
      continue;
    }
    Roi b;
    CHECK(trk.last_band(b));
    const int h = b.y1 - b.y0;
    CHECK(fi.band >= 0 && fi.band < tc.hinted_scan_bands);
    if (prev_h >= 0 && h != prev_h) ++switches;
    prev_h = h;
    for (int y = std::max(0, b.y0); y < std::min(600, b.y1); ++y) last_seen[static_cast<size_t>(y)] = k;
    if (k > tc.hinted_scan_bands + 1)
      for (int y = 0; y < 600; ++y) worst = std::max(worst, k - last_seen[static_cast<size_t>(y)]);
    ++k;
  }
  std::printf("band switching: %d tracked/full frames, %d band height switches, oldest row age %d frames\n", k,
              switches, worst);
  CHECK(switches >= 4);
  CHECK(worst <= tc.hinted_scan_bands);
}
// 7. Map-trusted mode (trust_hints): reported tags stay bit-identical to the full frame; trusted
// frames search windows only (no band) and cost less; an unhinted tag seen by a full scan, or
// hints going away, breaks trust; off is exactly the hinted tracker; zero work when the map
// predicts nothing.
void test_trust_mode() {
  DetectorConfig cfg;
  cfg.backend = DetectorBackend::Fast;
  cfg.pattern_fit = g_pattern_fit;
  TrackingConfig base, tr;
  tr.trust_hints = true;
  tr.trusted_full_scan_interval = 15;
  tr.trust_suspend_frames = 6;
  synth::HintSpec hs;
  hs.mode = "pose";
  hs.pos_bias_m = 0.02, hs.yaw_bias_deg = 0.3;
  static const TagHint none{};
  double px_base = 0, px_trust = 0;
  int frames = 0, trusted = 0, full_tags = 0, both = 0, breaks = 0;
  for (const char* motion : {"drive", "spin", "static"}) {
    Seq s = render("typical", motion, 60, 800, 600, 4242);
    Detector full(cfg);
    TrackingDetector a(cfg, base), b(cfg, tr);
    std::vector<Detection> fd, oa, ob;
    std::vector<TagHint> hv;
    for (size_t i = 0; i < s.frames.size(); ++i) {
      s.renderer->hints(static_cast<int>(i), hs, 0, hv);
      const TagHint* hp = hv.empty() ? &none : hv.data();
      full.detect(s.frames[i].view(), fd);
      a.detect(s.frames[i].view(), s.ts[i], hp, hv.size(), oa);
      b.detect(s.frames[i].view(), s.ts[i], hp, hv.size(), ob);
      const TrackingFrameInfo& fi = b.last_frame_info();
      CHECK(!a.last_frame_info().hints_trusted && a.last_frame_info().trust_break_reason == TrustBreak::None);
      for (const Detection& d : ob) {
        bool ok = false;
        for (const Detection& f : fd) ok = ok || same_detection(d, f);
        CHECK_MSG(ok, "%s frame %zu: tag %d not identical to full frame", motion, i, d.id);
      }
      if (fi.hints_trusted && fi.mode == TrackingMode::Tracked) CHECK(fi.band == -1);
      if (fi.hints_trusted && fi.mode == TrackingMode::Full)
        CHECK_MSG(fi.reason != TrackingFallback::NoTracks, "trusted frame %zu fell back for no tracks", i);
      breaks += fi.trust_break_reason != TrustBreak::None;
      ++frames;
      trusted += fi.hints_trusted;
      px_base += a.last_frame_info().pixel_fraction;
      px_trust += fi.pixel_fraction;
      full_tags += static_cast<int>(fd.size());
      for (const Detection& f : fd)
        for (const Detection& d : ob) both += d.id == f.id;
    }
  }
  std::printf("trust mode: %d frames, %d trusted, pixel share %.3f hinted vs %.3f trusted, tags %d of %d, break frames %d\n",
              frames, trusted, px_base / frames, px_trust / frames, both, full_tags, breaks);
  CHECK(trusted > frames / 2);
  CHECK(px_trust < 0.8 * px_base);
  CHECK(both >= 0.9 * full_tags);

  // Unmapped tags (no hint): a full scan that reports one never leaves the tracker trusted, and
  // hints withheld break trust with NoHints for trust_suspend_frames.
  {
    Seq s = render("typical", "static", 50, 800, 600, 4242);
    synth::HintSpec hu = hs;
    hu.unmapped_every = 2;
    TrackingDetector b(cfg, tr), c(cfg, tr);
    std::vector<Detection> ob, oc;
    std::vector<TagHint> hv, hm;
    int unhinted_full = 0, nohint_break = -1, retrusted = -1;
    bool prev_unh_full = false;
    for (size_t i = 0; i < s.frames.size(); ++i) {
      s.renderer->hints(static_cast<int>(i), hu, 0, hm);
      b.detect(s.frames[i].view(), s.ts[i], hm.empty() ? &none : hm.data(), hm.size(), ob);
      const TrackingFrameInfo fb = b.last_frame_info();
      bool unh = false;
      for (const Detection& d : ob) {
        bool h = false;
        for (const TagHint& x : hm) h = h || x.id == d.id;
        unh = unh || !h;
      }
      if (fb.mode != TrackingMode::Tracked && unh) {
        ++unhinted_full;
        if (fb.hints_trusted) CHECK(fb.trust_break_reason == TrustBreak::UnhintedTag);
      }
      if (prev_unh_full) CHECK_MSG(!fb.hints_trusted, "frame %zu trusted right after an unhinted tag", i);
      prev_unh_full = fb.mode != TrackingMode::Tracked && unh;

      s.renderer->hints(static_cast<int>(i), hs, 0, hv);
      const bool withhold = i == 20;
      if (withhold) c.detect(s.frames[i].view(), s.ts[i], oc);
      else c.detect(s.frames[i].view(), s.ts[i], hv.empty() ? &none : hv.data(), hv.size(), oc);
      const TrackingFrameInfo fc = c.last_frame_info();
      if (i == 19) CHECK(fc.hints_trusted);
      if (i == 20) {
        CHECK(!fc.hints_trusted && fc.trust_break_reason == TrustBreak::NoHints);
        nohint_break = static_cast<int>(i);
      }
      if (i > 20 && i <= 20 + 6) CHECK_MSG(!fc.hints_trusted, "trusted again at frame %zu, inside the suspension", i);
      if (i > 26 && retrusted < 0 && fc.hints_trusted) retrusted = static_cast<int>(i);
    }
    std::printf("trust breaking: %d full scans reported an unhinted tag; hints withheld at %d, trusted again at %d\n",
                unhinted_full, nohint_break, retrusted);
    CHECK(unhinted_full > 0);
    CHECK(retrusted > 26);
  }

  // trust_hints = false is exactly the hinted tracker (covered by `a` above being the default
  // config); a blank scene with an empty prediction costs nothing once trusted.
  {
    const int W = 800, H = 600;
    std::vector<uint8_t> buf(static_cast<size_t>(W) * H + 64, 128);
    ImageU8 img{buf.data(), W, H, W};
    TrackingDetector b(cfg, tr);
    std::vector<Detection> out;
    int zero = 0, fulls = 0;
    for (int i = 0; i < 40; ++i) {
      b.detect(img, 1000000 + i * 16667, &none, 0, out);
      const TrackingFrameInfo& fi = b.last_frame_info();
      CHECK(out.empty());
      if (i > 0) CHECK(fi.hints_trusted);
      zero += fi.mode == TrackingMode::Tracked && fi.pixel_fraction == 0.0f;
      fulls += fi.mode != TrackingMode::Tracked;
    }
    std::printf("trust mode, nothing predicted: %d of 40 frames did no detection work, %d full scans\n", zero, fulls);
    CHECK(zero >= 36 && fulls <= 4);
  }
}

}  // namespace

int main(int argc, char** argv) {
  g_pattern_fit = argc > 1 && std::strcmp(argv[1], "--pattern-fit") == 0;
  test_window_identity();
  test_sequences();
  test_triggers();
  test_determinism_and_alloc();
  test_hint_sequences();
  test_hint_no_hint_equivalence();
  test_hint_entering_tag();
  test_hint_suspension();
  test_hint_windows_end_with_hints();
  test_hint_band_switching();
  test_trust_mode();
  TEST_MAIN_END();
}
