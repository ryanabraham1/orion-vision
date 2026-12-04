// Temporal tracking (orion/tracking.h):
//   1. exact window mode: provable window detections are bit-identical to the full frame, and a
//      tag deep inside a window is always provable (incl. windows not on the tile grid, windows
//      touching image edges, clutter);
//   2. never-lose / identity property over random short sequences (default and strict policy),
//      against full-frame detection of every frame;
//   3. fallback triggers (first frame, time backwards / gap, size change, config change,
//      disabled, unsupported config, nothing tracked, interval) and search-geometry accessors;
//   4. determinism (1 vs 2 threads, repeated runs);
//   5. no heap allocation in detect() after warm-up.
#include <atomic>
#include <cstdlib>
#include <cstring>
#include <new>

#include "backend.h"
#include "check.h"
#include "dataset.h"
#include "orion/tracking.h"
#include "seq_eval.h"
#include "sequence.h"

static std::atomic<long> g_allocs{0};
static std::atomic<bool> g_count{false};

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
};

Seq render(const char* scene, const char* motion, int n, int w, int h, uint64_t seed) {
  synth::SequenceSpec sp;
  sp.scene = scene;
  sp.motion = motion;
  sp.seed = seed;
  sp.frames = n;
  sp.width = w;
  sp.height = h;
  synth::SequenceRenderer r(sp);
  Seq s;
  s.frames.resize(static_cast<size_t>(n));
  for (int i = 0; i < n; ++i) {
    r.render(i, s.frames[static_cast<size_t>(i)]);
    s.ts.push_back(r.timestamp_us(i));
  }
  return s;
}

// 3. Fallback triggers and accessors.
void test_triggers() {
  Seq s = render("typical", "drive", 12, 800, 600, 31337);
  DetectorConfig cfg;
  cfg.backend = DetectorBackend::Fast;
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

}  // namespace

int main() {
  test_window_identity();
  test_sequences();
  test_triggers();
  test_determinism_and_alloc();
  TEST_MAIN_END();
}
