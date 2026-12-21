// orion-bench: detector latency benchmark (ships in the Pi package).
//
// Renders (or loads) a set of frames, runs detect() repeatedly and prints per-stage latency
// percentiles, throughput, and — unless --no-compare — the same for the reference backend with an
// accuracy comparison against the synthetic ground truth.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <thread>
#include <vector>

#if defined(__linux__)
#include <pthread.h>
#include <sched.h>
#endif

#include "../eval/config_opts.h"
#include "dataset.h"
#include "eval.h"
#include "orion/detector.h"
#include "orion/tracking.h"
#include "sequence.h"

using namespace orion;
using namespace orion::synth;

namespace {

struct Opts {
  int threads = 1;
  std::string backend = "fast";
  int width = 1600, height = 1200;
  int frames = 300;
  int distinct = 24;
  int warmup = 20;
  std::string scene = "typical";
  std::string dataset;
  std::vector<int> pin;
  std::string json;
  bool compare = true;
  uint64_t seed = 42;
  std::vector<std::string> sets;
  bool tracking = false;
  std::string motion = "mixed";
  int seq_frames = 120;
  std::vector<std::string> tsets;
  std::string hints = "none";
  std::string export_dir;
};

void usage() {
  std::printf(
      "orion-bench — AprilTag detector benchmark\n\n"
      "  --threads N          worker threads inside one detect() call (default 1)\n"
      "  --backend B          fast | reference (default fast)\n"
      "  --width W --height H frame size (default 1600x1200; ThriftyCam native is 1600x1304)\n"
      "  --scene S            typical | clutter | far | noisy | empty (default typical)\n"
      "  --dataset DIR        use frames from a orion-dataset directory instead of --scene\n"
      "  --frames N           timed detect() calls (default 300), cycling over --distinct frames\n"
      "  --distinct N         distinct frames rendered (default 24)\n"
      "  --warmup N           untimed calls first (default 20)\n"
      "  --pin 4,5            pin the calling thread to the first CPU and the pool to all listed\n"
      "                       (Orange Pi 5: A76 cores are 4-7)\n"
      "  --set key=value      detector option (threads, decimate, subpixel, fast_quads, ...)\n"
      "  --no-compare         skip the reference-backend comparison\n"
      "  --json FILE          also write results as JSON\n"
      "  --export DIR         write the --distinct rendered frames to DIR as NNNNN.pgm + NNNNN.txt\n"
      "                       (ground truth, orion-dataset format) and exit (for other detectors)\n"
      "  --seed S             scene seed (default 42)\n"
      "  --tracking           temporal tracking: play a synthetic motion sequence (--scene typical |\n"
      "                       clutter) forth and back with 60 fps timestamps; time Detector (off) and\n"
      "                       TrackingDetector (on) on the same frames, per tracking mode\n"
      "  --motion M           drive | spin | mixed | static (default mixed)\n"
      "  --seq-frames N       distinct sequence frames (default 120)\n"
      "  --t key=value        tracking option (bands, overlap, interval, strict, max_work, ...)\n"
      "  --hints M            tracking with map-guided hints: none | pose | gyro (default none; see\n"
      "                       HintSpec in tools/synth/sequence.h; computed outside the timed region)\n");
}

struct Stats {
  std::vector<double> total, pre, thr, seg, quads, refine, decode;
  std::vector<double> clusters, quadsn, points;
  uint32_t capped = 0;
};

double pct(std::vector<double> v, double p) {
  if (v.empty()) return 0;
  std::sort(v.begin(), v.end());
  const size_t k = std::min(v.size() - 1, static_cast<size_t>(std::ceil(p * v.size()) - 1));
  return v[k];
}

double mean(const std::vector<double>& v) {
  double s = 0;
  for (double x : v) s += x;
  return v.empty() ? 0 : s / v.size();
}

void pin_self(int cpu) {
#if defined(__linux__)
  cpu_set_t set;
  CPU_ZERO(&set);
  CPU_SET(cpu, &set);
  if (pthread_setaffinity_np(pthread_self(), sizeof(set), &set) != 0)
    std::fprintf(stderr, "warning: could not pin to CPU %d\n", cpu);
#else
  (void)cpu;
#endif
}

struct RunResult {
  Stats st;
  DatasetStats acc;
  const char* name = "";
};

RunResult run_backend(const Opts& o, const DetectorConfig& cfg, const std::vector<Frame>& frames) {
  RunResult r;
  Detector det(cfg);
  r.name = det.backend_name();
  std::vector<Detection> out;
  out.reserve(64);
  // Accuracy over the distinct frames (one pass).
  for (const auto& f : frames) {
    det.detect(f.img.view(), out);
    FrameResult fr = match_frame(f, out);
    accumulate(r.acc, f, fr, nullptr);
  }
  for (int i = 0; i < o.warmup; ++i) det.detect(frames[i % frames.size()].img.view(), out);
  for (int i = 0; i < o.frames; ++i) {
    const Frame& f = frames[i % frames.size()];
    const auto t0 = std::chrono::steady_clock::now();
    det.detect(f.img.view(), out);
    const double us = std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0).count();
    const DetectorTimings& t = det.last_timings();
    r.st.total.push_back(us);
    r.st.pre.push_back(t.preprocess_us);
    r.st.thr.push_back(t.threshold_us);
    r.st.seg.push_back(t.segment_us);
    r.st.quads.push_back(t.quads_us);
    r.st.refine.push_back(t.refine_us);
    r.st.decode.push_back(t.decode_us);
    r.st.clusters.push_back(t.num_clusters);
    r.st.quadsn.push_back(t.num_quads);
    r.st.points.push_back(t.num_points);
    r.st.capped |= t.capped;
  }
  return r;
}

void print_run(const RunResult& r, int threads) {
  const Stats& s = r.st;
  std::printf("\n[%s backend, %d thread%s]  latency per frame (ms)\n", r.name, threads, threads == 1 ? "" : "s");
  std::printf("  %-22s %8s %8s %8s %8s\n", "stage", "p50", "p95", "p99", "mean");
  auto row = [](const char* n, const std::vector<double>& v) {
    std::printf("  %-22s %8.3f %8.3f %8.3f %8.3f\n", n, pct(v, .5) / 1000, pct(v, .95) / 1000, pct(v, .99) / 1000,
                mean(v) / 1000);
  };
  row("preprocess", s.pre);
  row("threshold+runs+CC", s.thr);
  row("segment+clusters", s.seg);
  row("quad fit", s.quads);
  row("refine(subpixel)", s.refine);
  row("refine_edges+decode", s.decode);
  row("TOTAL detect()", s.total);
  std::printf("  throughput at p50: %.1f fps per camera (detect only, %d thread%s)\n", 1e6 / pct(s.total, .5), threads,
              threads == 1 ? "" : "s");
  std::printf("  per frame: %.0f boundary points, %.0f clusters fitted, %.0f quads decoded (means)%s\n", mean(s.points),
              mean(s.clusters), mean(s.quadsn), s.capped ? "  [WORK CAP HIT on some frames]" : "");
}

void print_accuracy(const char* name, DatasetStats& a) {
  BucketStats& b = a.buckets["all"];
  std::printf("  %-10s found %4d/%-4d tags (%.1f%%)  false pos %d  wrong id %d  corner err vs GT: rmse %.3f p50 %.3f p95 %.3f max %.3f px\n",
              name, b.found, b.gt, 100.0 * b.recall(), b.false_pos, b.wrong_id, rmse(b.err), percentile(b.err, .5),
              percentile(b.err, .95), percentile(b.err, 1.0));
}

// --tracking: per-frame time with tracking off / on over a ping-pong played sequence.
int run_tracking(const Opts& o, const DetectorConfig& cfg) {
  SequenceSpec sp;
  sp.scene = o.scene == "clutter" ? "clutter" : "typical";
  sp.motion = o.motion;
  sp.seed = o.seed;
  sp.frames = o.seq_frames;
  sp.width = o.width;
  sp.height = o.height;
  TrackingConfig tc;
  for (auto& s : o.tsets)
    if (!tools::apply_tracking_opt(tc, s)) {
      std::fprintf(stderr, "bad --t %s\n", s.c_str());
      return 2;
    }
  SequenceRenderer seq(sp);
  std::vector<Gray8> imgs(static_cast<size_t>(sp.frames));
  {
    std::vector<std::thread> th;
    const int nj = static_cast<int>(std::clamp(std::thread::hardware_concurrency(), 1u, 4u));
    for (int j = 0; j < nj; ++j)
      th.emplace_back([&, j] {
        for (int i = j; i < sp.frames; i += nj) seq.render(i, imgs[static_cast<size_t>(i)]);
      });
    for (auto& t : th) t.join();
  }
  std::printf("tracking: '%s' scene, '%s' motion, %d distinct frames %dx%d played forth and back, %d timed frames\n",
              sp.scene.c_str(), sp.motion.c_str(), sp.frames, sp.width, sp.height, o.frames);
  std::printf("tracking config: bands %d overlap %d interval %d max_work %.2f strict %d lost_search %.0f | hints %s\n",
              tc.scan_bands, tc.band_overlap_px, tc.full_scan_interval, tc.max_frame_work, tc.strict_rerun,
              tc.lost_search_px, o.hints.c_str());
  HintSpec hs;
  hs.mode = o.hints;
  std::vector<TagHint> hv;
  hv.reserve(64);
  int ref = 0;
  Detector off(cfg);
  TrackingDetector on(cfg, tc);
  std::vector<Detection> a, b;
  a.reserve(64), b.reserve(64);
  std::vector<double> t_off, t_on, by_mode[3];
  int mode_n[3] = {}, over = 0, missing = 0;
  const int period = std::max(1, 2 * sp.frames - 2);
  using Clock = std::chrono::steady_clock;
  for (int k = -o.warmup; k < o.frames; ++k) {
    const int kk = k + o.warmup;
    const int p = kk % period;
    const int i = sp.frames == 1 ? 0 : (p < sp.frames ? p : period - p);
    const int64_t ts = 1000000 + static_cast<int64_t>(std::llround(kk * 1e6 / 60.0));
    const ImageU8 v = imgs[static_cast<size_t>(i)].view();
    if (hs.mode != "none") seq.hints(i, hs, ref, hv);
    const auto t0 = Clock::now();
    off.detect(v, a);
    const auto t1 = Clock::now();
    if (hs.mode != "none") on.detect(v, ts, hv.data(), hv.size(), b);
    else on.detect(v, ts, b);
    const auto t2 = Clock::now();
    if (!b.empty()) ref = i;
    if (k < 0) continue;
    const double uo = std::chrono::duration<double, std::micro>(t1 - t0).count();
    const double un = std::chrono::duration<double, std::micro>(t2 - t1).count();
    t_off.push_back(uo);
    t_on.push_back(un);
    const int m = static_cast<int>(on.last_frame_info().mode);
    by_mode[m].push_back(un);
    ++mode_n[m];
    over += un > 1.10 * uo + 300.0;
    for (const Detection& d : a) {
      bool f = false;
      for (const Detection& e : b) f = f || e.id == d.id;
      missing += !f;
    }
  }
  std::printf("\n[tracking, %d thread%s]  detect() per frame (ms)\n", cfg.threads, cfg.threads == 1 ? "" : "s");
  std::printf("  %-22s %7s %8s %8s %8s %8s %8s\n", "", "frames", "p50", "p95", "p99", "max", "mean");
  auto row = [](const char* n, const std::vector<double>& v) {
    std::printf("  %-22s %7d %8.3f %8.3f %8.3f %8.3f %8.3f\n", n, static_cast<int>(v.size()), pct(v, .5) / 1000,
                pct(v, .95) / 1000, pct(v, .99) / 1000, pct(v, 1.0) / 1000, mean(v) / 1000);
  };
  row("tracking off", t_off);
  row("tracking on", t_on);
  static const char* mn[3] = {"  on: full", "  on: tracked", "  on: fallback_full"};
  for (int m = 0; m < 3; ++m)
    if (!by_mode[m].empty()) row(mn[m], by_mode[m]);
  const double n = std::max<size_t>(1, t_on.size());
  std::printf("  modes: full %.1f%%  tracked %.1f%%  fallback_full %.1f%%\n", 100 * mode_n[0] / n, 100 * mode_n[1] / n,
              100 * mode_n[2] / n);
  std::printf("  speed-up p50 %.2fx, mean %.2fx; frames with on > 1.1 x off + 0.3 ms: %d; tags found by off but\n"
              "  not by on (new-tag delay / one-frame misses, see orion-eval --sequence): %d\n",
              pct(t_off, .5) / std::max(1e-9, pct(t_on, .5)), mean(t_off) / std::max(1e-9, mean(t_on)), over, missing);
  if (!o.json.empty()) {
    if (FILE* f = std::fopen(o.json.c_str(), "w")) {
      auto st = [&](const char* nm, const std::vector<double>& v, bool last) {
        std::fprintf(f, "\"%s\": {\"n\": %d, \"p50_ms\": %.4f, \"p95_ms\": %.4f, \"p99_ms\": %.4f, \"max_ms\": %.4f}%s", nm,
                     static_cast<int>(v.size()), pct(v, .5) / 1000, pct(v, .95) / 1000, pct(v, .99) / 1000,
                     pct(v, 1.0) / 1000, last ? "" : ", ");
      };
      std::fprintf(f, "{\"simd\": \"%s\", \"threads\": %d, \"scene\": \"%s\", \"motion\": \"%s\", ",
                   Detector::simd_backend(), cfg.threads, sp.scene.c_str(), sp.motion.c_str());
      st("off", t_off, false);
      st("on", t_on, false);
      st("on_full", by_mode[0], false);
      st("on_tracked", by_mode[1], false);
      st("on_fallback", by_mode[2], false);
      std::fprintf(f, "\"over_budget_frames\": %d}\n", over);
      std::fclose(f);
    }
  }
  return 0;
}

}  // namespace

int main(int argc, char** argv) {
  Opts o;
  for (int i = 1; i < argc; ++i) {
    std::string a = argv[i];
    auto next = [&]() -> std::string {
      if (i + 1 >= argc) {
        usage();
        std::exit(2);
      }
      return argv[++i];
    };
    if (a == "--threads") o.threads = std::atoi(next().c_str());
    else if (a == "--backend") o.backend = next();
    else if (a == "--width") o.width = std::atoi(next().c_str());
    else if (a == "--height") o.height = std::atoi(next().c_str());
    else if (a == "--frames") o.frames = std::atoi(next().c_str());
    else if (a == "--distinct") o.distinct = std::max(1, std::atoi(next().c_str()));
    else if (a == "--warmup") o.warmup = std::atoi(next().c_str());
    else if (a == "--scene") o.scene = next();
    else if (a == "--dataset") o.dataset = next();
    else if (a == "--json") o.json = next();
    else if (a == "--export") o.export_dir = next();
    else if (a == "--no-compare") o.compare = false;
    else if (a == "--seed") o.seed = std::strtoull(next().c_str(), nullptr, 10);
    else if (a == "--set") o.sets.push_back(next());
    else if (a == "--tracking") o.tracking = true;
    else if (a == "--motion") o.motion = next();
    else if (a == "--seq-frames") o.seq_frames = std::max(1, std::atoi(next().c_str()));
    else if (a == "--t") o.tsets.push_back(next());
    else if (a == "--hints") o.hints = next();
    else if (a == "--pin") {
      std::string s = next();
      for (size_t p = 0; p < s.size();) {
        const size_t q = s.find(',', p);
        o.pin.push_back(std::atoi(s.substr(p, q - p).c_str()));
        if (q == std::string::npos) break;
        p = q + 1;
      }
    } else if (a == "-h" || a == "--help") {
      usage();
      return 0;
    } else {
      std::fprintf(stderr, "unknown option %s\n", a.c_str());
      usage();
      return 2;
    }
  }
  if (!o.pin.empty()) pin_self(o.pin[0]);

  std::printf("orion-bench  simd=%s  hw threads=%u\n", Detector::simd_backend(), std::thread::hardware_concurrency());
  if (o.tracking) {
    DetectorConfig cfg;
    cfg.threads = o.threads;
    cfg.backend = DetectorBackend::Fast;
    if (o.pin.size() > 1) cfg.cpu_affinity.assign(o.pin.begin() + 1, o.pin.end());
    for (auto& s : o.sets)
      if (!tools::apply_opt(cfg, s)) {
        std::fprintf(stderr, "bad --set %s\n", s.c_str());
        return 2;
      }
    return run_tracking(o, cfg);
  }
  std::vector<Frame> frames(static_cast<size_t>(o.distinct));
  if (!o.dataset.empty()) {
    for (int i = 0; i < o.distinct; ++i) {
      char p[1024];
      std::snprintf(p, sizeof p, "%s/%05d.pgm", o.dataset.c_str(), i);
      bool ok = read_pgm(p, frames[i].img);
      std::snprintf(p, sizeof p, "%s/%05d.txt", o.dataset.c_str(), i);
      ok = ok && read_gt(p, frames[i]);
      if (!ok) {
        std::fprintf(stderr, "cannot read dataset frame %d from %s\n", i, o.dataset.c_str());
        return 2;
      }
    }
    std::printf("frames: %d from %s (%dx%d)\n", o.distinct, o.dataset.c_str(), frames[0].img.width, frames[0].img.height);
  } else {
    std::vector<std::thread> th;
    const int nj = static_cast<int>(std::clamp(std::thread::hardware_concurrency(), 1u, 4u));
    for (int j = 0; j < nj; ++j)
      th.emplace_back([&, j] {
        for (int i = j; i < o.distinct; i += nj)
          if (!generate_bench_frame(o.scene, o.seed, i, o.width, o.height, frames[i])) std::exit(2);
      });
    for (auto& t : th) t.join();
    size_t ntags = 0;
    for (auto& f : frames) ntags += f.gt.size();
    std::printf("frames: %d rendered '%s' scenes %dx%d, %.1f tags/frame (synthetic, exact ground truth)\n", o.distinct,
                o.scene.c_str(), o.width, o.height, double(ntags) / o.distinct);
  }
  if (!o.export_dir.empty()) {
    for (int i = 0; i < o.distinct; ++i) {
      char p[1024];
      std::snprintf(p, sizeof p, "%s/%05d.pgm", o.export_dir.c_str(), i);
      bool ok = write_pgm(p, frames[i].img);
      std::snprintf(p, sizeof p, "%s/%05d.txt", o.export_dir.c_str(), i);
      if (!ok || !write_gt(p, frames[i])) {
        std::fprintf(stderr, "cannot write %s\n", p);
        return 2;
      }
    }
    std::printf("exported %d frames to %s\n", o.distinct, o.export_dir.c_str());
    return 0;
  }

  DetectorConfig cfg;
  cfg.threads = o.threads;
  cfg.backend = o.backend == "reference" ? DetectorBackend::Reference : DetectorBackend::Fast;
  if (o.pin.size() > 1) cfg.cpu_affinity.assign(o.pin.begin() + 1, o.pin.end());
  for (auto& s : o.sets)
    if (!tools::apply_opt(cfg, s)) {
      std::fprintf(stderr, "bad --set %s\n", s.c_str());
      return 2;
    }
  std::printf("config: quad_decimate=%.2f refine_edges=%d subpixel_refine=%d fast_quads=%d max_hamming=%d min_margin=%.0f\n",
              cfg.quad_decimate, cfg.refine_edges, cfg.subpixel_refine, cfg.fast_quads, cfg.max_hamming, cfg.min_decision_margin);

  RunResult main_run = run_backend(o, cfg, frames);
  print_run(main_run, cfg.threads);
  RunResult ref_run;
  if (o.compare && cfg.backend != DetectorBackend::Reference) {
    DetectorConfig rc = cfg;
    rc.backend = DetectorBackend::Reference;
    Opts ro = o;
    ro.frames = std::max(30, o.frames / 5);
    ro.warmup = 3;
    ref_run = run_backend(ro, rc, frames);
    print_run(ref_run, rc.threads);
    std::printf("\nspeed-up vs reference (upstream AprilTag 3, same settings, same threads): %.2fx at p50\n",
                pct(ref_run.st.total, .5) / pct(main_run.st.total, .5));
  }
  if (!frames[0].gt.empty() || o.scene != "empty") {
    std::printf("\naccuracy on these %d frames vs exact ground truth:\n", o.distinct);
    print_accuracy(main_run.name, main_run.acc);
    if (o.compare && cfg.backend != DetectorBackend::Reference) print_accuracy(ref_run.name, ref_run.acc);
  }
  if (!o.json.empty()) {
    FILE* f = std::fopen(o.json.c_str(), "w");
    if (f) {
      auto st = [&](const char* n, const std::vector<double>& v, bool last = false) {
        std::fprintf(f, "\"%s\": {\"p50_ms\": %.4f, \"p95_ms\": %.4f, \"p99_ms\": %.4f, \"mean_ms\": %.4f}%s", n,
                     pct(v, .5) / 1000, pct(v, .95) / 1000, pct(v, .99) / 1000, mean(v) / 1000, last ? "" : ", ");
      };
      auto runj = [&](RunResult& r) {
        BucketStats& b = r.acc.buckets["all"];
        std::fprintf(f, "{\"backend\": \"%s\", ", r.name);
        st("preprocess", r.st.pre);
        st("threshold", r.st.thr);
        st("segment", r.st.seg);
        st("quads", r.st.quads);
        st("refine", r.st.refine);
        st("decode", r.st.decode);
        st("total", r.st.total);
        std::fprintf(f, "\"fps_p50\": %.2f, \"capped\": %u, \"tags_gt\": %d, \"tags_found\": %d, \"false_pos\": %d, "
                        "\"wrong_id\": %d, \"corner_rmse_px\": %.5f, \"corner_p95_px\": %.5f}",
                     1e6 / pct(r.st.total, .5), r.st.capped, b.gt, b.found, b.false_pos, b.wrong_id, rmse(b.err),
                     percentile(b.err, .95));
      };
      std::fprintf(f, "{\"simd\": \"%s\", \"threads\": %d, \"width\": %d, \"height\": %d, \"scene\": \"%s\", \"frames\": %d, \"result\": ",
                   Detector::simd_backend(), cfg.threads, frames[0].img.width, frames[0].img.height,
                   o.dataset.empty() ? o.scene.c_str() : "dataset", o.frames);
      runj(main_run);
      if (o.compare && cfg.backend != DetectorBackend::Reference) {
        std::fprintf(f, ", \"reference\": ");
        runj(ref_run);
      }
      std::fprintf(f, "}\n");
      std::fclose(f);
    }
  }
  return 0;
}
