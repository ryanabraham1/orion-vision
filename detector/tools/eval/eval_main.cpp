// orion-eval: run two detector configurations (default: fast vs reference) over the synthetic
// dataset and print per-bucket recall / false positives / wrong ids / corner error vs ground
// truth. With --gate, exits non-zero if A fails the accuracy gate against B in any bucket:
//   recall_A >= recall_B - 0.2 % (absolute), FP_A <= FP_B, wrongID_A <= wrongID_B,
//   corner RMSE_A <= RMSE_B + 0.01 px  (on tags both found, so the comparison is like for like).
#include <algorithm>
#include <atomic>
#include <chrono>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <mutex>
#include <string>
#include <thread>
#include <vector>

#include "backend.h"
#include "config_opts.h"
#include "eval.h"
#include "seq_eval.h"

using namespace orion;
using namespace orion::synth;

namespace {
struct Opts {
  std::string dataset;
  int generate = 0;
  uint64_t seed = 1;
  int jobs = static_cast<int>(std::thread::hardware_concurrency());
  bool gate = false;
  int limit = -1;
  std::string json;
  std::string only;  // bucket prefix filter for printing
  int show_misses = 15;
  int worst = 0;
  bool cov = false;            // print the corner-covariance consistency table
  double cov_lo = 0, cov_hi = 0;  // --cov-check: fail unless lo <= overall mean m2 (A) <= hi
  bool cov_raw = false;        // uncalibrated model (k = 1, sigma0 = 0) for calibration
  bool cov_raw_sat = false;    // k = 1, sigma0 = saturation feature (calibration)
  bool cov_raw_blur = false;   // k = 1, sigma0 = edge blur (calibration: recovers the blur)
  std::string cov_dump;        // per-corner records of A for calibration
  int gen_w = 0, gen_h = 0;    // --gen-size: render --generate frames at this size
  bool no_b = false;           // --no-b: do not run B (calibration runs; gate columns then A = B)
  int cov_min_n = 200;         // --cov-check: cells with fewer corners are reported, not checked
  DetectorConfig a, b;
};

void usage(const char* argv0) {
  std::fprintf(stderr,
               "usage: %s (--dataset DIR | --generate N) [--seed S] [--jobs J] [--limit N] [--gate]\n"
               "          [--a key=val]... [--b key=val]... [--json FILE] [--only PREFIX] [--misses N]\n"
               "  A defaults to backend=fast, B to backend=reference. Keys: backend threads decimate\n"
               "  sigma refine subpixel fast_quads pattern_fit sharpening max_hamming min_margin min_side min_wb_diff\n"
               "  min_cluster max_nmaxima critical_angle max_mse family\n"
               "  Corner covariance: --cov (consistency table), --cov-check LO,HI (fail unless the mean\n"
               "  squared Mahalanobis corner error of A over all corners is in [LO, HI]), --cov-raw\n"
               "  (uncalibrated model), --cov-dump FILE (per-corner records of A); the check also applies\n"
               "  to every size bucket x fitted / fallback cell with >= --cov-min-n corners (default 200).\n"
               "  --gen-size WxH renders --generate frames at that size; --no-b skips B.\n",
               argv0);
}
}  // namespace

// ---- --cov: corner-covariance consistency ------------------------------------------------------
// For a calibrated 2-D Gaussian error the squared Mahalanobis distance m2 is chi-square(2): mean 2,
// median 1.386, 95 % of corners inside m2 <= 5.991.
struct CovSummary {
  size_t n = 0;
  double mean = 0, median = 0, in95 = 0, mean_trim = 0;
};
CovSummary summarize_m2(std::vector<double> v) {
  CovSummary s;
  s.n = v.size();
  if (v.empty()) return s;
  std::sort(v.begin(), v.end());
  double sum = 0, sum_t = 0;
  size_t in = 0, nt = 0;
  for (double x : v) {
    sum += x;
    in += x <= 5.991;
    if (x <= 100) sum_t += x, ++nt;  // without gross outliers (> 10 sigma)
  }
  s.mean = sum / v.size();
  s.mean_trim = nt ? sum_t / nt : 0;
  s.median = v[v.size() / 2];
  s.in95 = static_cast<double>(in) / v.size();
  return s;
}

// Returns false if --cov-check bounds are given and the overall mean of A is outside them.
bool print_cov(DatasetStats& sa, DatasetStats& sb, double lo, double hi) {
  std::printf("\ncorner covariance consistency (m2 = squared Mahalanobis error vs GT; calibrated: mean 2, median "
              "1.39, 95%% inside m2<=5.99;\n  mean<=100 = mean without gross outliers > 10 sigma)\n");
  std::printf("%-24s | %-44s | %-44s | %-30s\n", "bucket", "A fitted: n mean mean<=100 median in95",
              "A fallback: n mean mean<=100 median in95", "B (reference): n mean median in95");
  auto cell = [](const CovSummary& c) {
    static char buf[8][96];
    static int k = 0;
    char* b = buf[k++ & 7];
    if (!c.n) std::snprintf(b, 96, "%6s", "-");
    else std::snprintf(b, 96, "%6zu %8.2f %6.2f %6.2f %5.3f", c.n, c.mean, c.mean_trim, c.median, c.in95);
    return b;
  };
  for (auto& [name, A] : sa.buckets) {
    BucketStats& B = sb.buckets[name];
    std::vector<double> ball = B.m2_fb;
    ball.insert(ball.end(), B.m2_fit.begin(), B.m2_fit.end());
    const CovSummary b = summarize_m2(ball);
    std::printf("%-24s | %-44s | %-44s | %6zu %8.2f %6.2f %5.3f\n", name.c_str(), cell(summarize_m2(A.m2_fit)),
                cell(summarize_m2(A.m2_fb)), b.n, b.mean, b.median, b.in95);
  }
  BucketStats& all = sa.buckets["all"];
  std::vector<double> v = all.m2_fit;
  v.insert(v.end(), all.m2_fb.begin(), all.m2_fb.end());
  const CovSummary c = summarize_m2(v);
  const orion::detail::CornerCovModel& m = orion::detail::corner_cov_model();
  std::printf("A all corners: n %zu mean m2 %.3f (without > 10 sigma: %.3f) median %.3f in95 %.4f | model k %.3f "
              "sigma0 %.3f + %.3f * blur + %.3f * sat + %.3f / side + %.5f * side, mixed x%.2f; fallback sd %.3f + %.5f * side\n"
              "  (after sub-pixel: size table %.0f/%.0f/%.0f/%.0f/%.0f px -> whole %.3f/%.3f/%.3f/%.3f/%.3f, mixed %.3f/%.3f/%.3f/%.3f/%.3f)\n",
              c.n, c.mean, c.mean_trim, c.median, c.in95, m.fit_scale, m.fit_floor, m.fit_floor_blur, m.fit_floor_sat,
              m.fit_floor_inv_side, m.fit_floor_side, m.fit_mixed, m.fb_a, m.fb_b, m.fb_side[0], m.fb_side[1], m.fb_side[2],
              m.fb_side[3], m.fb_side[4], m.fb_whole[0], m.fb_whole[1], m.fb_whole[2], m.fb_whole[3], m.fb_whole[4],
              m.fb_mixed[0], m.fb_mixed[1], m.fb_mixed[2], m.fb_mixed[3], m.fb_mixed[4]);
  if (hi > lo) {
    const bool ok = c.mean >= lo && c.mean <= hi;
    std::printf("CORNER COVARIANCE CHECK: %s (mean m2 %.3f, band [%.2f, %.2f])\n", ok ? "PASS" : "FAIL", c.mean, lo, hi);
    return ok;
  }
  return true;
}

// Spearman rank correlation (average ranks for ties).
double spearman(const std::vector<double>& a, const std::vector<double>& b) {
  const size_t n = a.size();
  if (n < 3) return 0;
  auto ranks = [n](const std::vector<double>& v) {
    std::vector<size_t> idx(n);
    for (size_t i = 0; i < n; ++i) idx[i] = i;
    std::sort(idx.begin(), idx.end(), [&](size_t x, size_t y) { return v[x] < v[y]; });
    std::vector<double> r(n);
    for (size_t i = 0; i < n;) {
      size_t j = i;
      while (j + 1 < n && v[idx[j + 1]] == v[idx[i]]) ++j;
      for (size_t k = i; k <= j; ++k) r[idx[k]] = 0.5 * (i + j);
      i = j + 1;
    }
    return r;
  };
  const std::vector<double> ra = ranks(a), rb = ranks(b);
  double ma = 0, mb = 0;
  for (size_t i = 0; i < n; ++i) ma += ra[i], mb += rb[i];
  ma /= n, mb /= n;
  double sab = 0, saa = 0, sbb = 0;
  for (size_t i = 0; i < n; ++i)
    sab += (ra[i] - ma) * (rb[i] - mb), saa += (ra[i] - ma) * (ra[i] - ma), sbb += (rb[i] - mb) * (rb[i] - mb);
  return saa > 0 && sbb > 0 ? sab / std::sqrt(saa * sbb) : 0;
}

// Per size bucket x fitted / fallback: consistency, rank correlation between the claimed sd and the
// true error, and the radial (inward) corner bias. With lo < hi, every cell with >= min_n corners
// must have its mean m2 in [lo, hi].
bool print_cov_sizes(const std::vector<Frame>& meta, const std::vector<FrameResult>& ra, double lo, double hi,
                     int min_n) {
  static const char* names[5] = {"<20px", "20-40px", "40-100px", "100-250px", "250+px"};
  struct Cell {
    std::vector<double> m2, sd, err, inward, ex2;
  };
  Cell cells[5][2];
  for (size_t i = 0; i < meta.size(); ++i)
    for (size_t g = 0; g < meta[i].gt.size(); ++g) {
      if (ra[i].gt_match[g] < 0) continue;
      const TagGT& t = meta[i].gt[g];
      const double s = t.side_px;
      const int b = s < 20 ? 0 : s < 40 ? 1 : s < 100 ? 2 : s < 250 ? 3 : 4;
      const double cx = 0.25 * (t.corners[0][0] + t.corners[1][0] + t.corners[2][0] + t.corners[3][0]);
      const double cy = 0.25 * (t.corners[0][1] + t.corners[1][1] + t.corners[2][1] + t.corners[3][1]);
      for (int k = 0; k < 4; ++k) {
        const auto& c = ra[i].gt_cov[g];
        const double ex = c[5 * k], ey = c[5 * k + 1];
        Cell& cl = cells[b][(ra[i].gt_fitted[g] >> k) & 1];
        cl.m2.push_back(ra[i].gt_m2[g][k]);
        cl.sd.push_back(std::sqrt(0.5 * (c[5 * k + 2] + c[5 * k + 4])));
        cl.err.push_back(std::hypot(ex, ey));
        cl.ex2.push_back(0.5 * (ex * ex + ey * ey));
        const double ux = t.corners[k][0] - cx, uy = t.corners[k][1] - cy, un = std::hypot(ux, uy);
        cl.inward.push_back(un > 0 ? -(ex * ux + ey * uy) / un : 0);
      }
    }
  std::printf("\ncorner covariance by GT tag size (shortest side) - m2 mean (target 2) / in95 (target 0.95); sd = "
              "claimed per-axis sd, rms = true per-axis rms error; rho = Spearman(claimed sd, |err|);\n  inward = mean "
              "radial bias towards the tag centre (px)\n");
  std::printf("%-10s %-8s %7s %8s %6s %6s %7s %7s %7s %8s %s\n", "size", "corners", "n", "mean m2", "med", "in95",
              "sd", "rms", "rho", "inward", "check");
  bool ok = true;
  for (int b = 0; b < 5; ++b)
    for (int f = 1; f >= 0; --f) {
      const Cell& c = cells[b][f];
      if (c.m2.empty()) {
        std::printf("%-10s %-8s %7d\n", names[b], f ? "fitted" : "fallback", 0);
        continue;
      }
      const CovSummary sm = summarize_m2(c.m2);
      double sd = 0, e2 = 0, in = 0;
      for (size_t i = 0; i < c.m2.size(); ++i) sd += c.sd[i], e2 += c.ex2[i], in += c.inward[i];
      const double n = static_cast<double>(c.m2.size());
      const bool checked = hi > lo && static_cast<int>(c.m2.size()) >= min_n;
      const bool cell_ok = !checked || (sm.mean >= lo && sm.mean <= hi);
      ok = ok && cell_ok;
      std::printf("%-10s %-8s %7zu %8.2f %6.2f %6.3f %7.3f %7.3f %7.3f %8.3f %s\n", names[b], f ? "fitted" : "fallback",
                  c.m2.size(), sm.mean, sm.median, sm.in95, sd / n, std::sqrt(e2 / n), spearman(c.sd, c.err), in / n,
                  !checked ? "-" : cell_ok ? "ok" : "FAIL");
    }
  if (hi > lo)
    std::printf("CORNER COVARIANCE SIZE CHECK: %s (every cell with >= %d corners: mean m2 in [%.2f, %.2f])\n",
                ok ? "PASS" : "FAIL", min_n, lo, hi);
  return ok;
}

// ---- --sequence: temporal tracking vs per-frame full detection --------------------------------
double pct(std::vector<int> v, double p) {
  if (v.empty()) return 0;
  std::sort(v.begin(), v.end());
  return v[std::min(v.size() - 1, static_cast<size_t>(p * (v.size() - 1) + 0.5))];
}
double pctd(std::vector<double> v, double p) {
  if (v.empty()) return 0;
  std::sort(v.begin(), v.end());
  return v[std::min(v.size() - 1, static_cast<size_t>(p * (v.size() - 1) + 0.5))];
}

void print_hint_stats(const char* name, const SeqStats& s) {
  const double f = s.frames ? s.frames : 1;
  std::printf("%-16s hints %.1f hinted_tracks %.2f hint_rois %.2f hint_new_tags %d residual %.2f px confirmed %.2f "
              "suspended %.2f\n",
              name, s.hints_sum / f, s.hinted_tracks_sum / f, s.hint_rois_sum / f, s.hint_new_tags,
              s.hint_residual_n ? s.hint_residual_sum / s.hint_residual_n : 0.0, s.confirmed_frames / f,
              s.suspended_frames / f);
  if (s.trusted_frames || s.trust_breaks[1] || s.trust_breaks[2] || s.trust_breaks[3])
    std::printf("%-16s trusted %.2f breaks unhinted %d wrong %d nohints %d | missed on trusted frames: hinted %d "
                "unhinted %d (longest unhinted tag unseen %d frames)\n",
                name, s.trusted_frames / f, s.trust_breaks[1], s.trust_breaks[2], s.trust_breaks[3],
                s.trusted_missed_hinted, s.trusted_missed_unhinted, s.unhinted_unseen_max);
}

void print_seq_stats(const char* name, const SeqStats& s, double fps) {
  std::printf("%-16s frames %5d | modes full %4d tracked %4d fallback %4d | px %.3f rois %.1f | tags %6d both %6d | "
              "LOST %d NOT-IDENTICAL %d | new-tag delay (frames) n %d p50 %.0f p95 %.0f max %.0f (max %.0f ms) never %d\n",
              name, s.frames, s.mode_count[0], s.mode_count[1], s.mode_count[2],
              s.frames ? s.pixel_fraction_sum / s.frames : 0.0, s.frames ? s.rois_sum / s.frames : 0.0, s.full_tags,
              s.both_tags, s.tracked_lost, s.not_identical, static_cast<int>(s.delays.size()), pct(s.delays, 0.5),
              pct(s.delays, 0.95), pct(s.delays, 1.0), pct(s.delays, 1.0) * 1000.0 / fps, s.never_found);
  std::printf("%-16s   reasons:", "");
  for (int r = 1; r < 13; ++r)
    if (s.reason_count[r]) std::printf(" %s %d", tracking_fallback_name(static_cast<TrackingFallback>(r)), s.reason_count[r]);
  std::printf("\n");
}

int run_sequences(int argc, char** argv) {
  int width = 1600, height = 1200;
  int count = 4, frames = 120, jobs = static_cast<int>(std::thread::hardware_concurrency());
  uint64_t seed = 1;
  bool gate = false;
  std::vector<std::string> scenes{"typical", "clutter"}, motions{"drive", "spin", "mixed"};
  HintSpec hs;
  DetectorConfig cfg;
  cfg.backend = DetectorBackend::Fast;
  TrackingConfig tc;
  auto split = [](const std::string& s) {
    std::vector<std::string> v;
    size_t p = 0;
    while (p <= s.size()) {
      const size_t c = std::min(s.find(',', p), s.size());
      v.push_back(s.substr(p, c - p));
      p = c + 1;
    }
    return v;
  };
  for (int i = 1; i < argc; ++i) {
    std::string a = argv[i];
    auto next = [&]() { return i + 1 < argc ? std::string(argv[++i]) : std::string(); };
    if (a == "--sequence") continue;
    else if (a == "--seq-count") count = std::atoi(next().c_str());
    else if (a == "--seq-frames") frames = std::atoi(next().c_str());
    else if (a == "--seq-scenes") scenes = split(next());
    else if (a == "--seq-motions") motions = split(next());
    else if (a == "--seq-size") {
      const std::string v = next();
      if (std::sscanf(v.c_str(), "%dx%d", &width, &height) != 2) return 2;
    }
    else if (a == "--seed") seed = std::strtoull(next().c_str(), nullptr, 10);
    else if (a == "--jobs") jobs = std::max(1, std::atoi(next().c_str()));
    else if (a == "--gate") gate = true;
    else if (a == "--seq-hints") hs.mode = next();
    else if (a == "--hint-bias") {
      const std::string v = next();  // metres,degrees[,jitter ms]
      double ms = hs.time_jitter_s * 1e3;
      if (std::sscanf(v.c_str(), "%lf,%lf,%lf", &hs.pos_bias_m, &hs.yaw_bias_deg, &ms) < 2) return 2;
      hs.time_jitter_s = ms * 1e-3;
    }
    else if (a == "--hint-wrong-ids") hs.wrong_ids = true;
    else if (a == "--hint-unmapped") hs.unmapped_every = std::atoi(next().c_str());
    else if (a == "--a") { if (!tools::apply_opt(cfg, next())) return 2; }
    else if (a == "--t") { if (!tools::apply_tracking_opt(tc, next())) return 2; }
    else {
      std::fprintf(stderr,
                   "usage: %s --sequence [--seq-count N] [--seq-frames F] [--seq-scenes typical,clutter]\n"
                   "          [--seq-motions drive,spin,mixed,static] [--seed S] [--jobs J] [--gate]\n"
                   "          [--seq-hints none|pose|gyro] [--hint-bias M,DEG[,JITTER_MS]] [--hint-wrong-ids]\n"
                   "          [--a key=val] (detector) [--t key=val] (tracking: enabled interval bands overlap\n"
                   "          roi_margin vel_margin min_roi max_rois max_area max_gap_us max_missed use_hints\n"
                   "          hint_motion_margin max_hint_work hinted_bands hint_suspend)\n",
                   argv[0]);
      return 2;
    }
  }
  struct Job {
    SequenceSpec spec;
    SeqStats st;
  };
  std::vector<Job> jobs_v;
  for (const auto& sc : scenes)
    for (const auto& mo : motions)
      for (int k = 0; k < count; ++k) {
        Job j;
        j.spec.scene = sc;
        j.spec.motion = mo;
        j.spec.seed = seed * 1000 + static_cast<uint64_t>(k);
        j.spec.frames = frames;
        j.spec.width = width;
        j.spec.height = height;
        jobs_v.push_back(j);
      }
  std::atomic<int> nxt{0};
  std::vector<std::thread> th;
  for (int j = 0; j < jobs; ++j)
    th.emplace_back([&]() {
      for (int i; (i = nxt++) < static_cast<int>(jobs_v.size());)
        eval_sequence(jobs_v[i].spec, cfg, tc, jobs_v[i].st, hs);
    });
  for (auto& t : th) t.join();
  std::printf("tracking: enabled %d interval %d bands %d overlap %d roi_margin %.2f vel_margin %.2f max_missed %d | "
              "%d sequences x %d frames @60 fps, %dx%d\n",
              tc.enabled, tc.full_scan_interval, tc.scan_bands, tc.band_overlap_px, tc.roi_margin, tc.velocity_margin,
              tc.max_missed_frames, static_cast<int>(jobs_v.size()), frames, width, height);
  std::printf("          max_area %.2f max_work %.2f strict %d lost_search %.0f\n", tc.max_roi_area_fraction,
              tc.max_frame_work, tc.strict_rerun, tc.lost_search_px);
  std::printf("hints: %s", hs.mode.c_str());
  if (hs.mode != "none")
    std::printf(" (bias %.2f m %.1f deg, timing +-%.1f ms%s) | use_hints %d hint_motion_margin %.2f max_hint_work %.2f "
                "hinted_bands %d suspend %d",
                hs.pos_bias_m, hs.yaw_bias_deg, hs.time_jitter_s * 1e3, hs.wrong_ids ? ", WRONG IDS" : "", tc.use_hints,
                tc.hint_motion_margin, tc.max_hint_work, tc.hinted_scan_bands, tc.hint_suspend_frames);
  std::printf("\n");
  SeqStats total;
  for (const auto& sc : scenes)
    for (const auto& mo : motions) {
      SeqStats s;
      for (const auto& j : jobs_v)
        if (j.spec.scene == sc && j.spec.motion == mo) s.add(j.st);
      print_seq_stats((sc + "/" + mo).c_str(), s, 60.0);
      total.add(s);
    }
  print_seq_stats("ALL", total, 60.0);
  if (hs.mode != "none") {
    for (const auto& sc : scenes)
      for (const auto& mo : motions) {
        SeqStats s;
        for (const auto& j : jobs_v)
          if (j.spec.scene == sc && j.spec.motion == mo) s.add(j.st);
        print_hint_stats((sc + "/" + mo).c_str(), s);
      }
    print_hint_stats("ALL", total);
  }
  std::printf("tag_lost/not_provable re-runs: tag really gone %d, tag present %d (outside windows %d, inside but not "
              "provable %d)\n",
              total.lost_genuine, total.lost_window, total.lost_outside, total.lost_inside);
  for (const auto& n : total.diag) std::printf("  diag: %s\n", n.c_str());
  std::printf("fallback reasons:");
  for (int r = 1; r < 13; ++r)
    if (total.reason_count[r]) std::printf(" %s %d", tracking_fallback_name(static_cast<TrackingFallback>(r)), total.reason_count[r]);
  std::printf("\n");
  std::printf("time per frame (us; %d parallel jobs%s):\n", jobs, jobs > 1 ? " - relative only, use --jobs 1" : "");
  auto row = [&](const char* name, std::vector<double> v) {
    std::printf("  %-22s n %5d  p50 %7.0f  p95 %7.0f  p99 %7.0f  max %7.0f\n", name, static_cast<int>(v.size()),
                pctd(v, 0.5), pctd(v, 0.95), pctd(v, 0.99), pctd(v, 1.0));
  };
  row("tracking off (full)", total.full_us);
  row("tracking on (all)", total.track_us);
  static const char* mn[3] = {"  on: full", "  on: tracked", "  on: fallback_full"};
  for (int m = 0; m < 3; ++m) {
    std::vector<double> v;
    for (size_t i = 0; i < total.modes.size(); ++i)
      if (total.modes[i] == m) v.push_back(total.track_us[i]);
    if (!v.empty()) row(mn[m], v);
  }
  // Work bound: tracker frames costing clearly more than the same frame's full detect.
  int over = 0;
  for (size_t i = 0; i < total.modes.size(); ++i)
    over += total.track_us[i] > 1.10 * total.full_us[i] + 300.0;
  std::printf("  frames where tracker > 1.1 x full + 0.3 ms: %d of %d\n", over, total.frames);
  for (const auto& n : total.notes) std::printf("  %s\n", n.c_str());
  const bool pass = total.tracked_lost == 0 && total.not_identical == 0;
  std::printf("TRACKING CHECK: %s\n", pass ? "PASS (0 tracked tags lost, all reported tags bit-identical)" : "FAIL");
  return gate && !pass ? 1 : 0;
}

int main(int argc, char** argv) {
  for (int i = 1; i < argc; ++i)
    if (std::strcmp(argv[i], "--sequence") == 0) return run_sequences(argc, argv);
  Opts o;
  o.a.backend = DetectorBackend::Fast;
  o.b.backend = DetectorBackend::Reference;
  for (int i = 1; i < argc; ++i) {
    std::string a = argv[i];
    auto next = [&]() { return i + 1 < argc ? std::string(argv[++i]) : std::string(); };
    if (a == "--dataset") o.dataset = next();
    else if (a == "--generate") o.generate = std::atoi(next().c_str());
    else if (a == "--seed") o.seed = std::strtoull(next().c_str(), nullptr, 10);
    else if (a == "--jobs") o.jobs = std::max(1, std::atoi(next().c_str()));
    else if (a == "--limit") o.limit = std::atoi(next().c_str());
    else if (a == "--gate") o.gate = true;
    else if (a == "--json") o.json = next();
    else if (a == "--only") o.only = next();
    else if (a == "--misses") o.show_misses = std::atoi(next().c_str());
    else if (a == "--worst") o.worst = std::atoi(next().c_str());
    else if (a == "--cov") o.cov = true;
    else if (a == "--cov-raw") o.cov_raw = true;
    else if (a == "--cov-raw-blur") o.cov_raw_blur = true;
    else if (a == "--cov-raw-sat") o.cov_raw_sat = true;
    else if (a == "--cov-dump") o.cov_dump = next();
    else if (a == "--cov-min-n") o.cov_min_n = std::atoi(next().c_str());
    else if (a == "--no-b") o.no_b = true;
    else if (a == "--gen-size") {
      if (std::sscanf(next().c_str(), "%dx%d", &o.gen_w, &o.gen_h) != 2) { usage(argv[0]); return 2; }
    }
    else if (a == "--cov-check") {
      o.cov = true;
      if (std::sscanf(next().c_str(), "%lf,%lf", &o.cov_lo, &o.cov_hi) != 2) { usage(argv[0]); return 2; }
    }
    else if (a == "--a") { if (!tools::apply_opt(o.a, next())) { usage(argv[0]); return 2; } }
    else if (a == "--b") { if (!tools::apply_opt(o.b, next())) { usage(argv[0]); return 2; } }
    else { usage(argv[0]); return 2; }
  }
  if (o.cov_raw) {
    orion::detail::CornerCovModel& m = orion::detail::corner_cov_model();
    m.fit_scale = 1.0;
    m.fit_floor = 0.0;
    m.fit_floor_blur = 0.0;
    m.fit_floor_sat = 0.0;
    m.fit_floor_inv_side = m.fit_floor_side = 0.0;
    m.fit_mixed = 1.0;
    m.pat_scale = 1.0;
    m.pat_floor = 0.0;
    m.pat_floor_blur = 0.0;
  }
  if (o.cov_raw_blur) {  // cov = propagated + s^2 I: a second raw run recovers the blur per corner
    orion::detail::CornerCovModel& m = orion::detail::corner_cov_model();
    m.fit_scale = 1.0;
    m.fit_floor = 0.0;
    m.fit_floor_blur = 1.0;
    m.fit_floor_sat = 0.0;
    m.fit_floor_inv_side = m.fit_floor_side = 0.0;
    m.fit_mixed = 1.0;
    m.pat_scale = 1.0;
    m.pat_floor = 0.0;
    m.pat_floor_blur = 1.0;
  }
  if (o.cov_raw_sat) {  // cov = propagated + saturation^2 I
    orion::detail::CornerCovModel& m = orion::detail::corner_cov_model();
    m.fit_scale = 1.0;
    m.fit_floor = 0.0;
    m.fit_floor_blur = 0.0;
    m.fit_floor_sat = 1.0;
    m.fit_floor_inv_side = m.fit_floor_side = 0.0;
    m.fit_mixed = 1.0;
    m.pat_scale = 1.0;
    m.pat_floor = 0.0;
    m.pat_floor_blur = 0.0;
  }
  int nframes = o.generate;
  if (!o.dataset.empty()) {
    FILE* f = std::fopen((o.dataset + "/DATASET").c_str(), "r");
    unsigned long long s = 0;
    if (!f || std::fscanf(f, "seed=%llu frames=%d", &s, &nframes) != 2) {
      std::fprintf(stderr, "cannot read %s/DATASET (generate it with orion-dataset)\n", o.dataset.c_str());
      return 2;
    }
    std::fclose(f);
  }
  if (o.limit >= 0) nframes = std::min(nframes, o.limit);
  if (nframes <= 0) { usage(argv[0]); return 2; }

  std::vector<Frame> meta(nframes);  // GT only (images dropped after use)
  std::vector<FrameResult> ra(nframes), rb(nframes);
  std::atomic<int> next{0}, failed{0};
  std::vector<std::thread> th;
  for (int j = 0; j < o.jobs; ++j)
    th.emplace_back([&]() {
      Detector da(o.a), db(o.b);
      std::vector<Detection> out;
      Frame fr;
      for (int i; (i = next++) < nframes;) {
        if (!o.dataset.empty()) {
          char p[1024];
          std::snprintf(p, sizeof p, "%s/%05d.pgm", o.dataset.c_str(), i);
          bool ok = read_pgm(p, fr.img);
          std::snprintf(p, sizeof p, "%s/%05d.txt", o.dataset.c_str(), i);
          ok = ok && read_gt(p, fr);
          if (!ok) { ++failed; continue; }
        } else {
          generate_dataset_frame(o.seed, i, fr, o.gen_w, o.gen_h);
        }
        auto t0 = std::chrono::steady_clock::now();
        da.detect(fr.img.view(), out);
        auto t1 = std::chrono::steady_clock::now();
        ra[i] = match_frame(fr, out);
        ra[i].detect_us = std::chrono::duration<double, std::micro>(t1 - t0).count();
        if (o.no_b) {
          rb[i] = ra[i];
        } else {
          t0 = std::chrono::steady_clock::now();
          db.detect(fr.img.view(), out);
          t1 = std::chrono::steady_clock::now();
          rb[i] = match_frame(fr, out);
          rb[i].detect_us = std::chrono::duration<double, std::micro>(t1 - t0).count();
        }
        meta[i].meta = fr.meta;
        meta[i].gt = fr.gt;
      }
    });
  for (auto& t : th) t.join();
  if (failed) { std::fprintf(stderr, "%d frames failed to load\n", failed.load()); return 2; }

  DatasetStats sa, sb;
  for (int i = 0; i < nframes; ++i) {
    accumulate(sa, meta[i], ra[i], &rb[i]);
    accumulate(sb, meta[i], rb[i], &ra[i]);
  }
  Detector probe(o.a), probe_b(o.b);
  std::printf("A = %s (simd %s)   B = %s   frames=%d\n", probe.backend_name(), Detector::simd_backend(),
              probe_b.backend_name(), nframes);
  std::printf("%-24s %5s | %7s %7s | %4s %4s | %3s %3s | %7s %7s | %6s %6s | %6s %6s | %6s %6s | %s\n", "bucket", "GT",
              "recA%", "recB%", "FPA", "FPB", "WiA", "WiB", "rmseA", "rmseB", "p50A", "p50B", "p95A", "p95B", "maxA",
              "maxB", "gate");
  bool all_ok = true;
  FILE* js = o.json.empty() ? nullptr : std::fopen(o.json.c_str(), "w");
  if (js) std::fprintf(js, "{\"frames\": %d, \"buckets\": {", nframes);
  bool first = true;
  for (auto& [name, A] : sa.buckets) {
    const BucketStats& B = sb.buckets[name];
    const double ra_ = A.recall(), rb_ = B.recall();
    const double ea = rmse(A.err_common), eb = rmse(B.err_common);
    std::string why;
    if (ra_ < rb_ - 0.002) why += " recall";
    if (A.false_pos > B.false_pos) why += " FP";
    if (A.wrong_id > B.wrong_id) why += " wrongID";
    if (ea > eb + 0.01) why += " rmse";
    const bool ok = why.empty();
    all_ok = all_ok && ok;
    if (o.only.empty() || name.rfind(o.only, 0) == 0)
      std::printf("%-24s %5d | %7.2f %7.2f | %4d %4d | %3d %3d | %7.4f %7.4f | %6.3f %6.3f | %6.3f %6.3f | %6.2f %6.2f | %s%s\n",
                  name.c_str(), A.gt, 100 * ra_, 100 * rb_, A.false_pos, B.false_pos, A.wrong_id, B.wrong_id, ea, eb,
                  percentile(A.err_common, 0.5), percentile(B.err_common, 0.5), percentile(A.err_common, 0.95),
                  percentile(B.err_common, 0.95), percentile(A.err_common, 1.0), percentile(B.err_common, 1.0),
                  ok ? "ok" : "FAIL", why.c_str());
    if (js) {
      std::fprintf(js,
                   "%s\n  \"%s\": {\"gt\": %d, \"recall_a\": %.6f, \"recall_b\": %.6f, \"fp_a\": %d, \"fp_b\": %d, "
                   "\"wrong_id_a\": %d, \"wrong_id_b\": %d, \"rmse_common_a\": %.6f, \"rmse_common_b\": %.6f, "
                   "\"rmse_own_a\": %.6f, \"rmse_own_b\": %.6f, \"p95_a\": %.6f, \"p95_b\": %.6f, \"gate\": %s}",
                   first ? "" : ",", name.c_str(), A.gt, ra_, rb_, A.false_pos, B.false_pos, A.wrong_id, B.wrong_id, ea, eb,
                   rmse(A.err), rmse(B.err), percentile(A.err_common, 0.95), percentile(B.err_common, 0.95),
                   ok ? "true" : "false");
      first = false;
    }
  }
  std::printf("own-set corner RMSE (all tags each backend found): A %.4f px (%zu corners)  B %.4f px (%zu corners)\n",
              rmse(sa.buckets["all"].err), sa.buckets["all"].err.size(), rmse(sb.buckets["all"].err),
              sb.buckets["all"].err.size());
  std::printf("mean detect time per frame (1 job each, %d jobs in parallel): A %.2f ms  B %.2f ms\n", o.jobs,
              sa.total_us / nframes / 1000, sb.total_us / nframes / 1000);
  // Differences, for debugging.
  int shown = 0;
  for (int i = 0; i < nframes && shown < o.show_misses; ++i)
    for (size_t g = 0; g < meta[i].gt.size() && shown < o.show_misses; ++g) {
      const bool fa = ra[i].gt_match[g] >= 0, fb = rb[i].gt_match[g] >= 0;
      if (fa != fb) {
        std::printf("  diff frame %05d tag %3d side %6.1f tilt %4.1f %-13s %-9s: %s\n", i, meta[i].gt[g].id,
                    meta[i].gt[g].side_px, meta[i].gt[g].tilt_deg, scenario_name(meta[i].meta.scenario),
                    lens_name(meta[i].meta.lens), fa ? "only A" : "only B");
        ++shown;
      }
    }
  for (int i = 0; i < nframes && shown < 2 * o.show_misses; ++i) {
    if (ra[i].false_pos > rb[i].false_pos || ra[i].wrong_id > rb[i].wrong_id) {
      std::printf("  frame %05d: A has FP %d wrongID %d (B: %d %d)\n", i, ra[i].false_pos, ra[i].wrong_id,
                  rb[i].false_pos, rb[i].wrong_id);
      ++shown;
    }
  }
  if (o.worst > 0) {
    struct W { double e; int f; size_t g; };
    std::vector<W> ws;
    for (int i = 0; i < nframes; ++i)
      for (size_t g = 0; g < meta[i].gt.size(); ++g)
        if (ra[i].gt_match[g] >= 0) {
          double m = 0;
          for (double e : ra[i].gt_err[g]) m = std::max(m, e);
          ws.push_back({m, i, g});
        }
    std::sort(ws.begin(), ws.end(), [](const W& x, const W& y) { return x.e > y.e; });
    for (int k = 0; k < o.worst && k < (int)ws.size(); ++k) {
      const auto& gt = meta[ws[k].f].gt[ws[k].g];
      std::printf("  worst A: frame %05d tag %3d err %.2f side %.1f tilt %.1f %s %s vis %d occ %d\n", ws[k].f, gt.id, ws[k].e,
                  gt.side_px, gt.tilt_deg, scenario_name(meta[ws[k].f].meta.scenario), lens_name(meta[ws[k].f].meta.lens),
                  gt.fully_visible, gt.occluded);
    }
  }
  if (js) {
    std::fprintf(js, "\n}, \"gate_pass\": %s, \"mean_us_a\": %.1f, \"mean_us_b\": %.1f}\n", all_ok ? "true" : "false",
                 sa.total_us / nframes, sb.total_us / nframes);
    std::fclose(js);
  }
  std::printf("ACCURACY GATE: %s\n", all_ok ? "PASS" : "FAIL");
  bool cov_ok = true;
  if (o.cov) {
    cov_ok = print_cov(sa, sb, o.cov_lo, o.cov_hi);
    cov_ok = print_cov_sizes(meta, ra, o.cov_lo, o.cov_hi, o.cov_min_n) && cov_ok;
  }
  if (!o.cov_dump.empty()) {
    if (FILE* f = std::fopen(o.cov_dump.c_str(), "w")) {
      std::fprintf(f, "frame scenario lens side tilt occluded fitted ex ey cxx cxy cyy margin k gx gy gcx gcy W\n");
      for (int i = 0; i < nframes; ++i)
        for (size_t g = 0; g < meta[i].gt.size(); ++g) {
          if (ra[i].gt_match[g] < 0) continue;
          for (int k = 0; k < 4; ++k) {
            const auto& c = ra[i].gt_cov[g];
            const auto& gc = meta[i].gt[g].corners;
            const double cx = 0.25 * (gc[0][0] + gc[1][0] + gc[2][0] + gc[3][0]);
            const double cy = 0.25 * (gc[0][1] + gc[1][1] + gc[2][1] + gc[3][1]);
            std::fprintf(f, "%d %s %s %.3f %.2f %d %d %.6g %.6g %.6g %.6g %.6g %.2f %d %.4f %.4f %.4f %.4f %d\n", i,
                         scenario_name(meta[i].meta.scenario), lens_name(meta[i].meta.lens), meta[i].gt[g].side_px,
                         meta[i].gt[g].tilt_deg, meta[i].gt[g].occluded ? 1 : 0, (ra[i].gt_fitted[g] >> k) & 1,
                         c[5 * k], c[5 * k + 1], c[5 * k + 2], c[5 * k + 3], c[5 * k + 4], ra[i].gt_margin[g], k,
                         gc[k][0], gc[k][1], cx, cy, meta[i].meta.width);
          }
        }
      std::fclose(f);
    }
  }
  return ((o.gate && !all_ok) || !cov_ok) ? 1 : 0;
}
