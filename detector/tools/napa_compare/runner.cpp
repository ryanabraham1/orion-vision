// Head-to-head detector runner: Orion or NAPA on the same PGM frames, same timing method.
//
// One source, two builds:
//   orion-pgm-runner  (CMake target in detector/tools; Orion's fast backend)
//   napa-pgm-runner   (built by fetch_napa.sh with -DORION_RUNNER_NAPA against a locally fetched
//                      NAPA checkout; that binary links GPL-3.0 code, is never installed or shipped,
//                      and no NAPA source is in this repository)
//
// Both: load every frame into memory, restrict the process to --cpus, untimed warm-up passes,
// then timed passes over all frames (steady_clock around the detect call only). Writes the
// detections of the first timed pass (--dets) and every timed sample (--times), and prints
// p50 / p95 / p99 / mean.
//
//   orion-pgm-runner --dir FRAMES --count N [--cpus 2,3] [--threads 2] [--warmup 1] [--passes 3]
//                    [--set decimate=1.5,min_wb_diff=25 ...] --dets d.txt --times t.txt
//   napa-pgm-runner  ... same, plus NAPA's own parameters --napa key=val (min_tag_px, max_hamming,
//                    min_contrast, min_border_cells, sharpening_x100, split_touching, max_out);
//                    defaults = NapaDetector() in Python (napa_vision 0.6.2).
//   orion-pgm-runner  --rois-gt PAD: oracle proposals. Search only the ground-truth tag boxes, each
//                    grown by max(8 px, PAD x its longer side), with Detector::detect(rois): the best
//                    case for a sparse-proposal front-end on Orion's back-end (proposals free and
//                    perfect). Ground truth is read before timing; only detect() is timed.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <string>
#include <vector>

#include <sched.h>

#if defined(ORION_RUNNER_NAPA)
extern "C" {
#include "napa_core.h"
}
#else
#include "../eval/config_opts.h"
#include "orion/detector.h"
#endif

namespace {

struct Img {
  int w = 0, h = 0;
  std::vector<uint8_t> px;
  std::vector<int> rois;   // x0 y0 x1 y1 ... (--rois-gt)
};

// Ground-truth tag36h11 boxes of one frame (orion-dataset text format), grown by `pad`.
bool read_gt_rois(const char* path, double pad, Img& im) {
  FILE* f = std::fopen(path, "r");
  if (!f) return false;
  char line[1024];
  bool head = true;
  while (std::fgets(line, sizeof line, f)) {
    if (head) {
      head = false;
      continue;
    }
    int fam = 0, id = 0;
    double side = 0, tilt = 0, a = 0, b = 0, c[8];
    if (std::sscanf(line, "%d %d %lf %lf %lf %lf %lf %lf %lf %lf %lf %lf %lf %lf", &fam, &id, &side, &tilt, &a, &b, &c[0],
                    &c[1], &c[2], &c[3], &c[4], &c[5], &c[6], &c[7]) != 14 || fam != 0)
      continue;
    double x0 = 1e9, y0 = 1e9, x1 = -1e9, y1 = -1e9;
    for (int k = 0; k < 4; ++k) {
      x0 = std::min(x0, c[2 * k]);
      x1 = std::max(x1, c[2 * k]);
      y0 = std::min(y0, c[2 * k + 1]);
      y1 = std::max(y1, c[2 * k + 1]);
    }
    const double g = std::max(8.0, pad * std::max(x1 - x0, y1 - y0));
    im.rois.insert(im.rois.end(), {int(std::floor(x0 - g)), int(std::floor(y0 - g)), int(std::ceil(x1 + g)) + 1,
                                   int(std::ceil(y1 + g)) + 1});
  }
  std::fclose(f);
  return true;
}

bool read_pgm(const char* path, Img& im) {
  FILE* f = std::fopen(path, "rb");
  if (!f) return false;
  int maxv = 0;
  bool ok = std::fscanf(f, "P5 %d %d %d", &im.w, &im.h, &maxv) == 3 && maxv == 255 && std::fgetc(f) != EOF;
  if (ok) {
    im.px.resize(size_t(im.w) * im.h);
    ok = std::fread(im.px.data(), 1, im.px.size(), f) == im.px.size();
  }
  std::fclose(f);
  return ok;
}

struct Det {
  int id, hamming;
  double margin;
  double c[8];
};

std::vector<int> parse_ints(const std::string& s) {
  std::vector<int> v;
  size_t p = 0;
  while (p < s.size()) {
    size_t q = s.find(',', p);
    if (q == std::string::npos) q = s.size();
    v.push_back(std::atoi(s.substr(p, q - p).c_str()));
    p = q + 1;
  }
  return v;
}

double pct(std::vector<double> v, double p) {
  if (v.empty()) return 0;
  std::sort(v.begin(), v.end());
  const size_t k = std::min(v.size() - 1, size_t(std::ceil(p * double(v.size())) - 1));
  return v[k];
}

#if defined(ORION_RUNNER_NAPA)
class Backend {
 public:
  bool configure(const std::vector<std::string>& sets, int threads, std::string& err) {
    // NapaDetector() defaults (napa_vision/napa_detector.py, 0.6.2): min_tag_px 22, max_hamming = the
    // family's recommended value (3 for tag36h11), min_contrast 20, min_border_cells 22, sharpening 0.25,
    // split_touching "auto" (2), max_detections 64, no shadow pass.
    p_ = napa_params{22, 3, 20, 22, 25, 2};
    for (const auto& kv : sets) {
      const auto eq = kv.find('=');
      if (eq == std::string::npos) return (err = "bad --napa " + kv), false;
      const std::string k = kv.substr(0, eq);
      const int v = std::atoi(kv.c_str() + eq + 1);
      if (k == "min_tag_px") p_.min_tag_px = v;
      else if (k == "max_hamming") p_.max_hamming = v;
      else if (k == "min_contrast") p_.min_contrast = v;
      else if (k == "min_border_cells") p_.min_border_cells = v;
      else if (k == "sharpening_x100") p_.sharpening_x100 = v;
      else if (k == "split_touching") p_.split_touching = v;
      else if (k == "max_out") max_out_ = v;
      else return (err = "unknown --napa key " + k), false;
    }
    if (napa_params_size() != int(sizeof(napa_params))) return (err = "napa_params layout mismatch"), false;
    det_ = napa_create();
    if (!det_) return (err = "napa_create failed"), false;
    if (threads != 1 && napa_set_threads(det_, threads) != 0) return (err = "napa_set_threads failed"), false;
    buf_.resize(size_t(max_out_));
    return true;
  }
  ~Backend() {
    if (det_) napa_destroy(det_);
  }
  const char* name() const { return "napa"; }
  std::string describe() const {
    char b[256];
    std::snprintf(b, sizeof b, "napa min_tag_px=%d max_hamming=%d min_contrast=%d min_border_cells=%d sharpening_x100=%d "
                  "split_touching=%d max_out=%d", p_.min_tag_px, p_.max_hamming, p_.min_contrast, p_.min_border_cells,
                  p_.sharpening_x100, p_.split_touching, max_out_);
    return b;
  }
  int detect(const Img& im) {
    n_ = napa_detect(det_, im.px.data(), im.w, im.h, im.w, &p_, buf_.data(), max_out_);
    if (n_ == max_out_) ++capped;
    return n_;
  }
  void results(std::vector<Det>& out) const {
    out.clear();
    for (int i = 0; i < n_; ++i) {
      Det d{buf_[i].id, buf_[i].hamming, buf_[i].decision_margin, {}};
      std::memcpy(d.c, buf_[i].corners, sizeof d.c);
      out.push_back(d);
    }
  }
  int capped = 0;

 private:
  napa_params p_{};
  napa_detector* det_ = nullptr;
  int max_out_ = 64, n_ = 0;
  std::vector<napa_detection> buf_;
};
#else
class Backend {
 public:
  bool configure(const std::vector<std::string>& sets, int threads, std::string& err) {
    cfg_.threads = threads;
    cfg_.backend = orion::DetectorBackend::Fast;
    for (const auto& s : sets)
      if (!orion::tools::apply_opt(cfg_, s)) return (err = "bad --set " + s), false;
    det_ = std::make_unique<orion::Detector>(cfg_);
    out_.reserve(64);
    return true;
  }
  const char* name() const { return "orion"; }
  std::string describe() const {
    char b[256];
    std::snprintf(b, sizeof b, "orion %s simd=%s threads=%d decimate=%.2f min_wb_diff=%d max_hamming=%d min_margin=%.0f",
                  det_->backend_name(), orion::Detector::simd_backend(), cfg_.threads, cfg_.quad_decimate,
                  cfg_.min_white_black_diff, cfg_.max_hamming, cfg_.min_decision_margin);
    return b;
  }
  int detect(const Img& im) {
    const orion::ImageU8 img{im.px.data(), im.w, im.h, im.w};
    if (!use_rois) return det_->detect(img, out_);
    static_assert(sizeof(orion::Roi) == 4 * sizeof(int));
    return det_->detect(img, reinterpret_cast<const orion::Roi*>(im.rois.data()), im.rois.size() / 4, out_);
  }
  bool use_rois = false;
  void results(std::vector<Det>& out) const {
    out.clear();
    for (const auto& d : out_) {
      Det r{d.id, d.hamming, d.decision_margin, {}};
      for (int k = 0; k < 4; ++k) {
        r.c[2 * k] = d.corners[k][0];
        r.c[2 * k + 1] = d.corners[k][1];
      }
      out.push_back(r);
    }
  }
  int capped = 0;

 private:
  orion::DetectorConfig cfg_;
  std::unique_ptr<orion::Detector> det_;
  std::vector<orion::Detection> out_;
};
#endif

}  // namespace

int main(int argc, char** argv) {
  std::string dir, dets_path, times_path;
  int count = 0, threads = 1, warmup = 1, passes = 3, chunk = 0;
  double rois_gt = -1;
  std::vector<int> cpus;
  std::vector<std::string> sets;
  for (int i = 1; i < argc; ++i) {
    const std::string a = argv[i];
    auto next = [&]() -> std::string {
      if (i + 1 >= argc) {
        std::fprintf(stderr, "%s needs a value\n", a.c_str());
        std::exit(2);
      }
      return argv[++i];
    };
    if (a == "--dir") dir = next();
    else if (a == "--count") count = std::atoi(next().c_str());
    else if (a == "--threads") threads = std::atoi(next().c_str());
    else if (a == "--cpus") cpus = parse_ints(next());
    else if (a == "--warmup") warmup = std::atoi(next().c_str());
    else if (a == "--passes") passes = std::max(1, std::atoi(next().c_str()));
    else if (a == "--chunk") chunk = std::atoi(next().c_str());
    else if (a == "--dets") dets_path = next();
    else if (a == "--times") times_path = next();
    else if (a == "--set" || a == "--napa") sets.push_back(next());
    else if (a == "--rois-gt") rois_gt = std::atof(next().c_str());
    else {
      std::fprintf(stderr, "unknown option %s (see the header of runner.cpp)\n", a.c_str());
      return 2;
    }
  }
  if (dir.empty() || count <= 0) {
    std::fprintf(stderr, "need --dir and --count\n");
    return 2;
  }
  // Restrict this thread before the detector exists: every worker thread it creates inherits the
  // mask, so both detectors get exactly the same cores.
  if (!cpus.empty()) {
    cpu_set_t set;
    CPU_ZERO(&set);
    for (int c : cpus) CPU_SET(c, &set);
    if (sched_setaffinity(0, sizeof set, &set) != 0) std::perror("sched_setaffinity");
  }
  // --chunk N holds N frames at a time (default: all). Each chunk gets its own warm-up and passes.
  if (chunk <= 0 || chunk > count) chunk = count;
  std::vector<Img> frames;
  auto load = [&](int first) {
    frames.resize(size_t(std::min(chunk, count - first)));
    for (size_t k = 0; k < frames.size(); ++k) {
      char p[4096];
      std::snprintf(p, sizeof p, "%s/%05d.pgm", dir.c_str(), first + int(k));
      if (!read_pgm(p, frames[k])) {
        std::fprintf(stderr, "cannot read %s\n", p);
        return false;
      }
      std::snprintf(p, sizeof p, "%s/%05d.txt", dir.c_str(), first + int(k));
      if (rois_gt >= 0 && !read_gt_rois(p, rois_gt, frames[k])) {
        std::fprintf(stderr, "cannot read %s\n", p);
        return false;
      }
    }
    return true;
  };
  Backend be;
  std::string err;
#if defined(ORION_RUNNER_NAPA)
  if (rois_gt >= 0) {
    std::fprintf(stderr, "--rois-gt is Orion only\n");
    return 2;
  }
#else
  be.use_rois = rois_gt >= 0;
#endif
  if (!be.configure(sets, threads, err)) {
    std::fprintf(stderr, "%s\n", err.c_str());
    return 2;
  }
  std::vector<double> all;
  std::vector<std::vector<double>> per(static_cast<size_t>(count));
  FILE* df = dets_path.empty() ? nullptr : std::fopen(dets_path.c_str(), "w");
  std::vector<Det> res;
  for (int first = 0; first < count; first += chunk) {
  if (!load(first)) return 2;
  for (int w = 0; w < warmup; ++w)
    for (const auto& f : frames) be.detect(f);
  for (int pass = 0; pass < passes; ++pass) {
    for (size_t k = 0; k < frames.size(); ++k) {
      const size_t i = size_t(first) + k;
      const auto t0 = std::chrono::steady_clock::now();
      const int n = be.detect(frames[k]);
      const double us = std::chrono::duration<double, std::micro>(std::chrono::steady_clock::now() - t0).count();
      if (n < 0) {
        std::fprintf(stderr, "detect failed on frame %zu (%d)\n", i, n);
        return 1;
      }
      all.push_back(us);
      per[i].push_back(us);
      if (pass == 0 && df) {
        be.results(res);
        for (const auto& d : res) {
          std::fprintf(df, "%zu %d %d %.3f", i, d.id, d.hamming, d.margin);
          for (double v : d.c) std::fprintf(df, " %.6f", v);
          std::fprintf(df, "\n");
        }
      }
    }
  }
  }
  if (df) std::fclose(df);
  if (!times_path.empty())
    if (FILE* tf = std::fopen(times_path.c_str(), "w")) {
      for (size_t i = 0; i < per.size(); ++i)
        for (size_t k = 0; k < per[i].size(); ++k) std::fprintf(tf, "%zu %zu %.2f\n", k, i, per[i][k]);
      std::fclose(tf);
    }
  double sum = 0;
  for (double v : all) sum += v;
  std::printf("%s | %s | frames %d x %d passes, %dx%d | cpus %s | ms p50 %.3f p95 %.3f p99 %.3f mean %.3f%s\n",
              be.name(), be.describe().c_str(), count, passes, frames[0].w, frames[0].h,
              cpus.empty() ? "all" : [&] {
                static std::string s;
                for (int c : cpus) s += (s.empty() ? "" : ",") + std::to_string(c);
                return s.c_str();
              }(),
              pct(all, .5) / 1000, pct(all, .95) / 1000, pct(all, .99) / 1000, sum / double(all.size()) / 1000,
              be.capped ? "  [max_out reached on some frames]" : "");
  return 0;
}
