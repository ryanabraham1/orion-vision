// Cross-platform consistency: the synthetic renderer and BOTH detector backends must give
// bit-identical results on every platform (x86-64 / aarch64, gcc / clang, glibc / musl,
// libstdc++ / libc++, AVX2 / NEON / scalar kernels). The accuracy gate is only meaningful on a
// CI runner if it sees the same frames and the same detections as on a dev machine; a native
// aarch64 gcc build once failed the gate because FP contraction, argument evaluation order and
// libm differences changed both the dataset and the detections.
//
// For a fixed set of dataset frames (every scenario and size class) this hashes
//   - the rendered pixels,
//   - every field of every fast-backend detection (all bits of corners, homography, margin),
//   - the same for the reference backend,
//   - separately, the per-corner covariances (corner_cov, corner_cov_fitted) of both backends,
// and compares with golden values recorded on x86-64. The same golden values must hold under
// qemu-aarch64 (ctest -L unit in the arm64 cross build) and on native aarch64 CI.
//
//   test_xarch_consistency           check
//   test_xarch_consistency --print   print the table (to update the golden values after an
//                                    intentional change of the renderer or the detector)
#include <cstdint>
#include <cstdio>
#include <cstring>
#include <string>
#include <vector>

#include "check.h"
#include "dataset.h"

using namespace orion;

namespace {

struct Fnv {
  uint64_t h = 1469598103934665603ull;
  void bytes(const void* p, size_t n) {
    const auto* b = static_cast<const uint8_t*>(p);
    for (size_t i = 0; i < n; ++i) h = (h ^ b[i]) * 1099511628211ull;
  }
  template <class T>
  void pod(const T& v) { bytes(&v, sizeof v); }
};

uint64_t hash_pixels(synth::Gray8& g) {
  Fnv f;
  f.pod(g.width);
  f.pod(g.height);
  for (int y = 0; y < g.height; ++y) f.bytes(g.row(y), static_cast<size_t>(g.width));
  return f.h;
}

uint64_t hash_dets(const std::vector<Detection>& v) {
  Fnv f;
  const uint64_t n = v.size();
  f.pod(n);
  for (const auto& d : v) {
    f.pod(d.id);
    f.pod(d.hamming);
    f.pod(d.decision_margin);
    f.pod(d.corners);
    f.pod(d.center);
    f.pod(d.homography);
  }
  return f.h;
}

uint64_t hash_cov(const std::vector<Detection>& v) {
  Fnv f;
  const uint64_t n = v.size();
  f.pod(n);
  for (const auto& d : v) {
    f.pod(d.corner_cov);
    f.pod(d.corner_cov_fitted);
  }
  return f.h;
}

struct Golden {
  int index;
  uint64_t pixels, fast, ref, fast_cov, ref_cov;
  uint64_t pattern;  // fast backend with pattern_fit: detections and covariances
};

// Recorded on x86-64 (gcc 15, glibc 2.43, AVX2); covariance columns added with corner_cov (the
// first three hash columns were unchanged by that addition). Frame index i: scenario i % 11, size class
// (i / 11) % 4 (see generate_dataset_frame).
const Golden kGolden[] = {
#include "xarch_golden.inc"
};

std::vector<int> frame_indices() {
  std::vector<int> v;
  for (int s = 0; s < 11; ++s) {
    v.push_back(s + 11 * (s % 4));
    v.push_back(s + 11 * ((s + 2) % 4));
  }
  return v;
}

}  // namespace

int main(int argc, char** argv) {
  const bool print = argc > 1 && std::strcmp(argv[1], "--print") == 0;
  DetectorConfig cf;
  cf.backend = DetectorBackend::Fast;
  cf.threads = 2;
  DetectorConfig cr;
  cr.backend = DetectorBackend::Reference;
  cr.threads = 1;
  DetectorConfig cp = cf;
  cp.pattern_fit = true;
  Detector fast(cf), ref(cr), pattern(cp);
  std::vector<Detection> df, dr, dp;
  synth::Frame fr;
  int checked = 0, skipped = 0;
  uint64_t all = 0;
  for (int idx : frame_indices()) {
    synth::generate_dataset_frame(1, idx, fr);
#ifndef ORION_SYNTH_HAVE_JPEG
    if (fr.meta.jpeg_quality > 0) {  // renderer built without libjpeg-turbo: different pixels
      ++skipped;
      continue;
    }
#endif
    const uint64_t hp = hash_pixels(fr.img);
    fast.detect(fr.img.view(), df);
    ref.detect(fr.img.view(), dr);
    pattern.detect(fr.img.view(), dp);
    const uint64_t hf = hash_dets(df), hr = hash_dets(dr), hfc = hash_cov(df), hrc = hash_cov(dr);
    const uint64_t hpf = hash_dets(dp) ^ 3 * hash_cov(dp);
    all ^= hp + 3 * hf + 7 * hr;
    if (print) {
      std::printf("    {%d, 0x%016llxull, 0x%016llxull, 0x%016llxull, 0x%016llxull, 0x%016llxull, "
                  "0x%016llxull},  // %s %s, %zu GT, "
                  "fast %zu, ref %zu, pattern %zu\n",
                  idx, static_cast<unsigned long long>(hp), static_cast<unsigned long long>(hf),
                  static_cast<unsigned long long>(hr), static_cast<unsigned long long>(hfc),
                  static_cast<unsigned long long>(hrc), static_cast<unsigned long long>(hpf), synth::scenario_name(fr.meta.scenario),
                  synth::lens_name(fr.meta.lens), fr.gt.size(), df.size(), dr.size(), dp.size());
      continue;
    }
    const Golden* g = nullptr;
    for (const auto& e : kGolden)
      if (e.index == idx) g = &e;
    CHECK_MSG(g != nullptr, "frame %d has no golden entry (run with --print)", idx);
    if (!g) continue;
    ++checked;
    if (hp != g->pixels) {
      CHECK_MSG(false, "frame %d: rendered pixels differ from x86-64 (renderer not portable); detector "
                       "results not comparable", idx);
      continue;
    }
    CHECK_MSG(hf == g->fast, "frame %d (%s): FAST backend detections differ from x86-64 (%zu detections)", idx,
              synth::scenario_name(fr.meta.scenario), df.size());
    CHECK_MSG(hr == g->ref, "frame %d (%s): REFERENCE backend detections differ from x86-64 (%zu detections)", idx,
              synth::scenario_name(fr.meta.scenario), dr.size());
    CHECK_MSG(hfc == g->fast_cov, "frame %d (%s): FAST backend corner covariances differ from x86-64", idx,
              synth::scenario_name(fr.meta.scenario));
    CHECK_MSG(hpf == g->pattern, "frame %d (%s): pattern_fit detections or covariances differ from x86-64 (%zu detections)",
              idx, synth::scenario_name(fr.meta.scenario), dp.size());
    CHECK_MSG(hrc == g->ref_cov, "frame %d (%s): REFERENCE backend corner covariances differ from x86-64", idx,
              synth::scenario_name(fr.meta.scenario));
  }
  if (!print)
    std::printf("xarch consistency: %d frames checked, %d skipped (no JPEG support), combined hash %016llx\n", checked,
                skipped, static_cast<unsigned long long>(all));
  TEST_MAIN_END();
}
