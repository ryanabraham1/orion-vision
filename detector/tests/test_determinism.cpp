// Results must be bit-identical across runs, thread counts (1..4) and scalar vs SIMD kernels.
#include <cstdlib>
#include <cstring>

#include "check.h"
#include "dataset.h"

using namespace orion;

static bool same(const std::vector<Detection>& a, const std::vector<Detection>& b) {
  if (a.size() != b.size()) return false;
  for (size_t i = 0; i < a.size(); ++i) {
    if (a[i].id != b[i].id || a[i].hamming != b[i].hamming || a[i].decision_margin != b[i].decision_margin) return false;
    if (std::memcmp(a[i].corners, b[i].corners, sizeof a[i].corners) != 0) return false;
    if (std::memcmp(a[i].homography, b[i].homography, sizeof a[i].homography) != 0) return false;
    if (std::memcmp(a[i].corner_cov, b[i].corner_cov, sizeof a[i].corner_cov) != 0) return false;
    if (a[i].corner_cov_fitted != b[i].corner_cov_fitted) return false;
  }
  return true;
}

int main() {
  std::vector<synth::Frame> frames(12);
  const char* scenes[] = {"typical", "clutter", "far", "empty"};
  for (int i = 0; i < 12; ++i) synth::generate_bench_frame(scenes[i % 4], 99, i, 1600, i % 3 == 0 ? 1304 : 1200, frames[i]);
  for (int i = 0; i < 4; ++i) {
    synth::Frame f;
    synth::generate_dataset_frame(5, 100 + i * 7, f);
    frames.push_back(std::move(f));
  }
  for (bool pattern_fit : {false, true}) {
  DetectorConfig cfg;
  cfg.backend = DetectorBackend::Fast;
  cfg.pattern_fit = pattern_fit;
  std::vector<std::vector<Detection>> base(frames.size());
  {
    Detector d(cfg);
    for (size_t i = 0; i < frames.size(); ++i) d.detect(frames[i].img.view(), base[i]);
    // repeated runs on the same instance
    std::vector<Detection> again;
    for (size_t i = 0; i < frames.size(); ++i) {
      d.detect(frames[i].img.view(), again);
      CHECK_MSG(same(again, base[i]), "rerun differs on frame %zu", i);
    }
  }
  for (int threads : {2, 3, 4, 7}) {
    cfg.threads = threads;
    Detector d(cfg);
    std::vector<Detection> out;
    for (size_t i = 0; i < frames.size(); ++i) {
      d.detect(frames[i].img.view(), out);
      CHECK_MSG(same(out, base[i]), "threads=%d differs on frame %zu (%zu vs %zu dets)", threads, i, out.size(), base[i].size());
    }
  }
  // Scalar kernels (selected at configure time from the environment).
  setenv("ORION_DETECTOR_SIMD", "scalar", 1);
  {
    cfg.threads = 2;
    Detector d(cfg);
    std::vector<Detection> out;
    for (size_t i = 0; i < frames.size(); ++i) {
      d.detect(frames[i].img.view(), out);
      CHECK_MSG(same(out, base[i]), "scalar kernels differ on frame %zu", i);
    }
  }
  unsetenv("ORION_DETECTOR_SIMD");
  size_t n = 0;
  for (auto& b : base) n += b.size();
  std::printf("pattern_fit=%d: %zu frames, %zu detections, identical across runs/threads/kernels\n", pattern_fit, frames.size(), n);
  }
  TEST_MAIN_END();
}
