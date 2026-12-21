// Determinism over randomised, damaged and adversarial frames: results must be bit-identical
// across repeated runs, separate instances, thread counts 1..8 and scalar vs SIMD kernels, and
// independent of the order frames are processed in.
#include <cstdlib>

#include "check.h"
#include "robust_util.h"

using namespace orion;
using namespace orion::robust;

int main(int argc, char** argv) {
  const uint64_t seed = argc > 1 ? std::strtoull(argv[1], nullptr, 10) : 31337;
  const int n = argc > 2 ? std::atoi(argv[2]) : scaled(120, 12);
  std::vector<synth::Gray8> frames;
  std::mt19937_64 r(seed);
  for (int i = 0; i < n; ++i) {
    SceneParams sp;
    const int kind = i % 4;
    if (kind == 1) sp.width = 1600, sp.height = 1200, sp.max_tags = 12, sp.clutter = 60;
    if (kind == 2) sp.allow_partial = true, sp.max_noise = 12, sp.max_blur = 2.5;
    Scene sc = random_scene(seed + i, sp);
    if (kind == 3) {  // damage: hot pixels + heavy noise band
      for (int k = 0; k < 4000; ++k) sc.img.row(static_cast<int>(r() % sc.img.height))[r() % sc.img.width] = (r() & 1) ? 255 : 0;
      for (int y = sc.img.height / 3; y < sc.img.height / 2; ++y)
        for (int x = 0; x < sc.img.width; ++x) sc.img.row(y)[x] = static_cast<uint8_t>(sc.img.row(y)[x] ^ (r() & 0x1F));
    }
    frames.push_back(std::move(sc.img));
  }
  {  // one adversarial frame (random binary noise, 1600x1304)
    synth::Gray8 g(1600, 1304);
    for (int y = 0; y < g.height; ++y)
      for (int x = 0; x < g.width; ++x) g.row(y)[x] = (r() & 1) ? 255 : 0;
    frames.push_back(std::move(g));
  }

  for (bool pattern_fit : {false, true}) {
  DetectorConfig cfg;
  cfg.backend = DetectorBackend::Fast;
  cfg.pattern_fit = pattern_fit;
  std::vector<std::vector<Detection>> base(frames.size());
  size_t ndet = 0;
  {
    Detector d(cfg);
    for (size_t i = 0; i < frames.size(); ++i) d.detect(frames[i].view(), base[i]), ndet += base[i].size();
  }
  int mismatches = 0;
  auto verify = [&](Detector& d, const char* what, bool reverse) {
    std::vector<Detection> out;
    for (size_t k = 0; k < frames.size(); ++k) {
      const size_t i = reverse ? frames.size() - 1 - k : k;
      d.detect(frames[i].view(), out);
      if (!same_dets(out, base[i])) {
        ++mismatches;
        CHECK_MSG(false, "%s: frame %zu differs (%zu vs %zu detections); seed %llu", what, i, out.size(), base[i].size(),
                  (unsigned long long)seed);
        dump(frames[i], "determinism", seed, static_cast<int>(i));
      }
    }
  };
  for (int threads : {1, 2, 3, 4, 5, 8}) {
    cfg.threads = threads;
    Detector d(cfg);
    char what[64];
    std::snprintf(what, sizeof what, "threads=%d", threads);
    verify(d, what, false);
    verify(d, what, true);  // same instance, reverse order (state carried between frames)
  }
  setenv("ORION_DETECTOR_SIMD", "scalar", 1);
  for (int threads : {1, 4}) {
    cfg.threads = threads;
    Detector d(cfg);
    verify(d, threads == 1 ? "scalar t=1" : "scalar t=4", threads == 4);
  }
  unsetenv("ORION_DETECTOR_SIMD");
  std::printf("%zu frames, %zu detections: identical across runs, order, threads 1-8 and %s/scalar kernels\n",
              frames.size(), ndet, Detector::simd_backend());
  }
  TEST_MAIN_END();
}
