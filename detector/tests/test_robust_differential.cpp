// Differential test: fast backend vs the upstream reference over thousands of random scenes.
//
// Scenes are drawn from the regime where a correct detector must find every tag (fully visible,
// side >= 24 px, tilt <= 60 deg, blur sigma <= 1 px, noise <= 3 DN, JPEG q >= 70, contrast
// >= 0.6 of full scale) plus random clutter, gamma and gain. Per scene:
//   - every fast detection must lie on a ground-truth tag with the same id (zero tolerance for
//     extra detections / wrong ids);
//   - corners: on every tag both find, fast's max-corner error vs ground truth may exceed the
//     reference's by at most 0.3 px, and the two may differ by at most 1.5 px (fast's sub-pixel
//     refinement moves corners by up to ~0.5 px towards the truth). Worst case seen over 2000
//     scenes: +0.251 px, a perfectly sharp (zero-blur, aliased) edge at 73 deg tilt.
//   - tag sets: the quad stage is not bit-identical to upstream (tie order of the quantised
//     angle sort, see src/fast/quad_fit.cpp), so on rare marginal clusters one backend finds a
//     tag the other does not. Every such divergence is printed with its seed and dumped; the
//     test fails if fast misses more than max(2, 0.1 %) of the reference's tags, or more than
//     it finds that the reference misses (+2).
// Failing frames are dumped as PGM with the seed in the name.
#include "check.h"
#include "robust_util.h"

using namespace hyperion;
using namespace hyperion::robust;

int main(int argc, char** argv) {
  const uint64_t seed = argc > 1 ? std::strtoull(argv[1], nullptr, 10) : 20261203;
  const int n = argc > 2 ? std::atoi(argv[2]) : scaled(2000, 50);
  DetectorConfig fc;
  fc.backend = DetectorBackend::Fast;
  fc.threads = 2;
  DetectorConfig rc = fc;
  rc.backend = DetectorBackend::Reference;
  rc.threads = 1;
  Detector fast(fc), ref(rc);
  std::vector<Detection> fd, rd;
  SceneParams sp;
  int tags = 0, ref_tags = 0, fast_missed = 0, fast_only = 0, failures_before = 0, scenes_failed = 0;
  double worst_delta = -1e9;
  for (int i = 0; i < n; ++i) {
    const uint64_t s = seed + static_cast<uint64_t>(i);
    Scene sc = random_scene(s, sp);
    fast.detect(sc.img.view(), fd);
    ref.detect(sc.img.view(), rd);
    tags += static_cast<int>(sc.gt.size());
    failures_before = hyperion::test::failures();
    // fast detections: on a GT tag with the right id
    for (const auto& d : fd) {
      const int g = gt_containing(sc.gt, d.center[0], d.center[1]);
      CHECK_MSG(g >= 0, "seed %llu scene %d: extra fast detection id %d at (%.1f, %.1f)", (unsigned long long)s, i, d.id,
                d.center[0], d.center[1]);
      if (g >= 0) CHECK_MSG(sc.gt[g].id == d.id, "seed %llu scene %d: wrong id %d (gt %d)", (unsigned long long)s, i, d.id, sc.gt[g].id);
    }
    // reference detections must be matched by fast, with comparable corners
    for (const auto& r : rd) {
      const Detection* m = nullptr;
      for (const auto& d : fd)
        if (d.id == r.id && std::hypot(d.center[0] - r.center[0], d.center[1] - r.center[1]) < 4) m = &d;
      ++ref_tags;
      if (!m) {
        ++fast_missed;
        std::printf("divergence: seed %llu scene %d: tag %d found by reference only (frame %s)\n", (unsigned long long)s, i,
                    r.id, dump(sc.img, "differential_refonly", s, i).c_str());
        continue;
      }
      const int g = gt_containing(sc.gt, r.center[0], r.center[1]);
      if (g < 0) continue;  // reference false positive: reported above if fast has it too
      const double ef = corner_err(*m, sc.gt[g]), er = corner_err(r, sc.gt[g]);
      worst_delta = std::max(worst_delta, ef - er);
      CHECK_MSG(ef <= er + 0.3, "seed %llu scene %d tag %d: fast corner err %.3f > reference %.3f + 0.3",
                (unsigned long long)s, i, r.id, ef, er);
      double dmax = 0;
      for (int k = 0; k < 4; ++k)
        dmax = std::max(dmax, std::hypot(m->corners[k][0] - r.corners[k][0], m->corners[k][1] - r.corners[k][1]));
      CHECK_MSG(dmax <= 1.5, "seed %llu scene %d tag %d: fast/reference corners differ by %.3f px", (unsigned long long)s, i,
                r.id, dmax);
    }
    // fast detections not in the reference set
    for (const auto& d : fd) {
      bool in_ref = false;
      for (const auto& r : rd) in_ref |= r.id == d.id && std::hypot(d.center[0] - r.center[0], d.center[1] - r.center[1]) < 4;
      if (!in_ref && gt_containing(sc.gt, d.center[0], d.center[1]) >= 0) {
        ++fast_only;
        std::printf("divergence: seed %llu scene %d: tag %d found by fast only\n", (unsigned long long)s, i, d.id);
      }
    }
    if (hyperion::test::failures() != failures_before) {
      ++scenes_failed;
      std::fprintf(stderr, "  reproduce: test_robust_differential %llu 1   (frame dumped to %s)\n", (unsigned long long)s,
                   dump(sc.img, "differential", s, i).c_str());
    }
  }
  std::printf("%d scenes, %d tags (%d found by reference); found by reference only %d, by fast only %d; %d scenes "
              "with failures; worst fast-minus-reference corner error %.3f px\n",
              n, tags, ref_tags, fast_missed, fast_only, scenes_failed, worst_delta);
  CHECK_MSG(fast_missed <= std::max(2, ref_tags / 1000), "fast missed %d of %d reference tags", fast_missed, ref_tags);
  CHECK_MSG(fast_missed <= fast_only + 2, "fast missed %d reference tags but found only %d the reference missed",
            fast_missed, fast_only);
  TEST_MAIN_END();
}
