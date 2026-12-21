// DetectorConfig::pattern_fit on steeply tilted tags behind a lens that bends their sides, some of them
// slightly blurred. Frames of the accuracy dataset (tools/synth/dataset.h) where a corner was 2 to 12 px
// off when tag boundaries were looked for only where a flat lens would put them.
#include <algorithm>
#include <cmath>
#include <vector>

#include "check.h"
#include "dataset.h"
#include "orion/detector.h"

using namespace orion;

int main() {
  const struct {
    uint64_t seed;
    int frame, id;
  } cases[] = {{1, 211, 461},  {1, 1097, 316}, {1, 1137, 391},      {1, 1212, 537},     {1, 1223, 326},
               {1, 1581, 394}, {1, 1927, 325}, {20261220, 344, 494}, {20261220, 421, 287}, {20261220, 651, 51}};
  DetectorConfig cfg;
  cfg.backend = DetectorBackend::Fast;
  cfg.pattern_fit = true;
  cfg.min_white_black_diff = 25;  // the daemon's default
  Detector det(cfg);
  for (const auto& c : cases) {
    synth::Frame f;
    synth::generate_dataset_frame(c.seed, c.frame, f);
    std::vector<Detection> out;
    det.detect(f.img.view(), out);
    const auto gt = std::find_if(f.gt.begin(), f.gt.end(), [&](const synth::TagGT& g) { return g.id == c.id; });
    const auto d = std::find_if(out.begin(), out.end(), [&](const Detection& x) { return x.id == c.id; });
    CHECK_MSG(gt != f.gt.end() && d != out.end(), "seed %d frame %d: tag %d not found", int(c.seed), c.frame, c.id);
    if (gt == f.gt.end() || d == out.end()) continue;
    double worst = 0;
    for (int k = 0; k < 4; ++k)
      worst = std::max(worst, std::hypot(d->corners[k][0] - gt->corners[k][0], d->corners[k][1] - gt->corners[k][1]));
    std::printf("seed %d frame %d tag %d (%.0f deg, %.0f px): worst corner %.2f px\n", int(c.seed), c.frame, c.id,
                gt->tilt_deg, gt->side_px, worst);
    CHECK_MSG(worst < 1.2, "seed %d frame %d tag %d: corner %.2f px off", int(c.seed), c.frame, c.id, worst);
  }
  TEST_MAIN_END();
}
