// DetectorConfig::pattern_fit on tags smeared by camera motion (tools/synth/sequence.h): found, never
// misread, and with corners that do not degrade as neighbouring cells run into each other.
#include <cmath>
#include <map>
#include <vector>

#include "check.h"
#include "orion/detector.h"
#include "sequence.h"

using namespace orion;

namespace {

struct Tally {
  int tags = 0, found = 0;
  double sum_sq = 0;
  std::vector<double> m2;  // squared Mahalanobis corner errors
};

double side_of(const synth::TagGT& g) {
  double lo = 1e9, hi = -1e9;
  for (const auto& c : g.corners) lo = std::min(lo, c[0]), hi = std::max(hi, c[0]);
  return hi - lo;
}

}  // namespace

int main() {
  DetectorConfig cfg;
  cfg.pattern_fit = true;
  cfg.threads = 2;
  Detector det(cfg);
  Tally bin[2];  // smear of 0.7 .. 1.1 and 1.1 .. 1.5 cells
  int wrong = 0;
  for (uint64_t seed = 1; seed <= 4; ++seed) {
    synth::SequenceSpec spec;
    spec.motion = "mixed";
    spec.seed = 4200 + seed;
    spec.width = 1280, spec.height = 800;
    spec.frames = 24;
    const synth::SequenceRenderer seq(spec);
    std::vector<synth::TagGT> gt, next;
    std::vector<Detection> out;
    synth::Gray8 img;
    seq.render(0, img, &gt);
    for (int i = 0; i + 1 < spec.frames; ++i) {
      synth::Gray8 following;
      seq.render(i + 1, following, &next);
      std::map<int, const synth::TagGT*> now, then;
      for (const auto& g : gt) now[g.id] = &g;
      for (const auto& g : next) then[g.id] = &g;
      det.detect(img.view(), out);
      std::map<int, const Detection*> got;
      for (const auto& d : out) {
        const auto it = now.find(d.id);
        const bool ok = it != now.end() && std::hypot(d.corners[0][0] - it->second->corners[0][0],
                                                      d.corners[0][1] - it->second->corners[0][1]) < 6;
        wrong += !ok;
        if (ok) got[d.id] = &d;
      }
      for (const auto& [id, g] : now) {
        if (!g->fully_visible || g->occluded || g->side_px < 20 || g->tilt_deg > 60 || !then.count(id)) continue;
        const double motion = std::abs(then[id]->corners[0][0] - g->corners[0][0]) * spec.fps * spec.exposure_s;
        const double cells = motion / (side_of(*g) / 8);
        if (cells < .7 || cells > 1.5) continue;
        Tally& t = bin[cells > 1.1];
        ++t.tags;
        const auto d = got.find(id);
        if (d == got.end()) continue;
        ++t.found;
        for (int k = 0; k < 4; ++k) {
          const double dx = d->second->corners[k][0] - g->corners[k][0], dy = d->second->corners[k][1] - g->corners[k][1];
          const double* c = d->second->corner_cov[k];
          t.sum_sq += dx * dx + dy * dy;
          t.m2.push_back((c[2] * dx * dx - 2 * c[1] * dx * dy + c[0] * dy * dy) / (c[0] * c[2] - c[1] * c[1]));
        }
      }
      std::swap(gt, next);
      std::swap(img, following);
    }
  }
  CHECK_MSG(wrong == 0, "%d detections that are not a tag of the scene", wrong);
  for (int b = 0; b < 2; ++b) {
    const Tally& t = bin[b];
    double m2 = 0;
    for (double v : t.m2) m2 += std::min(v, 100.);
    m2 /= std::max<size_t>(1, t.m2.size());
    const double rms = std::sqrt(t.sum_sq / std::max(1, 4 * t.found));
    std::printf("smear %s cells: %d of %d found, corner rms %.3f px, mean m2 %.2f\n", b ? "1.1-1.5" : "0.7-1.1", t.found, t.tags, rms, m2);
    CHECK(t.tags >= 30);
    CHECK(t.found >= t.tags * (b ? .6 : .9));
    CHECK(rms < .3);
    CHECK(m2 < 4);
  }
  TEST_MAIN_END();
}
