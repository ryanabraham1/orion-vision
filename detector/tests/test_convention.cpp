// Pixel-coordinate convention: detector output must follow OpenCV (centre of the top-left pixel
// is (0,0)). Measured against supersampled ground truth on clean, sharp, noise-free tags at many
// sub-pixel offsets and rotations, so any constant half-pixel bias shows up directly.
#include <cstdio>
#include <cstring>

#include "check.h"
#include "scene_util.h"

using namespace hyperion;

static void measure(DetectorBackend backend, float decimate, bool refine, double& bx, double& by, double& rms, int& n) {
  DetectorConfig cfg;
  cfg.backend = backend;
  cfg.quad_decimate = decimate;
  cfg.refine_edges = refine;
  Detector det(cfg);
  std::vector<double> ex, ey;
  std::mt19937_64 rng(7);
  std::uniform_real_distribution<double> U(0, 1);
  n = 0;
  int total = 0;
  for (int i = 0; i < 24; ++i) {
    std::vector<test::TagPlacement> tags;
    for (int k = 0; k < 4; ++k) {
      test::TagPlacement p;
      p.id = (i * 4 + k) % 587;
      p.u = 100 + 160 * k + U(rng);
      p.v = 120 + 200 * (k % 2) + U(rng);
      p.side_px = 60 + 40 * U(rng);
      p.roll = 360 * U(rng);
      p.tilt = 20 * U(rng);
      p.tilt_axis = 360 * U(rng);
      tags.push_back(p);
    }
    auto s = test::make_scene(720, 480, tags);
    std::vector<Detection> out;
    det.detect(s.img.view(), out);
    int m, w;
    test::match(out, s.gt, ex, ey, m, w);
    n += m;
    total += static_cast<int>(s.gt.size());
    CHECK(w == 0);
  }
  bx = by = rms = 0;
  for (size_t i = 0; i < ex.size(); ++i) bx += ex[i], by += ey[i], rms += ex[i] * ex[i] + ey[i] * ey[i];
  if (!ex.empty()) bx /= ex.size(), by /= ex.size(), rms = std::sqrt(rms / ex.size());
  CHECK_MSG(n == total, "detected %d of %d", n, total);
}

int main() {
  struct Case { DetectorBackend b; float dec; bool refine; double tol; const char* name; };
  const Case cases[] = {
      {DetectorBackend::Reference, 1.0f, true, 0.03, "reference dec1 refine"},
      {DetectorBackend::Reference, 1.0f, false, 0.10, "reference dec1 norefine"},
      {DetectorBackend::Reference, 2.0f, true, 0.05, "reference dec2 refine"},
      {DetectorBackend::Fast, 1.0f, true, 0.03, "fast dec1 refine"},
      {DetectorBackend::Fast, 2.0f, true, 0.05, "fast dec2 refine"},
  };
  for (const auto& c : cases) {
    double bx, by, rms;
    int n;
    measure(c.b, c.dec, c.refine, bx, by, rms, n);
    std::printf("%-26s n=%3d bias=(%+.4f, %+.4f) px  rms=%.4f px\n", c.name, n, bx, by, rms);
    CHECK_MSG(std::fabs(bx) < c.tol && std::fabs(by) < c.tol, "%s: bias (%.4f, %.4f) exceeds %.3f", c.name, bx, by, c.tol);
  }
  TEST_MAIN_END();
}
