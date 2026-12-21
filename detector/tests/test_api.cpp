// API-level behaviour common to all backends.
#include <cmath>
#include <cstring>

#include "check.h"
#include "scene_util.h"

using namespace orion;

namespace {
// Detection::corner_cov contract: finite, symmetric positive definite, 1-sigma within the clamp
// [0.02, 5] px on both axes; fitted bits only where the sub-pixel stage ran.
int check_cov(const std::vector<Detection>& v, bool may_fit) {
  int fitted = 0;
  for (const Detection& d : v)
    for (int k = 0; k < 4; ++k) {
      const double a = d.corner_cov[k][0], b = d.corner_cov[k][1], c = d.corner_cov[k][2];
      CHECK(std::isfinite(a) && std::isfinite(b) && std::isfinite(c));
      CHECK(a > 0 && c > 0 && a * c - b * b > 0);
      const double m = 0.5 * (a + c), r = std::sqrt(0.25 * (a - c) * (a - c) + b * b);
      CHECK_MSG(m - r >= 0.02 * 0.02 * 0.999 && m + r <= 25.0 * 1.001, "eig %g %g", m - r, m + r);
      fitted += (d.corner_cov_fitted >> k) & 1;
    }
  for (const Detection& d : v) CHECK(may_fit || d.corner_cov_fitted == 0);
  CHECK(v.empty() || v[0].corner_cov_fitted < 16);
  return fitted;
}
}  // namespace

int main() {
  // Toggle the experimental path in place. Exercise both a partial mask
  // word and a full one, and compare results after switching back.
  for (int width : {639, 640}) {
    auto s = test::make_scene(width, 480, {{5, 150, 150, 90}, {2, 450, 150, 90}});
    DetectorConfig cfg;
    cfg.backend = DetectorBackend::Fast;
    CHECK(!cfg.fast_quads);
    Detector det(cfg);
    std::vector<Detection> baseline, actual;
    det.detect(s.img.view(), baseline);
    CHECK(baseline.size() == 2);
    for (bool enabled : {true, false}) {
      cfg.fast_quads = enabled;
      det.set_config(cfg);
      CHECK(det.config().fast_quads == enabled);
      det.detect(s.img.view(), actual);
      CHECK(actual.size() == baseline.size());
      for (size_t i = 0; i < actual.size() && i < baseline.size(); ++i) {
        CHECK(actual[i].id == baseline[i].id);
        CHECK(std::memcmp(actual[i].corners, baseline[i].corners, sizeof actual[i].corners) == 0);
      }
    }
  }
  // Pattern fit: toggled in place, bit-identical default path afterwards, odd sizes, strides and ROIs.
  for (int width : {637, 640}) {
    const int height = width == 640 ? 480 : 478;
    auto s = test::make_scene(width, height, {{5, 150, 150, 90}, {2, 450, 150, 90}, {9, 300, 350, 14}}, 1.0);
    auto wide = test::make_scene(width, height, {{5, 150, 150, 90}, {2, 450, 150, 90}, {9, 300, 350, 14}}, 1.0, 1, 0.45f, 777);
    DetectorConfig cfg;
    cfg.backend = DetectorBackend::Fast;
    CHECK(!cfg.pattern_fit);
    Detector det(cfg);
    std::vector<Detection> baseline, on, out;
    det.detect(s.img.view(), baseline);
    cfg.pattern_fit = true;
    det.set_config(cfg);
    CHECK(det.detect(s.img.view(), on) == 3);
    CHECK(check_cov(on, true) > 0);
    for (const auto& d : on)
      for (const auto& g : s.gt)
        if (g.id == d.id)
          for (int k = 0; k < 4; ++k)
            CHECK(std::hypot(d.corners[k][0] - g.corners[k][0], d.corners[k][1] - g.corners[k][1]) < 0.35);
    const auto same = [](const std::vector<Detection>& a, const std::vector<Detection>& b) {
      bool ok = a.size() == b.size();
      for (size_t i = 0; ok && i < a.size(); ++i)
        ok = a[i].id == b[i].id && std::memcmp(a[i].corners, b[i].corners, sizeof a[i].corners) == 0 &&
             std::memcmp(a[i].corner_cov, b[i].corner_cov, sizeof a[i].corner_cov) == 0;
      return ok;
    };
    det.detect(wide.img.view(), out);
    CHECK(same(out, on));
    // A tag inside an unaligned ROI comes out as in the full frame, and no other tag does.
    const Roi r{81, 79, 231, 222};
    CHECK(det.detect(s.img.view(), &r, 1, out) == 1);
    for (const auto& d : on)
      if (d.id == 5) CHECK(same(out, {d}));
    // Tag touching the ROI border: still reported if it decodes, never a crash.
    const Roi cut{104, 100, 200, 200}, tiny{0, 0, 5, 5}, outside{-50, -50, width + 90, height + 90};
    det.detect(s.img.view(), &cut, 1, out);
    CHECK(det.detect(s.img.view(), &tiny, 1, out) == 0);
    det.detect(s.img.view(), &outside, 1, out);
    CHECK(same(out, on));
    // The margin limit counts a third.
    float lo = 1e9f;
    for (const auto& d : on) lo = std::min(lo, d.decision_margin);
    cfg.min_decision_margin = 3 * lo + 1;
    det.set_config(cfg);
    CHECK(det.detect(s.img.view(), out) == 2);
    cfg.min_decision_margin = 3 * lo - 1;
    det.set_config(cfg);
    CHECK(det.detect(s.img.view(), out) == 3);
    // Unsupported settings and off: the default path.
    cfg.min_decision_margin = 30.f;
    cfg.quad_decimate = 2.0f;
    std::vector<Detection> dec;
    det.set_config(cfg);
    det.detect(s.img.view(), out);
    cfg.pattern_fit = false;
    det.set_config(cfg);
    det.detect(s.img.view(), dec);
    CHECK(same(out, dec));
    cfg.quad_decimate = 1.0f;
    det.set_config(cfg);
    det.detect(s.img.view(), out);
    CHECK(same(out, baseline));
  }
  // Pattern fit on every tiny image size, any content: no out-of-bounds access (sanitizer builds).
  {
    DetectorConfig cfg;
    cfg.backend = DetectorBackend::Fast;
    cfg.pattern_fit = true;
    Detector det(cfg);
    std::vector<Detection> out;
    uint32_t seed = 1;
    for (int h = 1; h <= 26; ++h)
      for (int w = 1; w <= 70; ++w) {
        std::vector<uint8_t> px(static_cast<size_t>(w) * h);
        for (auto& p : px) p = static_cast<uint8_t>(((seed = seed * 1664525u + 1013904223u) >> 24) & (w & 1 ? 255 : 128));
        CHECK(det.detect(ImageU8{px.data(), w, h, w}, out) == 0);
      }
  }
  // Corner covariance on every backend / path.
  {
    auto s = test::make_scene(640, 480, {{5, 150, 150, 90}, {2, 450, 150, 90}, {9, 300, 350, 60}});
    std::vector<Detection> full, roi;
    for (auto be : {DetectorBackend::Reference, DetectorBackend::Fast})
      for (bool sub : {true, false})
        for (bool refine : {true, false}) {
          DetectorConfig cfg;
          cfg.backend = be;
          cfg.subpixel_refine = sub;
          cfg.refine_edges = refine;
          Detector det(cfg);
          det.detect(s.img.view(), full);
          CHECK(full.size() == 3);
          const bool fast_sub = be == DetectorBackend::Fast && sub;
          const int nf = check_cov(full, fast_sub);
          std::printf("corner cov: backend %s subpixel %d refine %d: %d of %zu corners fitted\n", det.backend_name(),
                      sub, refine, nf, 4 * full.size());
          if (fast_sub && refine) CHECK(nf > 0);
          // ROI path: a tag deep inside its window has the full-frame covariance.
          Roi r{40, 40, 260, 260};
          det.detect(s.img.view(), &r, 1, roi);
          check_cov(roi, fast_sub);
          if (be == DetectorBackend::Fast) {
            CHECK(roi.size() == 1);
            for (const Detection& d : roi)
              for (const Detection& f : full)
                if (f.id == d.id) {
                  CHECK(std::memcmp(d.corner_cov, f.corner_cov, sizeof d.corner_cov) == 0);
                  CHECK(d.corner_cov_fitted == f.corner_cov_fitted);
                }
          }
        }
  }
  for (auto be : {DetectorBackend::Reference, DetectorBackend::Fast}) {
    DetectorConfig cfg;
    cfg.backend = be;
    Detector det(cfg);
    std::printf("backend=%s simd=%s\n", det.backend_name(), Detector::simd_backend());
    std::vector<Detection> out;
    // Degenerate inputs never crash and return nothing.
    std::vector<uint8_t> buf(4096 + 64, 0);
    CHECK(det.detect(ImageU8{nullptr, 100, 100, 100}, out) == 0);
    CHECK(det.detect(ImageU8{buf.data(), 1, 1, 1}, out) == 0);
    CHECK(det.detect(ImageU8{buf.data(), 17, 9, 17}, out) == 0);
    CHECK(det.detect(ImageU8{buf.data(), 64, 64, 64}, out) == 0);
    CHECK(det.detect(ImageU8{buf.data(), 0, 0, 0}, out) == 0);

    // Sorting by id then margin, allowed_ids filtering, and min margin.
    auto s = test::make_scene(640, 480, {{5, 150, 150, 90}, {2, 450, 150, 90}, {9, 300, 350, 90}});
    CHECK(det.detect(s.img.view(), out) == 3);
    CHECK(out.size() == 3 && out[0].id == 2 && out[1].id == 5 && out[2].id == 9);
    cfg.allowed_ids = {5, 9};
    det.set_config(cfg);
    CHECK(det.detect(s.img.view(), out) == 2);
    cfg.allowed_ids.clear();
    cfg.min_decision_margin = 1e6f;
    det.set_config(cfg);
    CHECK(det.detect(s.img.view(), out) == 0);
    cfg.min_decision_margin = 30.f;
    det.set_config(cfg);
    // Homography maps tag (-1,1) to corner 0 etc. and (0,0) to the centre.
    CHECK(det.detect(s.img.view(), out) == 3);
    for (const auto& d : out) {
      const double* H = d.homography;
      auto proj = [&](double x, double y, double& u, double& v) {
        const double w = H[6] * x + H[7] * y + H[8];
        u = (H[0] * x + H[1] * y + H[2]) / w;
        v = (H[3] * x + H[4] * y + H[5]) / w;
      };
      double u, v;
      proj(0, 0, u, v);
      CHECK_NEAR(u, d.center[0], 1e-6);
      CHECK_NEAR(v, d.center[1], 1e-6);
      proj(-1, 1, u, v);
      CHECK_NEAR(u, d.corners[0][0], 1e-6);
      CHECK_NEAR(v, d.corners[0][1], 1e-6);
      proj(1, -1, u, v);
      CHECK_NEAR(u, d.corners[2][0], 1e-6);
      CHECK_NEAR(v, d.corners[2][1], 1e-6);
    }
    // Stride larger than width gives identical results.
    auto s2 = test::make_scene(640, 480, {{5, 150, 150, 90}, {2, 450, 150, 90}, {9, 300, 350, 90}}, 0, 1, 0.45f, 777);
    std::vector<Detection> out2;
    CHECK(det.detect(s2.img.view(), out2) == 3);
    for (size_t i = 0; i < out.size() && i < out2.size(); ++i)
      CHECK(std::memcmp(out[i].corners, out2[i].corners, sizeof(out[i].corners)) == 0);

    // ROI: tags inside ROIs found, others not.
    Roi r{100, 100, 220, 220};
    CHECK(det.detect(s.img.view(), &r, 1, out) == 1 && out.size() == 1 && out[0].id == 5);
    Roi rs[2] = {{100, 100, 220, 220}, {380, 80, 520, 220}};
    CHECK(det.detect(s.img.view(), rs, 2, out) == 2);
  }
  TEST_MAIN_END();
}
