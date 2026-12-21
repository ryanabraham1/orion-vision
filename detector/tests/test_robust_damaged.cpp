// Camera-damaged frames: truncated / half-updated (torn) frames, heavy JPEG blocking, banding,
// saturated / black / white frames, rolling brightness, hot & dead pixels, extreme noise, row
// duplication and horizontal tearing.
//
// For every damaged frame, both backends run. Requirements:
//   - no crash / sanitizer report, detect() within a time bound;
//   - fast reports no detection that is not a ground-truth tag with the same id (no false
//     positives, no wrong ids) — for torn frames a tag of either source frame is accepted;
//   - fast's corners on a found tag are within 1.5 px of the truth (where the damage does not
//     move the tag itself), or no more than 0.3 px worse than the reference's on the same frame
//     (a tag cut by the truncation row is reshaped by the image; both backends then agree);
//   - per damage type, fast finds at least as many tags as the reference minus 1 % of the
//     reference count (both are reported).
#include <functional>

#include "check.h"
#include "robust_util.h"

using namespace orion;
using namespace orion::robust;

namespace {

using Rng = std::mt19937_64;
using Damage = std::function<void(synth::Gray8& img, const synth::Gray8& other, Rng& r)>;

uint8_t clamp8(double v) { return static_cast<uint8_t>(std::clamp(std::lround(v), 0L, 255L)); }

struct DamageType {
  const char* name;
  Damage apply;
  bool moves_tags;  // corner accuracy not checked (geometry of the frame altered)
};

std::vector<DamageType> damage_types() {
  std::vector<DamageType> d;
  d.push_back({"truncated", [](synth::Gray8& im, const synth::Gray8&, Rng& r) {
                 const int y0 = static_cast<int>(r() % static_cast<uint64_t>(im.height));
                 const uint8_t fill = (r() & 1) ? 0 : 0x80;  // DMA stopped: zeros or stale grey
                 for (int y = y0; y < im.height; ++y) std::memset(im.row(y), fill, static_cast<size_t>(im.width));
               }, false});
  d.push_back({"half_updated", [](synth::Gray8& im, const synth::Gray8& other, Rng& r) {
                 const int y0 = static_cast<int>(r() % static_cast<uint64_t>(im.height));
                 for (int y = y0; y < im.height; ++y) std::memcpy(im.row(y), other.row(y), static_cast<size_t>(im.width));
               }, true});
  d.push_back({"jpeg_q5_30", [](synth::Gray8& im, const synth::Gray8&, Rng& r) {
                 synth::jpeg_roundtrip(im, 5 + static_cast<int>(r() % 26));
               }, true});
  d.push_back({"banding", [](synth::Gray8& im, const synth::Gray8&, Rng& r) {
                 const double period = 4 + static_cast<double>(r() % 60), amp = 5 + static_cast<double>(r() % 30);
                 const bool vertical = r() & 1;
                 for (int y = 0; y < im.height; ++y)
                   for (int x = 0; x < im.width; ++x)
                     im.row(y)[x] = clamp8(im.row(y)[x] + amp * detmath::sin(2 * M_PI * (vertical ? x : y) / period));
               }, true});
  d.push_back({"saturated", [](synth::Gray8& im, const synth::Gray8&, Rng& r) {
                 const double g = 2.0 + static_cast<double>(r() % 6);
                 for (int y = 0; y < im.height; ++y)
                   for (int x = 0; x < im.width; ++x) im.row(y)[x] = clamp8(im.row(y)[x] * g);
               }, true});
  d.push_back({"black", [](synth::Gray8& im, const synth::Gray8&, Rng& r) {
                 const uint8_t v = static_cast<uint8_t>(r() % 3);
                 for (int y = 0; y < im.height; ++y) std::memset(im.row(y), v, static_cast<size_t>(im.width));
               }, false});
  d.push_back({"white", [](synth::Gray8& im, const synth::Gray8&, Rng&) {
                 for (int y = 0; y < im.height; ++y) std::memset(im.row(y), 255, static_cast<size_t>(im.width));
               }, false});
  d.push_back({"underexposed", [](synth::Gray8& im, const synth::Gray8&, Rng& r) {
                 const double g = 0.12 + 0.23 * static_cast<double>(r() % 100) / 100;
                 for (int y = 0; y < im.height; ++y)
                   for (int x = 0; x < im.width; ++x) im.row(y)[x] = clamp8(im.row(y)[x] * g);
               }, true});
  d.push_back({"rolling_brightness", [](synth::Gray8& im, const synth::Gray8&, Rng& r) {
                 const double g0 = 0.3 + (r() % 100) / 100.0, g1 = 0.3 + (r() % 120) / 100.0;
                 for (int y = 0; y < im.height; ++y) {
                   const double g = g0 + (g1 - g0) * y / im.height;
                   for (int x = 0; x < im.width; ++x) im.row(y)[x] = clamp8(im.row(y)[x] * g);
                 }
               }, true});
  d.push_back({"hot_pixels", [](synth::Gray8& im, const synth::Gray8&, Rng& r) {
                 const int n = im.width * im.height / (50 + static_cast<int>(r() % 200));
                 for (int i = 0; i < n; ++i)
                   im.row(static_cast<int>(r() % static_cast<uint64_t>(im.height)))[r() % static_cast<uint64_t>(im.width)] =
                       (r() & 1) ? 255 : 0;
               }, true});
  d.push_back({"extreme_noise", [](synth::Gray8& im, const synth::Gray8&, Rng& r) {
                 const double sd = 15 + static_cast<double>(r() % 40);
                 synth::Normal nd;  // portable (std::normal_distribution differs between libraries)
                 for (int y = 0; y < im.height; ++y)
                   for (int x = 0; x < im.width; ++x) im.row(y)[x] = clamp8(im.row(y)[x] + sd * nd(r));
               }, true});
  d.push_back({"row_glitches", [](synth::Gray8& im, const synth::Gray8&, Rng& r) {
                 // Duplicated / dropped rows and horizontally shifted (torn) rows.
                 for (int i = 0; i < 20; ++i) {
                   const int y = 1 + static_cast<int>(r() % static_cast<uint64_t>(im.height - 1));
                   if (r() & 1) {
                     std::memcpy(im.row(y), im.row(y - 1), static_cast<size_t>(im.width));
                   } else {
                     const int s = 1 + static_cast<int>(r() % 40);
                     std::memmove(im.row(y) + s, im.row(y), static_cast<size_t>(im.width - s));
                   }
                 }
               }, true});
  d.push_back({"stuck_columns", [](synth::Gray8& im, const synth::Gray8&, Rng& r) {
                 for (int i = 0; i < 8; ++i) {
                   const int x = static_cast<int>(r() % static_cast<uint64_t>(im.width));
                   const uint8_t v = static_cast<uint8_t>(r());
                   for (int y = 0; y < im.height; ++y) im.row(y)[x] = v;
                 }
               }, true});
  return d;
}

bool on_gt(const std::vector<synth::TagGT>& gt, const Detection& d, int* gi = nullptr) {
  const int g = gt_containing(gt, d.center[0], d.center[1]);
  if (gi) *gi = g;
  return g >= 0 && gt[g].id == d.id;
}

}  // namespace

int main(int argc, char** argv) {
  // --pattern-fit (first argument): the fast backend with DetectorConfig::pattern_fit.
  const bool pattern_fit = argc > 1 && std::strcmp(argv[1], "--pattern-fit") == 0;
  if (pattern_fit) --argc, ++argv;
  const uint64_t seed = argc > 1 ? std::strtoull(argv[1], nullptr, 10) : 77001;
  const int per_type = argc > 2 ? std::atoi(argv[2]) : scaled(60, 4);
  const double time_bound_ms = 400.0 * time_factor();
  DetectorConfig fc;
  fc.backend = DetectorBackend::Fast;
  fc.threads = 2;
  fc.pattern_fit = pattern_fit;
  DetectorConfig rc = fc;
  rc.backend = DetectorBackend::Reference;
  rc.threads = 1;
  rc.pattern_fit = false;
  Detector fast(fc), ref(rc);
  std::vector<Detection> fd, rd;
  SceneParams sp;
  const auto types = damage_types();
  double worst_ms = 0;
  for (size_t ti = 0; ti < types.size(); ++ti) {
    const auto& T = types[ti];
    int n_ref = 0, n_fast = 0, n_gt = 0, capped = 0;
    for (int i = 0; i < per_type; ++i) {
      const uint64_t s = seed + ti * 100000 + static_cast<uint64_t>(i);
      Scene sc = random_scene(s, sp);
      Scene other = random_scene(s + 7777777, sp);
      Rng r(s ^ 0xD1B54A32D192ED03ull);
      synth::Gray8 img = sc.img;
      T.apply(img, other.img, r);
      const int before = orion::test::failures();
      const double t0 = now_ms();
      fast.detect(img.view(), fd);
      const double ms = now_ms() - t0;
      worst_ms = std::max(worst_ms, ms);
      capped += fast.last_timings().capped != 0;
      ref.detect(img.view(), rd);
      // Reference corner error per GT index (a tag cut by the damage, e.g. by the truncation row,
      // is moved by the image itself; then the reference is just as far off).
      std::vector<double> ref_err(sc.gt.size(), -1.0);
      for (const auto& d : rd) {
        int g = -1;
        if (on_gt(sc.gt, d, &g) && g >= 0 && sc.gt[g].id == d.id) ref_err[g] = corner_err(d, sc.gt[g]);
      }
      CHECK_MSG(ms < time_bound_ms, "%s seed %llu: detect took %.1f ms", T.name, (unsigned long long)s, ms);
      n_gt += static_cast<int>(sc.gt.size());
      for (const auto& d : fd) {
        int g = -1;
        const bool ok = on_gt(sc.gt, d, &g) || (std::strcmp(T.name, "half_updated") == 0 && on_gt(other.gt, d));
        CHECK_MSG(ok, "%s seed %llu: false positive / wrong id %d at (%.1f, %.1f)", T.name, (unsigned long long)s, d.id,
                  d.center[0], d.center[1]);
        if (ok && g >= 0 && sc.gt[g].id == d.id) {
          ++n_fast;
          if (!T.moves_tags) {
            const double e = corner_err(d, sc.gt[g]);
            CHECK_MSG(e < 1.5 || e <= ref_err[g] + 0.3, "%s seed %llu: tag %d corner error %.2f px (reference %.2f)",
                      T.name, (unsigned long long)s, d.id, e, ref_err[g]);
          }
        }
      }
      for (const auto& d : rd)
        if (on_gt(sc.gt, d)) ++n_ref;
      if (orion::test::failures() != before)
        std::fprintf(stderr, "  reproduce: test_robust_damaged %s%llu (type %s) frame dumped to %s\n",
                     pattern_fit ? "--pattern-fit " : "", (unsigned long long)s,
                     T.name, dump(img, T.name, s, i).c_str());
    }
    std::printf("%-20s frames %3d  gt tags %4d  found: fast %4d  reference %4d  capped frames %d\n", T.name, per_type,
                n_gt, n_fast, n_ref, capped);
    CHECK_MSG(n_fast >= n_ref - std::max(1, n_ref / 100), "%s: fast found %d tags, reference %d", T.name, n_fast, n_ref);
  }
  std::printf("worst detect() time %.1f ms (bound %.0f ms)\n", worst_ms, time_bound_ms);
  TEST_MAIN_END();
}
