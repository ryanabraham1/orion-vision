#include <algorithm>
#include <cstdlib>
#include <cstring>

#include "fast/kernels.h"

namespace hyperion::detail {

namespace {

void tile_minmax_scalar(const uint8_t* src, ptrdiff_t stride, int ntiles, uint8_t* mn, uint8_t* mx) {
  for (int t = 0; t < ntiles; ++t) {
    uint8_t lo = 255, hi = 0;
    for (int dy = 0; dy < 4; ++dy) {
      const uint8_t* p = src + dy * stride + 4 * t;
      for (int dx = 0; dx < 4; ++dx) {
        lo = std::min(lo, p[dx]);
        hi = std::max(hi, p[dx]);
      }
    }
    mn[t] = lo;
    mx[t] = hi;
  }
}

void dilate3_scalar(const uint8_t* a, const uint8_t* b, const uint8_t* c, int n, uint8_t* out, bool is_max) {
  auto v = [&](int i) {
    return is_max ? std::max(a[i], std::max(b[i], c[i])) : std::min(a[i], std::min(b[i], c[i]));
  };
  for (int i = 0; i < n; ++i) {
    uint8_t r = v(i);
    if (i > 0) r = is_max ? std::max(r, v(i - 1)) : std::min(r, v(i - 1));
    if (i + 1 < n) r = is_max ? std::max(r, v(i + 1)) : std::min(r, v(i + 1));
    out[i] = r;
  }
}

void classify_scalar(const uint8_t* src, const uint8_t* thr, const uint8_t* valid, int n, uint64_t* wbits,
                     uint64_t* bbits) {
  const int words = (n + 63) / 64;
  for (int w = 0; w < words; ++w) {
    uint64_t wm = 0, bm = 0;
    const int x0 = w * 64, x1 = std::min(n, x0 + 64);
    for (int x = x0; x < x1; ++x) {
      if (!valid[x]) continue;
      const uint64_t bit = uint64_t{1} << (x - x0);
      if (src[x] > thr[x]) wm |= bit;
      else bm |= bit;
    }
    wbits[w] = wm;
    bbits[w] = bm;
  }
}

}  // namespace

const Kernels& scalar_kernels() {
  static const Kernels k{"scalar", tile_minmax_scalar, dilate3_scalar, classify_scalar};
  return k;
}

#ifndef HYPERION_HAVE_AVX2_KERNELS
const Kernels* avx2_kernels() { return nullptr; }
#endif
#ifndef HYPERION_HAVE_NEON_KERNELS
const Kernels* neon_kernels() { return nullptr; }
#endif

const Kernels& best_kernels() {
  // Evaluated on every call (only at configure time) so tests can switch via the environment.
#ifdef HYPERION_DETECTOR_FORCE_SCALAR
  return scalar_kernels();
#else
  const char* env = std::getenv("HYPERION_DETECTOR_SIMD");
  if (env && std::strcmp(env, "scalar") == 0) return scalar_kernels();
  if (const Kernels* n = neon_kernels()) return *n;
  if (const Kernels* a = avx2_kernels()) return *a;
  return scalar_kernels();
#endif
}

const char* simd_name() { return best_kernels().name; }

}  // namespace hyperion::detail
