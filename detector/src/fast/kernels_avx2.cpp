// AVX2 kernels (x86-64 host). Compiled with -mavx2 in this TU only; selected at runtime if the CPU
// supports AVX2. Bit-exact with kernels_scalar.cpp (tests/test_kernels.cpp).
#include <immintrin.h>

#include <algorithm>

#include "fast/kernels.h"

namespace hyperion::detail {

namespace {

void tile_minmax_avx2(const uint8_t* src, ptrdiff_t stride, int ntiles, uint8_t* mn, uint8_t* mx) {
  const __m256i gather = _mm256_setr_epi8(0, 4, 8, 12, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1,  //
                                          0, 4, 8, 12, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1, -1);
  int t = 0;
  for (; t + 8 <= ntiles; t += 8) {
    const uint8_t* p = src + 4 * t;
    const __m256i r0 = _mm256_loadu_si256(reinterpret_cast<const __m256i*>(p));
    const __m256i r1 = _mm256_loadu_si256(reinterpret_cast<const __m256i*>(p + stride));
    const __m256i r2 = _mm256_loadu_si256(reinterpret_cast<const __m256i*>(p + 2 * stride));
    const __m256i r3 = _mm256_loadu_si256(reinterpret_cast<const __m256i*>(p + 3 * stride));
    __m256i lo = _mm256_min_epu8(_mm256_min_epu8(r0, r1), _mm256_min_epu8(r2, r3));
    __m256i hi = _mm256_max_epu8(_mm256_max_epu8(r0, r1), _mm256_max_epu8(r2, r3));
    lo = _mm256_min_epu8(lo, _mm256_srli_epi32(lo, 8));
    lo = _mm256_min_epu8(lo, _mm256_srli_epi32(lo, 16));
    hi = _mm256_max_epu8(hi, _mm256_srli_epi32(hi, 8));
    hi = _mm256_max_epu8(hi, _mm256_srli_epi32(hi, 16));
    lo = _mm256_shuffle_epi8(lo, gather);
    hi = _mm256_shuffle_epi8(hi, gather);
    const uint32_t l0 = static_cast<uint32_t>(_mm256_extract_epi32(lo, 0)), l1 = static_cast<uint32_t>(_mm256_extract_epi32(lo, 4));
    const uint32_t h0 = static_cast<uint32_t>(_mm256_extract_epi32(hi, 0)), h1 = static_cast<uint32_t>(_mm256_extract_epi32(hi, 4));
    __builtin_memcpy(mn + t, &l0, 4);
    __builtin_memcpy(mn + t + 4, &l1, 4);
    __builtin_memcpy(mx + t, &h0, 4);
    __builtin_memcpy(mx + t + 4, &h1, 4);
  }
  if (t < ntiles) scalar_kernels().tile_minmax(src + 4 * t, stride, ntiles - t, mn + t, mx + t);
}

template <bool kMax>
inline __m256i op(__m256i a, __m256i b) {
  return kMax ? _mm256_max_epu8(a, b) : _mm256_min_epu8(a, b);
}

template <bool kMax>
void dilate3_t(const uint8_t* a, const uint8_t* b, const uint8_t* c, int n, uint8_t* out) {
  auto sv = [&](int i) {
    return kMax ? std::max(a[i], std::max(b[i], c[i])) : std::min(a[i], std::min(b[i], c[i]));
  };
  auto sc = [&](int i) {
    uint8_t r = sv(i);
    if (i > 0) r = kMax ? std::max(r, sv(i - 1)) : std::min(r, sv(i - 1));
    if (i + 1 < n) r = kMax ? std::max(r, sv(i + 1)) : std::min(r, sv(i + 1));
    out[i] = r;
  };
  if (n < 34) {
    for (int i = 0; i < n; ++i) sc(i);
    return;
  }
  sc(0);
  int i = 1;
  for (; i + 33 <= n; i += 32) {
    auto ld = [](const uint8_t* p) { return _mm256_loadu_si256(reinterpret_cast<const __m256i*>(p)); };
    const __m256i vm = op<kMax>(op<kMax>(ld(a + i - 1), ld(b + i - 1)), ld(c + i - 1));
    const __m256i v0 = op<kMax>(op<kMax>(ld(a + i), ld(b + i)), ld(c + i));
    const __m256i vp = op<kMax>(op<kMax>(ld(a + i + 1), ld(b + i + 1)), ld(c + i + 1));
    _mm256_storeu_si256(reinterpret_cast<__m256i*>(out + i), op<kMax>(op<kMax>(vm, v0), vp));
  }
  for (; i < n; ++i) sc(i);
}

void dilate3_avx2(const uint8_t* a, const uint8_t* b, const uint8_t* c, int n, uint8_t* out, bool is_max) {
  if (is_max) dilate3_t<true>(a, b, c, n, out);
  else dilate3_t<false>(a, b, c, n, out);
}

void classify_avx2(const uint8_t* src, const uint8_t* thr, const uint8_t* valid, int n, uint64_t* wbits,
                   uint64_t* bbits) {
  const __m256i bias = _mm256_set1_epi8(static_cast<char>(0x80));
  const __m256i zero = _mm256_setzero_si256();
  int w = 0;
  for (; (w + 1) * 64 <= n; ++w) {
    uint64_t wm = 0, bm = 0;
    for (int h = 0; h < 2; ++h) {
      const int x = w * 64 + h * 32;
      const __m256i v = _mm256_xor_si256(_mm256_loadu_si256(reinterpret_cast<const __m256i*>(src + x)), bias);
      const __m256i t = _mm256_xor_si256(_mm256_loadu_si256(reinterpret_cast<const __m256i*>(thr + x)), bias);
      const __m256i ok = _mm256_xor_si256(_mm256_cmpeq_epi8(_mm256_loadu_si256(reinterpret_cast<const __m256i*>(valid + x)), zero),
                                          _mm256_set1_epi8(-1));
      const __m256i gt = _mm256_cmpgt_epi8(v, t);
      const uint32_t wmask = static_cast<uint32_t>(_mm256_movemask_epi8(_mm256_and_si256(gt, ok)));
      const uint32_t bmask = static_cast<uint32_t>(_mm256_movemask_epi8(_mm256_andnot_si256(gt, ok)));
      wm |= static_cast<uint64_t>(wmask) << (32 * h);
      bm |= static_cast<uint64_t>(bmask) << (32 * h);
    }
    wbits[w] = wm;
    bbits[w] = bm;
  }
  if (w * 64 < n) scalar_kernels().classify(src + w * 64, thr + w * 64, valid + w * 64, n - w * 64, wbits + w, bbits + w);
}

}  // namespace

const Kernels* avx2_kernels() {
  static const Kernels k{"avx2", tile_minmax_avx2, dilate3_avx2, classify_avx2};
  static const bool ok = __builtin_cpu_supports("avx2");
  return ok ? &k : nullptr;
}

}  // namespace hyperion::detail
