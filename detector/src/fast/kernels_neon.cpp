// NEON kernels (aarch64 / Cortex-A76). Bit-exact with kernels_scalar.cpp (tests/test_kernels.cpp,
// run under qemu-aarch64).
#include <arm_neon.h>

#include <algorithm>

#include "fast/kernels.h"

namespace hyperion::detail {

namespace {

void tile_minmax_neon(const uint8_t* src, ptrdiff_t stride, int ntiles, uint8_t* mn, uint8_t* mx) {
  int t = 0;
  for (; t + 16 <= ntiles; t += 16) {
    const uint8_t* p = src + 4 * t;
    uint8x16_t lo[4], hi[4];
    for (int k = 0; k < 4; ++k) {
      const uint8x16_t r0 = vld1q_u8(p + 16 * k), r1 = vld1q_u8(p + stride + 16 * k);
      const uint8x16_t r2 = vld1q_u8(p + 2 * stride + 16 * k), r3 = vld1q_u8(p + 3 * stride + 16 * k);
      lo[k] = vminq_u8(vminq_u8(r0, r1), vminq_u8(r2, r3));
      hi[k] = vmaxq_u8(vmaxq_u8(r0, r1), vmaxq_u8(r2, r3));
    }
    // Two rounds of pairwise reduction turn 4 x 16 pixels into 16 tile values, in order.
    vst1q_u8(mn + t, vpminq_u8(vpminq_u8(lo[0], lo[1]), vpminq_u8(lo[2], lo[3])));
    vst1q_u8(mx + t, vpmaxq_u8(vpmaxq_u8(hi[0], hi[1]), vpmaxq_u8(hi[2], hi[3])));
  }
  if (t < ntiles) scalar_kernels().tile_minmax(src + 4 * t, stride, ntiles - t, mn + t, mx + t);
}

template <bool kMax>
inline uint8x16_t op(uint8x16_t a, uint8x16_t b) {
  return kMax ? vmaxq_u8(a, b) : vminq_u8(a, b);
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
  if (n < 18) {
    for (int i = 0; i < n; ++i) sc(i);
    return;
  }
  sc(0);
  int i = 1;
  for (; i + 17 <= n; i += 16) {
    const uint8x16_t vm = op<kMax>(op<kMax>(vld1q_u8(a + i - 1), vld1q_u8(b + i - 1)), vld1q_u8(c + i - 1));
    const uint8x16_t v0 = op<kMax>(op<kMax>(vld1q_u8(a + i), vld1q_u8(b + i)), vld1q_u8(c + i));
    const uint8x16_t vp = op<kMax>(op<kMax>(vld1q_u8(a + i + 1), vld1q_u8(b + i + 1)), vld1q_u8(c + i + 1));
    vst1q_u8(out + i, op<kMax>(op<kMax>(vm, v0), vp));
  }
  for (; i < n; ++i) sc(i);
}

void dilate3_neon(const uint8_t* a, const uint8_t* b, const uint8_t* c, int n, uint8_t* out, bool is_max) {
  if (is_max) dilate3_t<true>(a, b, c, n, out);
  else dilate3_t<false>(a, b, c, n, out);
}

// 64 lanes of 0x00/0xFF -> 64-bit mask (bit i = lane i): weight each byte by 1<<(i%8), then three
// rounds of pairwise adds collapse 8 bytes into one.
inline uint64_t movemask64(uint8x16_t m0, uint8x16_t m1, uint8x16_t m2, uint8x16_t m3) {
  const uint8x16_t w = {1, 2, 4, 8, 16, 32, 64, 128, 1, 2, 4, 8, 16, 32, 64, 128};
  const uint8x16_t s1 = vpaddq_u8(vandq_u8(m0, w), vandq_u8(m1, w));
  const uint8x16_t s2 = vpaddq_u8(vandq_u8(m2, w), vandq_u8(m3, w));
  const uint8x16_t s3 = vpaddq_u8(s1, s2);
  const uint8x16_t s4 = vpaddq_u8(s3, s3);
  return vgetq_lane_u64(vreinterpretq_u64_u8(s4), 0);
}

void classify_neon(const uint8_t* src, const uint8_t* thr, const uint8_t* valid, int n, uint64_t* wbits,
                   uint64_t* bbits) {
  int w = 0;
  for (; (w + 1) * 64 <= n; ++w) {
    uint8x16_t wm[4], bm[4];
    for (int k = 0; k < 4; ++k) {
      const int x = w * 64 + 16 * k;
      const uint8x16_t gt = vcgtq_u8(vld1q_u8(src + x), vld1q_u8(thr + x));
      const uint8x16_t ok = vtstq_u8(vld1q_u8(valid + x), vld1q_u8(valid + x));
      wm[k] = vandq_u8(gt, ok);
      bm[k] = vbicq_u8(ok, gt);
    }
    wbits[w] = movemask64(wm[0], wm[1], wm[2], wm[3]);
    bbits[w] = movemask64(bm[0], bm[1], bm[2], bm[3]);
  }
  if (w * 64 < n) scalar_kernels().classify(src + w * 64, thr + w * 64, valid + w * 64, n - w * 64, wbits + w, bbits + w);
}

}  // namespace

const Kernels* neon_kernels() {
  static const Kernels k{"neon", tile_minmax_neon, dilate3_neon, classify_neon};
  return &k;
}

}  // namespace hyperion::detail
