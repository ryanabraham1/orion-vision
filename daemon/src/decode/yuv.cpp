#include "decode/yuv.h"

#if defined(__aarch64__) || defined(__ARM_NEON)
#include <arm_neon.h>
#define HYPERION_NEON 1
#endif

namespace hyperion {

template <int Off>
static void packed_to_gray_scalar(const uint8_t* src, int src_stride, uint8_t* dst, int dst_stride, int w, int h) {
  for (int y = 0; y < h; ++y) {
    const uint8_t* s = src + size_t(y) * size_t(src_stride) + Off;
    uint8_t* d = dst + size_t(y) * size_t(dst_stride);
    for (int x = 0; x < w; ++x) d[x] = s[2 * x];
  }
}

void yuyv_to_gray_scalar(const uint8_t* src, int ss, uint8_t* dst, int ds, int w, int h) {
  packed_to_gray_scalar<0>(src, ss, dst, ds, w, h);
}
void uyvy_to_gray_scalar(const uint8_t* src, int ss, uint8_t* dst, int ds, int w, int h) {
  packed_to_gray_scalar<1>(src, ss, dst, ds, w, h);
}

#ifdef HYPERION_NEON
template <int Off>
static void packed_to_gray_neon(const uint8_t* src, int ss, uint8_t* dst, int ds, int w, int h) {
  for (int y = 0; y < h; ++y) {
    const uint8_t* s = src + size_t(y) * size_t(ss);
    uint8_t* d = dst + size_t(y) * size_t(ds);
    int x = 0;
    for (; x + 32 <= w; x += 32) {
      uint8x16x2_t a = vld2q_u8(s + 2 * x);        // deinterleave 32 bytes -> even / odd
      uint8x16x2_t b = vld2q_u8(s + 2 * x + 32);
      vst1q_u8(d + x, a.val[Off]);
      vst1q_u8(d + x + 16, b.val[Off]);
    }
    for (; x + 8 <= w; x += 8) {
      uint8x8x2_t a = vld2_u8(s + 2 * x);
      vst1_u8(d + x, a.val[Off]);
    }
    for (; x < w; ++x) d[x] = s[2 * x + Off];
  }
}
#endif

void yuyv_to_gray(const uint8_t* src, int ss, uint8_t* dst, int ds, int w, int h) {
#ifdef HYPERION_NEON
  packed_to_gray_neon<0>(src, ss, dst, ds, w, h);
#else
  yuyv_to_gray_scalar(src, ss, dst, ds, w, h);
#endif
}

void uyvy_to_gray(const uint8_t* src, int ss, uint8_t* dst, int ds, int w, int h) {
#ifdef HYPERION_NEON
  packed_to_gray_neon<1>(src, ss, dst, ds, w, h);
#else
  uyvy_to_gray_scalar(src, ss, dst, ds, w, h);
#endif
}

void gray_to_yuyv(const uint8_t* src, int ss, uint8_t* dst, int ds, int w, int h) {
  for (int y = 0; y < h; ++y) {
    const uint8_t* s = src + size_t(y) * size_t(ss);
    uint8_t* d = dst + size_t(y) * size_t(ds);
    for (int x = 0; x < w; ++x) {
      d[2 * x] = s[x];
      d[2 * x + 1] = 128;
    }
  }
}

const char* yuv_backend() {
#ifdef HYPERION_NEON
  return "neon";
#else
  return "scalar";
#endif
}

}  // namespace hyperion
