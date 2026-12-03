// Packed 4:2:2 → 8-bit luma extraction. NEON on aarch64, scalar elsewhere (the scalar loop is
// auto-vectorised on x86). Both paths are bit-exact (they only copy bytes).
#pragma once

#include <cstddef>
#include <cstdint>

namespace hyperion {

/// YUYV (Y0 U Y1 V): luma = even bytes. `src_stride` / `dst_stride` in bytes.
void yuyv_to_gray(const uint8_t* src, int src_stride, uint8_t* dst, int dst_stride, int width, int height);
/// UYVY (U Y0 V Y1): luma = odd bytes.
void uyvy_to_gray(const uint8_t* src, int src_stride, uint8_t* dst, int dst_stride, int width, int height);

void yuyv_to_gray_scalar(const uint8_t* src, int src_stride, uint8_t* dst, int dst_stride, int width, int height);
void uyvy_to_gray_scalar(const uint8_t* src, int src_stride, uint8_t* dst, int dst_stride, int width, int height);

/// Gray → YUYV (U = V = 128). Used by the synthetic source to emulate YUYV cameras.
void gray_to_yuyv(const uint8_t* src, int src_stride, uint8_t* dst, int dst_stride, int width, int height);

const char* yuv_backend();   // "neon" | "scalar"

}  // namespace hyperion
