// SIMD kernel dispatch for the fast backend. Every kernel has a scalar reference implementation
// and NEON (arm64) / AVX2 (x86-64) versions that must be bit-exact with it (tests/test_kernels).
// Kernels never read outside [src, src + n) of a row: no reliance on the 64-byte over-read
// allowance, so they are safe on any input.
#pragma once

#include <cstddef>
#include <cstdint>

namespace hyperion::detail {

struct Kernels {
  const char* name;
  /// Min/max over 4x4 tiles of one tile row: tiles [0, ntiles), rows src..src+3*stride.
  void (*tile_minmax)(const uint8_t* src, ptrdiff_t stride, int ntiles, uint8_t* mn, uint8_t* mx);
  /// out[i] = max(a,b,c)[i-1..i+1] (or min if !is_max) with clamped ends: 3x3 dilation/erosion
  /// of tile rows a (above), b (centre), c (below). n >= 1.
  void (*dilate3)(const uint8_t* a, const uint8_t* b, const uint8_t* c, int n, uint8_t* out, bool is_max);
  /// Ternary classification of n pixels against per-pixel thresholds:
  ///   white bit = valid && v > thr ; black bit = valid && !(v > thr).
  /// Writes ceil(n/64) words to each mask; bits >= n are zero.
  void (*classify)(const uint8_t* src, const uint8_t* thr, const uint8_t* valid, int n, uint64_t* wbits,
                   uint64_t* bbits);
};

const Kernels& scalar_kernels();
const Kernels* avx2_kernels();  // nullptr if not compiled / not supported by the CPU
const Kernels* neon_kernels();  // nullptr if not compiled
/// Best kernels for this CPU (respects HYPERION_DETECTOR_SIMD=scalar for testing).
const Kernels& best_kernels();

/// "neon", "avx2" or "scalar" — the kernel set selected at runtime.
const char* simd_name();

}  // namespace hyperion::detail
