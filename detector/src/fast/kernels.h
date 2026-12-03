// SIMD kernel dispatch for the fast backend. Every kernel has a scalar reference implementation
// and NEON (arm64) / AVX2 (x86-64) versions that must be bit-exact with it.
#pragma once

#include <cstddef>
#include <cstdint>

namespace hyperion::detail {

/// "neon", "avx2", "sse2" or "scalar" — the kernel set selected at runtime.
const char* simd_name();

}  // namespace hyperion::detail
