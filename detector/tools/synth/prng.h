// Portable random draws for the synthetic renderer.
//
// std::uniform_real_distribution / uniform_int_distribution / normal_distribution are not
// specified bit-for-bit: libstdc++ and libc++ (the zig cross build) give different values, and
// libstdc++ has changed generate_canonical between releases. The dataset and the cross-arch
// consistency test must render the same pixels on every platform, so all draws go through these
// functions, which use only the raw 64-bit mt19937_64 output (fully specified by the standard),
// exact integer arithmetic and hyperion::detmath.
//
// Callers must also sequence draws explicitly: two draws in one function-call argument list (or
// as operands of one + / *) are evaluated in an unspecified order, which differs between
// compilers and between gcc's x86-64 and aarch64 back ends.
#pragma once

#include <cstdint>
#include <random>

#include "detmath.h"

namespace hyperion::synth {

using Rng = std::mt19937_64;

/// Uniform in [0, 1): the top 53 bits of one engine output.
inline double rand01(Rng& r) { return static_cast<double>(r() >> 11) * (1.0 / 9007199254740992.0); }
/// Uniform in [a, b).
inline double uni(Rng& r, double a, double b) { return a + (b - a) * rand01(r); }
/// Uniform integer in [a, b] (multiply-high; bias < 2^-32 for our ranges).
inline int uint_(Rng& r, int a, int b) {
  const uint64_t n = static_cast<uint64_t>(static_cast<int64_t>(b) - a + 1);
  return a + static_cast<int>(static_cast<uint64_t>((static_cast<unsigned __int128>(r()) * n) >> 64));
}
inline bool coin(Rng& r, double p) { return rand01(r) < p; }
inline double loguni(Rng& r, double a, double b) {
  return detmath::exp(uni(r, detmath::log(a), detmath::log(b)));
}

/// Standard normal (Box-Muller, both outputs used; state in the object).
struct Normal {
  bool have = false;
  double spare = 0;
  double operator()(Rng& r) {
    if (have) {
      have = false;
      return spare;
    }
    double u1 = rand01(r);
    const double u2 = rand01(r);
    if (u1 < 1e-300) u1 = 1e-300;
    const double rad = std::sqrt(-2.0 * detmath::log(u1));
    double s, c;
    detmath::sincos(2.0 * 3.14159265358979311600 * u2, s, c);
    spare = rad * s;
    have = true;
    return rad * c;
  }
};

}  // namespace hyperion::synth
