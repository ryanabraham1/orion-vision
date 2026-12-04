// Portable, deterministic elementary functions (exp, log, sin, cos, atan2, pow).
//
// Why: libm results are not specified to the last bit and differ between glibc versions, glibc
// and musl, and x86-64 and aarch64 builds (glibc picks FMA variants at run time on x86). The fast
// backend's decisions (edge normals in refine_edges, Gaussian filter taps, the sub-pixel fit's
// accept / fallback tests) and the synthetic renderer must give bit-identical results on every
// platform we ship or test on, so they use these instead of <cmath>.
//
// Guarantee: given IEEE-754 binary64 arithmetic without contraction (the detector is built with
// -ffp-contract=off) every function here is a fixed sequence of +, -, *, /, sqrt and exact
// scaling (ldexp / frexp), so the result bits are the same on every conforming platform.
// Accuracy: about 1-3 ulp in double over the ranges used (tests/test_detmath.cpp checks this
// against libm), so the float wrappers (atan2f_det, sinf_det, cosf_det) return the correctly
// rounded float except in roughly 1 in 10^8 cases. Algorithms: standard argument reduction
// (Cody-Waite) plus Taylor / atanh series written for this file; no third-party code.
#pragma once

#include <cmath>
#include <cstdint>
#include <limits>

namespace hyperion::detmath {

namespace detail {
// ln 2 split so that k * kLn2Hi is exact for |k| < 2^11.
inline constexpr double kLn2Hi = 6.93147180369123816490e-01;
inline constexpr double kLn2Lo = 1.90821492927058770002e-10;
inline constexpr double kLog2e = 1.44269504088896338700e+00;
// pi/2 split in three parts (33 + 33 + 53 bits), exact products for |k| < 2^20.
inline constexpr double kPio2_1 = 1.57079632673412561417e+00;
inline constexpr double kPio2_2 = 6.07710050630396597660e-11;
inline constexpr double kPio2_3 = 2.02226624871116645580e-21;
inline constexpr double kTwoOverPi = 6.36619772367581382433e-01;
inline constexpr double kPio2Hi = 1.57079632679489655800e+00;  // double(pi/2)
inline constexpr double kPio2Lo = 6.12323399573676603587e-17;  // pi/2 - kPio2Hi
inline constexpr double kPiHi = 3.14159265358979311600e+00;
inline constexpr double kPiLo = 1.22464679914735317720e-16;
inline constexpr double kPio6 = 5.23598775598298815659e-01;
inline constexpr double kPio6Lo = 5.35842746442262566018e-17;
inline constexpr double kSqrt3 = 1.73205080756887719318e+00;
inline constexpr double kTanPio12 = 2.67949192431122696e-01;  // 2 - sqrt(3)

// Round to nearest integer, ties away from zero, using only + and comparisons (|x| < 2^51).
inline double round_int(double x) {
  const double f = std::floor(x);
  return (x - f >= 0.5) ? f + 1.0 : f;
}

// sin(r), cos(r) for |r| <= pi/4 + small: Taylor series to r^17 / r^18 (truncation < 1e-19).
inline double sin_core(double r) {
  const double z = r * r;
  double p = 1.0 / 355687428096000.0;          // 1/17!
  p = p * z - 1.0 / 1307674368000.0;           // 1/15!
  p = p * z + 1.0 / 6227020800.0;              // 1/13!
  p = p * z - 1.0 / 39916800.0;                // 1/11!
  p = p * z + 1.0 / 362880.0;                  // 1/9!
  p = p * z - 1.0 / 5040.0;                    // 1/7!
  p = p * z + 1.0 / 120.0;                     // 1/5!
  p = p * z - 1.0 / 6.0;                       // 1/3!
  return r + r * (z * p);
}
inline double cos_core(double r) {
  const double z = r * r;
  double p = -1.0 / 6402373705728000.0;        // -1/18!
  p = p * z + 1.0 / 20922789888000.0;          // 1/16!
  p = p * z - 1.0 / 87178291200.0;             // 1/14!
  p = p * z + 1.0 / 479001600.0;               // 1/12!
  p = p * z - 1.0 / 3628800.0;                 // 1/10!
  p = p * z + 1.0 / 40320.0;                   // 1/8!
  p = p * z - 1.0 / 720.0;                     // 1/6!
  p = p * z + 1.0 / 24.0;                      // 1/4!
  const double hz = 0.5 * z;
  const double w = 1.0 - hz;
  // 1 - z/2 + z^2 p, with the rounding error of (1 - hz) recovered.
  return w + (((1.0 - w) - hz) + z * (z * p));
}

// atan(v) for |v| <= tan(pi/12): odd series to v^31 (truncation < 1e-19).
inline double atan_series(double v) {
  const double z = v * v;
  // p = 1/3 - z/5 + z^2/7 - ... + z^14/31
  double p = 1.0 / 31.0;
  for (int k = 29; k >= 3; k -= 2) p = 1.0 / k - z * p;
  return v - v * (z * p);
}

// atan(t) for 0 <= t <= 1.
inline double atan_01(double t) {
  if (t <= kTanPio12) return atan_series(t);
  // atan(t) = pi/6 + atan((t*sqrt3 - 1) / (t + sqrt3))
  const double v = (t * kSqrt3 - 1.0) / (t + kSqrt3);
  return kPio6 + (atan_series(v) + kPio6Lo);
}
}  // namespace detail

inline double exp(double x) {
  using namespace detail;
  if (x != x) return x;
  if (x > 709.782712893384) return HUGE_VAL;
  if (x < -745.2) return 0.0;
  const double k = round_int(x * kLog2e);
  const double r = (x - k * kLn2Hi) - k * kLn2Lo;  // |r| <= ~0.35
  double p = 1.0 / 6227020800.0;                   // 1/13!
  p = p * r + 1.0 / 479001600.0;
  p = p * r + 1.0 / 39916800.0;
  p = p * r + 1.0 / 3628800.0;
  p = p * r + 1.0 / 362880.0;
  p = p * r + 1.0 / 40320.0;
  p = p * r + 1.0 / 5040.0;
  p = p * r + 1.0 / 720.0;
  p = p * r + 1.0 / 120.0;
  p = p * r + 1.0 / 24.0;
  p = p * r + 1.0 / 6.0;
  p = p * r + 0.5;
  const double e = 1.0 + (r + (r * r) * p);
  return std::ldexp(e, static_cast<int>(k));
}

inline double log(double x) {
  using namespace detail;
  if (x != x || x < 0) return std::numeric_limits<double>::quiet_NaN();
  if (x == 0) return -HUGE_VAL;
  if (std::isinf(x)) return x;
  int e = 0;
  double m = std::frexp(x, &e);  // [0.5, 1)
  if (m < 0.70710678118654752440) {
    m *= 2.0;
    --e;
  }
  // log(m) = 2 atanh(s), s = (m - 1) / (m + 1), |s| <= 0.1716
  const double f = m - 1.0;
  const double s = f / (2.0 + f);
  const double z = s * s;
  double p = 1.0 / 25.0;
  for (int k = 23; k >= 3; k -= 2) p = p * z + 1.0 / k;
  // log(m) = f - s*(f - 2 z p') with the classic rearrangement: 2s + 2s^3/3 + ... = f - s*(f - R)
  // where R = 2 z (1/3 + z/5 + ...). Using hfsq keeps the leading term exact-ish.
  const double R = 2.0 * z * p;
  const double hfsq = 0.5 * f * f;
  const double logm = f - (hfsq - s * (hfsq + R));
  const double de = static_cast<double>(e);
  return de * kLn2Hi + (logm + de * kLn2Lo);
}

inline void sincos(double x, double& s, double& c) {
  using namespace detail;
  if (!std::isfinite(x)) {
    s = c = std::numeric_limits<double>::quiet_NaN();
    return;
  }
  const double k = round_int(x * kTwoOverPi);
  const double r = ((x - k * kPio2_1) - k * kPio2_2) - k * kPio2_3;
  const double sr = sin_core(r), cr = cos_core(r);
  const int q = static_cast<int>(static_cast<int64_t>(k) & 3);
  switch (q) {
    case 0: s = sr; c = cr; break;
    case 1: s = cr; c = -sr; break;
    case 2: s = -sr; c = -cr; break;
    default: s = -cr; c = sr; break;
  }
}
inline double sin(double x) { double s, c; sincos(x, s, c); return s; }
inline double cos(double x) { double s, c; sincos(x, s, c); return c; }
inline double tan(double x) { double s, c; sincos(x, s, c); return s / c; }

inline double atan2(double y, double x) {
  using namespace detail;
  if (x != x || y != y) return x + y;
  const double ax = std::fabs(x), ay = std::fabs(y);
  double a;
  if (ay == 0 && ax == 0) a = 0.0;
  else if (std::isinf(ax) && std::isinf(ay)) a = kPio2Hi * 0.5;
  else if (ay <= ax) a = atan_01(ay / ax);
  else a = kPio2Hi - (atan_01(ax / ay) - kPio2Lo);
  if (std::signbit(x)) a = kPiHi - (a - kPiLo);
  return std::copysign(a, y);
}
inline double atan(double t) { return atan2(t, 1.0); }
inline double acos(double x) { return atan2(std::sqrt((1.0 - x) * (1.0 + x)), x); }
inline double hypot(double x, double y) { return std::sqrt(x * x + y * y); }
inline double pow(double x, double y) {
  if (y == 0) return 1.0;
  if (x == 0) return y > 0 ? 0.0 : HUGE_VAL;
  return exp(y * log(x));  // x > 0 only (all callers); ~1e-15 relative
}

// Float versions as upstream AprilTag calls them (atan2f / sinf / cosf).
inline float atan2f(float y, float x) { return static_cast<float>(atan2(y, x)); }
inline float sinf(float x) { return static_cast<float>(sin(x)); }
inline float cosf(float x) { return static_cast<float>(cos(x)); }

}  // namespace hyperion::detmath
