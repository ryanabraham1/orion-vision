// detmath (portable elementary functions): accuracy against the platform libm, special values.
// Bit-for-bit portability itself is checked by test_xarch_consistency (golden hashes).
#include <cmath>
#include <cstdint>
#include <cstdio>
#include <random>

#include "check.h"
#include "detmath.h"

namespace dm = hyperion::detmath;

static double ulps(double a, double b) {
  if (a == b) return 0;
  const double u = std::nextafter(std::fabs(b), INFINITY) - std::fabs(b);
  return std::fabs(a - b) / u;
}

int main() {
  std::mt19937_64 r(12345);
  auto U = [&](double a, double b) { return a + (b - a) * static_cast<double>(r() >> 11) * 0x1p-53; };
  double me = 0, ml = 0, ms = 0, mc = 0, ma = 0;
  long fmis = 0;
  const long n = 400000;
  for (long i = 0; i < n; ++i) {
    const double x = U(-700, 700);
    me = std::max(me, ulps(dm::exp(x), std::exp(x)));
    const double y = std::exp(U(-60, 60));
    ml = std::max(ml, ulps(dm::log(y), std::log(y)));
    const double t = U(-20, 20);
    ms = std::max(ms, ulps(dm::sin(t), std::sin(t)));
    mc = std::max(mc, ulps(dm::cos(t), std::cos(t)));
    const double a = U(-100, 100), b = U(-100, 100);
    ma = std::max(ma, ulps(dm::atan2(a, b), std::atan2(a, b)));
    const float fy = static_cast<float>(U(-1000, 1000)), fx = static_cast<float>(U(-1000, 1000));
    // vs the double libm rounded to float (an almost always correctly rounded float result)
    if (dm::atan2f(fy, fx) != static_cast<float>(std::atan2(static_cast<double>(fy), static_cast<double>(fx)))) ++fmis;
  }
  std::printf("max ulp vs libm: exp %.1f log %.1f sin %.1f cos %.1f atan2 %.1f; atan2f mismatches %ld / %ld\n", me, ml,
              ms, mc, ma, fmis, n);
  // libm itself is allowed ~1 ulp, so 2-4 ulp apart is consistent with ~1-3 ulp error here.
  CHECK(me <= 2);
  CHECK(ml <= 2);
  CHECK(ms <= 2);
  CHECK(mc <= 2);
  CHECK(ma <= 4);
  CHECK(fmis <= 2);
  // Special values the callers rely on.
  CHECK(dm::exp(0) == 1.0);
  CHECK(dm::log(1) == 0.0);
  CHECK(dm::cos(0) == 1.0 && dm::sin(0) == 0.0);
  CHECK(dm::atan2(0.0, 0.0) == 0.0);
  CHECK(dm::atan2(0.0, -0.0) == M_PI);
  CHECK(dm::atan2(-0.0, -1.0) == -M_PI);
  CHECK(dm::atan2(1.0, 0.0) == M_PI / 2);
  CHECK(std::isnan(dm::atan2(NAN, 1.0)));
  CHECK(dm::exp(-1000) == 0.0 && std::isinf(dm::exp(1000)));
  CHECK(std::isinf(dm::log(0.0)) && std::isnan(dm::log(-1.0)));
  CHECK(std::fabs(dm::pow(2.0, 0.5) - std::sqrt(2.0)) < 1e-15);
  TEST_MAIN_END();
}
