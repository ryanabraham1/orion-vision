// Minimal test helpers (no external test framework so tests also run under qemu-aarch64).
#pragma once

#include <cmath>
#include <cstdio>
#include <cstdlib>

namespace hyperion::test {
inline int& failures() {
  static int f = 0;
  return f;
}
}  // namespace hyperion::test

#define CHECK(cond)                                                              \
  do {                                                                           \
    if (!(cond)) {                                                               \
      std::fprintf(stderr, "%s:%d: CHECK failed: %s\n", __FILE__, __LINE__, #cond); \
      ++hyperion::test::failures();                                              \
    }                                                                            \
  } while (0)

#define CHECK_MSG(cond, ...)                                                     \
  do {                                                                           \
    if (!(cond)) {                                                               \
      std::fprintf(stderr, "%s:%d: CHECK failed: %s: ", __FILE__, __LINE__, #cond); \
      std::fprintf(stderr, __VA_ARGS__);                                         \
      std::fprintf(stderr, "\n");                                                \
      ++hyperion::test::failures();                                              \
    }                                                                            \
  } while (0)

#define CHECK_NEAR(a, b, tol)                                                    \
  CHECK_MSG(std::fabs((double)(a) - (double)(b)) <= (tol), "%s=%.6f %s=%.6f tol=%g", #a, (double)(a), #b, \
            (double)(b), (double)(tol))

#define TEST_MAIN_END()                                                          \
  do {                                                                           \
    if (hyperion::test::failures()) {                                            \
      std::fprintf(stderr, "%d check(s) FAILED\n", hyperion::test::failures());  \
      return 1;                                                                  \
    }                                                                            \
    std::printf("OK\n");                                                         \
    return 0;                                                                    \
  } while (0)
