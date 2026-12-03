// Every SIMD kernel must be bit-exact with the scalar reference, on random data and edge cases
// (odd widths, widths not a multiple of the vector size, large strides, 1600x1304 rows).
// Runs on the host (AVX2) and under qemu-aarch64 (NEON).
#include <random>
#include <vector>

#include "check.h"
#include "fast/kernels.h"

using namespace hyperion::detail;

static void check_set(const Kernels& k, const Kernels& ref, std::mt19937_64& rng) {
  std::printf("checking %s against %s\n", k.name, ref.name);
  std::uniform_int_distribution<int> byte(0, 255);
  const int widths[] = {1, 3, 4, 7, 8, 15, 16, 17, 31, 32, 33, 63, 64, 65, 100, 127, 128, 129, 255, 400, 401, 1600, 1601, 1919};
  for (int iter = 0; iter < 3; ++iter) {
    for (int w : widths) {
      // Distributions: uniform random, constant, two-level (edges), extremes.
      for (int mode = 0; mode < 4; ++mode) {
        const int stride = w + (iter == 2 ? 1000 : iter * 7);
        std::vector<uint8_t> img(static_cast<size_t>(stride) * 4 + 64);
        for (auto& v : img) {
          switch (mode) {
            case 0: v = static_cast<uint8_t>(byte(rng)); break;
            case 1: v = 77; break;
            case 2: v = byte(rng) < 128 ? 10 : 240; break;
            default: v = byte(rng) < 128 ? 0 : 255; break;
          }
        }
        // tile_minmax
        const int nt = w / 4;
        std::vector<uint8_t> mn1(nt + 1), mx1(nt + 1), mn2(nt + 1), mx2(nt + 1);
        if (nt > 0) {
          ref.tile_minmax(img.data(), stride, nt, mn1.data(), mx1.data());
          k.tile_minmax(img.data(), stride, nt, mn2.data(), mx2.data());
          CHECK_MSG(mn1 == mn2 && mx1 == mx2, "tile_minmax w=%d mode=%d", w, mode);
        }
        // dilate3 (both min and max)
        std::vector<uint8_t> a(w), b(w), c(w), o1(w), o2(w);
        for (int i = 0; i < w; ++i) a[i] = img[i], b[i] = img[stride + i], c[i] = img[2 * stride + i];
        for (int is_max = 0; is_max < 2; ++is_max) {
          ref.dilate3(a.data(), b.data(), c.data(), w, o1.data(), is_max);
          k.dilate3(a.data(), b.data(), c.data(), w, o2.data(), is_max);
          CHECK_MSG(o1 == o2, "dilate3 w=%d max=%d mode=%d", w, is_max, mode);
        }
        // classify
        std::vector<uint8_t> thr(w), valid(w);
        for (int i = 0; i < w; ++i) {
          thr[i] = static_cast<uint8_t>(mode == 1 ? 77 : byte(rng));
          valid[i] = static_cast<uint8_t>((byte(rng) & 3) ? 0xFF : (mode == 3 ? 1 : 0));  // any non-zero = valid
        }
        const int words = (w + 63) / 64;
        std::vector<uint64_t> w1(words, 0xdead), b1(words, 0xdead), w2(words, 0xbeef), b2(words, 0xbeef);
        ref.classify(img.data(), thr.data(), valid.data(), w, w1.data(), b1.data());
        k.classify(img.data(), thr.data(), valid.data(), w, w2.data(), b2.data());
        CHECK_MSG(w1 == w2 && b1 == b2, "classify w=%d mode=%d", w, mode);
        // Bits beyond w must be zero; W and B disjoint.
        for (int i = 0; i < words; ++i) {
          CHECK((w2[i] & b2[i]) == 0);
          if (i == words - 1 && w % 64) CHECK(((w2[i] | b2[i]) >> (w % 64)) == 0);
        }
      }
    }
  }
}

int main() {
  std::mt19937_64 rng(1234);
  const Kernels& s = scalar_kernels();
  int checked = 0;
  if (const Kernels* a = avx2_kernels()) {
    check_set(*a, s, rng);
    ++checked;
  }
  if (const Kernels* n = neon_kernels()) {
    check_set(*n, s, rng);
    ++checked;
  }
  std::printf("best kernels: %s, %d SIMD set(s) checked\n", best_kernels().name, checked);
#if defined(__aarch64__) || defined(__x86_64__)
#ifndef HYPERION_DETECTOR_FORCE_SCALAR
  CHECK_MSG(checked == 1, "expected a SIMD kernel set on this architecture");
#endif
#endif
  TEST_MAIN_END();
}
