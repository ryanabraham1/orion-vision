// Soak: >= 100k mixed frames through one detector (2 threads), cycling a pool of distinct frames
// of several sizes (random scenes, damaged frames, empty / saturated frames, an adversarial
// noise frame). Requirements:
//   - zero heap allocations after the warm-up pass over the pool;
//   - no drift: every frame's result is bit-identical to its warm-up result, every time;
//   - no latency drift: median detect() time of the last 10 % of frames is within 25 % (+0.2 ms)
//     of the first 10 %.
// Frame count: ORION_SOAK_FRAMES, else 100000 x ORION_ROBUST_SCALE.
#include <atomic>
#include <new>

#include "check.h"
#include "robust_util.h"

static std::atomic<long> g_allocs{0};
static std::atomic<bool> g_count{false};
static void* counted(std::size_t n) {
  if (g_count.load(std::memory_order_relaxed)) g_allocs.fetch_add(1, std::memory_order_relaxed);
  if (void* p = std::malloc(n ? n : 1)) return p;
  throw std::bad_alloc();
}
void* operator new(std::size_t n) { return counted(n); }
void* operator new[](std::size_t n) { return counted(n); }
void operator delete(void* p) noexcept { std::free(p); }
void operator delete[](void* p) noexcept { std::free(p); }
void operator delete(void* p, std::size_t) noexcept { std::free(p); }
void operator delete[](void* p, std::size_t) noexcept { std::free(p); }

using namespace orion;
using namespace orion::robust;

int main(int argc, char** argv) {
  const char* env = std::getenv("ORION_SOAK_FRAMES");
  const long total = env ? std::atol(env) : static_cast<long>(scaled(100000, 2000));
  std::vector<synth::Gray8> pool;
  std::mt19937_64 r(2468);
  for (int i = 0; i < 48; ++i) {
    SceneParams sp;
    if (i % 8 == 0) sp.width = 1600, sp.height = 1200, sp.max_tags = 10, sp.clutter = 40;
    else if (i % 8 == 1) sp.width = 1280, sp.height = 800;
    else if (i % 8 == 2) sp.width = 640, sp.height = 480, sp.max_side = 120;
    else sp.width = 800, sp.height = 600;
    if (i % 5 == 4) sp.allow_partial = true;
    Scene sc = random_scene(9100 + i, sp);
    if (i % 7 == 3)
      for (int k = 0; k < 2000; ++k) sc.img.row(static_cast<int>(r() % sc.img.height))[r() % sc.img.width] = 255;
    pool.push_back(std::move(sc.img));
  }
  {
    synth::Gray8 empty(800, 600), sat(800, 600), noise(1600, 1304);
    std::fill(empty.buf.begin(), empty.buf.end(), 0);
    std::fill(sat.buf.begin(), sat.buf.end(), 255);
    for (int y = 0; y < noise.height; ++y)
      for (int x = 0; x < noise.width; ++x) noise.row(y)[x] = (r() & 1) ? 255 : 0;
    pool.push_back(std::move(empty));
    pool.push_back(std::move(sat));
    pool.push_back(std::move(noise));
  }

  DetectorConfig cfg;
  cfg.backend = DetectorBackend::Fast;
  cfg.threads = 2;
  cfg.pattern_fit = argc > 1 && std::strcmp(argv[1], "--pattern-fit") == 0;
  Detector det(cfg);
  std::vector<std::vector<Detection>> first(pool.size());
  for (auto& v : first) v.reserve(64);
  std::vector<Detection> out;
  out.reserve(64);
  for (int warm = 0; warm < 2; ++warm)
    for (size_t i = 0; i < pool.size(); ++i) det.detect(pool[i].view(), first[i]);

  std::vector<float> ms(static_cast<size_t>(total));
  long drift = 0;
  size_t ndet = 0;
  g_allocs = 0;
  g_count = true;
  // Mixed order: a fixed pseudo-random permutation stream (no allocation inside the loop).
  uint64_t x = 88172645463325252ull;
  for (long f = 0; f < total; ++f) {
    x ^= x << 13, x ^= x >> 7, x ^= x << 17;
    const size_t i = static_cast<size_t>(x % pool.size());
    const double t0 = now_ms();
    det.detect(pool[i].view(), out);
    ms[static_cast<size_t>(f)] = static_cast<float>(now_ms() - t0);
    ndet += out.size();
    if (!same_dets(out, first[i])) ++drift;
  }
  g_count = false;
  const long allocs = g_allocs.load();
  auto median = [&](size_t a, size_t b) {
    std::vector<float> v(ms.begin() + static_cast<long>(a), ms.begin() + static_cast<long>(b));
    std::nth_element(v.begin(), v.begin() + static_cast<long>(v.size() / 2), v.end());
    return v[v.size() / 2];
  };
  const size_t tenth = static_cast<size_t>(total / 10);
  const double m0 = median(0, tenth), m1 = median(static_cast<size_t>(total) - tenth, static_cast<size_t>(total));
  std::printf("soak: %ld frames (%zu distinct, sizes 640x480..1600x1304), %zu detections, %ld allocations, %ld drifted "
              "results; median detect %.3f ms (first 10%%) vs %.3f ms (last 10%%)\n",
              total, pool.size(), ndet, allocs, drift, m0, m1);
  CHECK(allocs == 0);
  CHECK(drift == 0);
  CHECK_MSG(m1 <= m0 * 1.25 + 0.2, "latency drift: %.3f -> %.3f ms", m0, m1);
  TEST_MAIN_END();
}
