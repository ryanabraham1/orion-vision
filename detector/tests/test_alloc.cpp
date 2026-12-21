// After warm-up, detect() performs no heap allocation (fast backend), with 1 and 2 threads.
#include <atomic>
#include <cstdlib>
#include <new>

#include "check.h"
#include "dataset.h"

static std::atomic<long> g_allocs{0};
static std::atomic<bool> g_count{false};

void* operator new(std::size_t n) {
  if (g_count.load(std::memory_order_relaxed)) g_allocs.fetch_add(1, std::memory_order_relaxed);
  if (void* p = std::malloc(n ? n : 1)) return p;
  throw std::bad_alloc();
}
void* operator new[](std::size_t n) {
  if (g_count.load(std::memory_order_relaxed)) g_allocs.fetch_add(1, std::memory_order_relaxed);
  if (void* p = std::malloc(n ? n : 1)) return p;
  throw std::bad_alloc();
}
void operator delete(void* p) noexcept { std::free(p); }
void operator delete[](void* p) noexcept { std::free(p); }
void operator delete(void* p, std::size_t) noexcept { std::free(p); }
void operator delete[](void* p, std::size_t) noexcept { std::free(p); }

using namespace orion;

int main() {
  std::vector<synth::Frame> frames(8);
  const char* scenes[] = {"typical", "clutter", "far", "empty"};
  for (int i = 0; i < 8; ++i) synth::generate_bench_frame(scenes[i % 4], 7, i, 1600, 1200, frames[i]);
  for (int mode = 0; mode < 4; ++mode) {
    const int threads = 1 + mode % 2;
    DetectorConfig cfg;
    cfg.pattern_fit = mode >= 2;
    cfg.backend = DetectorBackend::Fast;
    cfg.threads = threads;
    Detector det(cfg);
    std::vector<Detection> out;
    out.reserve(64);
    for (int warm = 0; warm < 3; ++warm)
      for (auto& f : frames) det.detect(f.img.view(), out);
    g_allocs = 0;
    g_count = true;
    for (int rep = 0; rep < 5; ++rep)
      for (auto& f : frames) det.detect(f.img.view(), out);
    g_count = false;
    std::printf("pattern_fit=%d threads=%d: %ld allocations in %d detect() calls after warm-up\n", cfg.pattern_fit, threads, g_allocs.load(), 5 * 8);
    CHECK(g_allocs.load() == 0);
  }
  TEST_MAIN_END();
}
