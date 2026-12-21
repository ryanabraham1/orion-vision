// Adversarial inputs at 1600x1304: dense checkerboards at several scales and rotations, random
// binary noise (per pixel and blocky), thousands of tiny quads, a wall of small real tags, dense
// line hatching and random rectangles. Requirements:
//   - detect() returns within a wall-clock bound (both thread counts);
//   - heap stays bounded: after the first adversarial pass, further passes allocate nothing, and
//     the peak live heap during detect() is below a fixed budget;
//   - no false positives on patterns that contain no tags; the tag wall still yields tags;
//   - the `capped` flag is reported for every pattern (printed), and when set the frame still
//     finishes within the bound.
#include <malloc.h>

#include <atomic>
#include <new>

#include "check.h"
#include "robust_util.h"

// ---- heap accounting (live bytes, peak, allocation count) ------------------------------------
static std::atomic<long long> g_live{0}, g_peak{0}, g_count{0};
static std::atomic<bool> g_track{false};
static void* track_alloc(std::size_t n) {
  void* p = std::malloc(n ? n : 1);
  if (!p) throw std::bad_alloc();
  if (g_track.load(std::memory_order_relaxed)) {
    const long long sz = static_cast<long long>(malloc_usable_size(p));
    const long long now = g_live.fetch_add(sz) + sz;
    long long pk = g_peak.load();
    while (now > pk && !g_peak.compare_exchange_weak(pk, now)) {
    }
    g_count.fetch_add(1);
  }
  return p;
}
static void track_free(void* p) {
  if (!p) return;
  if (g_track.load(std::memory_order_relaxed)) g_live.fetch_sub(static_cast<long long>(malloc_usable_size(p)));
  std::free(p);
}
void* operator new(std::size_t n) { return track_alloc(n); }
void* operator new[](std::size_t n) { return track_alloc(n); }
void operator delete(void* p) noexcept { track_free(p); }
void operator delete[](void* p) noexcept { track_free(p); }
void operator delete(void* p, std::size_t) noexcept { track_free(p); }
void operator delete[](void* p, std::size_t) noexcept { track_free(p); }

using namespace orion;
using namespace orion::robust;

namespace {

constexpr int W = 1600, H = 1304;

struct Pattern {
  std::string name;
  synth::Gray8 img;
  bool has_tags = false;
};

void checkerboard(synth::Gray8& im, double cell, double angle_deg) {
  const double c = std::cos(angle_deg * M_PI / 180), s = std::sin(angle_deg * M_PI / 180);
  for (int y = 0; y < im.height; ++y)
    for (int x = 0; x < im.width; ++x) {
      const double u = (x * c + y * s) / cell, v = (-x * s + y * c) / cell;
      im.row(y)[x] = ((static_cast<long>(std::floor(u)) + static_cast<long>(std::floor(v))) & 1) ? 230 : 20;
    }
}

std::vector<Pattern> patterns(uint64_t seed) {
  std::vector<Pattern> ps;
  std::mt19937_64 r(seed);
  auto add = [&](std::string name) -> synth::Gray8& {
    ps.push_back({std::move(name), synth::Gray8(W, H), false});
    return ps.back().img;
  };
  for (double cell : {2.0, 3.0, 4.0, 6.0, 9.0, 16.0}) {
    checkerboard(add("checker_" + std::to_string(static_cast<int>(cell))), cell, 0);
    checkerboard(add("checker_" + std::to_string(static_cast<int>(cell)) + "_rot"), cell, 17.0 + cell);
  }
  for (int block : {1, 2, 3, 5}) {
    auto& im = add("binary_noise_" + std::to_string(block));
    for (int by = 0; by < H; by += block)
      for (int bx = 0; bx < W; bx += block) {
        const uint8_t v = (r() & 1) ? 255 : 0;
        for (int y = by; y < std::min(H, by + block); ++y)
          for (int x = bx; x < std::min(W, bx + block); ++x) im.row(y)[x] = v;
      }
  }
  {
    auto& im = add("uniform_noise");
    for (int y = 0; y < H; ++y)
      for (int x = 0; x < W; ++x) im.row(y)[x] = static_cast<uint8_t>(r());
  }
  for (int q : {7, 10, 14}) {  // thousands of tiny dark squares (with jitter / rotation)
    synth::ImageF f(W, H, 0.85f);
    const int pitch = q * 2;
    for (int cy = pitch / 2; cy < H; cy += pitch)
      for (int cx = pitch / 2; cx < W; cx += pitch) {
        const double a = std::uniform_real_distribution<double>(0, M_PI / 2)(r);
        std::vector<std::array<double, 2>> poly;
        for (int k = 0; k < 4; ++k)
          poly.push_back({cx + q * 0.7 * std::cos(a + k * M_PI / 2), cy + q * 0.7 * std::sin(a + k * M_PI / 2)});
        synth::fill_polygon(f, poly, 0.05f, 2);
      }
    auto& im = add("tiny_quads_" + std::to_string(q));
    std::mt19937_64 nr(seed + q);
    synth::to_gray8(f, im, 1.0, 1.0, 2.0, 0.0, nr);
  }
  {  // a wall of small real tags (decode load): 24 px tags on a 40 px pitch
    synth::Camera cam = synth::Camera::from_hfov(W, H, 70.0);
    synth::ImageF f(W, H, 0.5f);
    int id = 0;
    for (int cy = 24; cy + 24 < H; cy += 40)
      for (int cx = 24; cx + 24 < W; cx += 40) {
        synth::TagSpec t;
        t.id = id++ % 587;
        const double Z = cam.fx * t.size / 24.0;
        t.pose = synth::Pose::make((cx - cam.cx) / cam.fx * Z, (cy - cam.cy) / cam.fy * Z, Z, 0, 0, 0);
        synth::TagGT g;
        synth::render_tag(f, cam, t, g, 2);
      }
    ps.push_back({"tag_wall_24px", synth::Gray8(W, H), true});
    std::mt19937_64 nr(seed + 99);
    synth::to_gray8(f, ps.back().img, 1.0, 1.0, 1.0, 0.0, nr);
  }
  {
    auto& im = add("hatching");
    for (int y = 0; y < H; ++y)
      for (int x = 0; x < W; ++x) im.row(y)[x] = (((x + y) / 2) & 1) ^ (((x - y + 4096) / 3) & 1) ? 240 : 10;
  }
  {
    synth::ImageF f(W, H, 0.5f);
    for (int i = 0; i < 20000; ++i) {
      const double cx = std::uniform_real_distribution<double>(0, W)(r), cy = std::uniform_real_distribution<double>(0, H)(r);
      const double s = std::uniform_real_distribution<double>(3, 30)(r), a = std::uniform_real_distribution<double>(0, 3)(r);
      std::vector<std::array<double, 2>> poly;
      for (int k = 0; k < 4; ++k) poly.push_back({cx + s * std::cos(a + k * M_PI / 2), cy + s * 0.6 * std::sin(a + k * M_PI / 2)});
      synth::fill_polygon(f, poly, (i & 1) ? 0.95f : 0.03f, 1);
    }
    auto& im = add("random_rects_20k");
    std::mt19937_64 nr(seed + 5);
    synth::to_gray8(f, im, 1.0, 1.0, 2.0, 0.0, nr);
  }
  return ps;
}

}  // namespace

int main(int argc, char** argv) {
  const uint64_t seed = argc > 1 ? std::strtoull(argv[1], nullptr, 10) : 4242;
  const auto ps = patterns(seed);
  // Wall-clock bound per detect(), host release build: a 1600x1304 frame of pure noise is the
  // worst case we know (~60-90 ms on one core). Sanitizer / qemu builds scale it.
  const double bound_ms = 400.0 * time_factor();
  const long long heap_budget = 512ll << 20;  // live heap during detect(), all buffers included
  for (int mode = 0; mode < 4; ++mode) {
    const int threads = 1 + mode % 2;
    DetectorConfig cfg;
    cfg.backend = DetectorBackend::Fast;
    cfg.pattern_fit = mode >= 2;
    std::printf("pattern_fit=%d\n", cfg.pattern_fit);
    cfg.threads = threads;
    Detector det(cfg);
    std::vector<Detection> out;
    out.reserve(4096);
    g_live = 0;
    g_peak = 0;
    g_track = true;
    for (int pass = 0; pass < 2; ++pass) {
      const long long allocs_before = g_count.load();
      for (const auto& p : ps) {
        const double t0 = now_ms();
        det.detect(p.img.view(), out);
        const double ms = now_ms() - t0;
        const auto& t = det.last_timings();
        if (pass == 0)
          std::printf("threads=%d %-20s %7.1f ms  points %8u  clusters %6u  quads %5u  dets %4zu  capped=%u\n", threads,
                      p.name.c_str(), ms, t.num_points, t.num_clusters, t.num_quads, out.size(), t.capped);
        CHECK_MSG(ms < bound_ms, "threads=%d %s: detect took %.1f ms (bound %.0f)", threads, p.name.c_str(), ms, bound_ms);
        if (!p.has_tags) CHECK_MSG(out.empty(), "threads=%d %s: %zu false positives (first id %d)", threads, p.name.c_str(), out.size(), out.empty() ? -1 : out[0].id);
        else CHECK_MSG(out.size() >= 100, "threads=%d %s: only %zu tags found", threads, p.name.c_str(), out.size());
      }
      if (pass == 1)
        CHECK_MSG(g_count.load() == allocs_before, "threads=%d: %lld allocations in the second adversarial pass", threads,
                  g_count.load() - allocs_before);
    }
    g_track = false;
    std::printf("threads=%d: peak live heap growth during adversarial passes %.1f MB (budget %lld MB)\n", threads,
                g_peak.load() / 1048576.0, heap_budget >> 20);
    CHECK(g_peak.load() < heap_budget);
  }
  TEST_MAIN_END();
}
