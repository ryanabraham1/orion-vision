// API robustness: configuration changes between frames, image-size changes, widths that are not
// multiples of 16 (or of 4), stride > width, unaligned data pointers, and guard pages proving
// the detector never reads more than the contracted 64 bytes past the last pixel (nor anything
// before the first).
//
// Every variant must give results bit-identical to a freshly constructed detector with the same
// configuration on a tightly packed copy of the same pixels.
#include <sys/mman.h>
#include <unistd.h>

#include "check.h"
#include "robust_util.h"

using namespace orion;
using namespace orion::robust;

namespace {

// Pixels copied into an arbitrary layout: `offset` bytes past a 64-byte aligned base, `stride`.
struct Layout {
  std::vector<uint8_t> storage;
  ImageU8 view;
};
Layout relayout(const synth::Gray8& src, int stride, int offset) {
  Layout l;
  l.storage.assign(static_cast<size_t>(stride) * src.height + 64 + offset + 128, 0xA5);
  uint8_t* base = l.storage.data();
  base += (64 - reinterpret_cast<uintptr_t>(base) % 64) % 64;
  base += offset;
  for (int y = 0; y < src.height; ++y) std::memcpy(base + static_cast<size_t>(y) * stride, src.row(y), static_cast<size_t>(src.width));
  l.view = ImageU8{base, src.width, src.height, stride};
  return l;
}

// Image placed so that exactly `slack` readable bytes follow the last pixel, then a PROT_NONE
// page; a PROT_NONE page also precedes the first row.
struct Guarded {
  uint8_t* map = nullptr;
  size_t map_len = 0;
  ImageU8 view;
  Guarded(const synth::Gray8& src, int stride, int slack) {
    const size_t pg = static_cast<size_t>(sysconf(_SC_PAGESIZE));
    const size_t need = static_cast<size_t>(stride) * (src.height - 1) + src.width + slack;
    const size_t body = (need + pg - 1) / pg * pg;
    map_len = body + 2 * pg;
    map = static_cast<uint8_t*>(mmap(nullptr, map_len, PROT_READ | PROT_WRITE, MAP_PRIVATE | MAP_ANONYMOUS, -1, 0));
    if (map == MAP_FAILED) {
      map = nullptr;
      return;
    }
    uint8_t* data = map + pg + (body - need);
    for (int y = 0; y < src.height; ++y)
      std::memcpy(data + static_cast<size_t>(y) * stride, src.row(y), static_cast<size_t>(src.width));
    mprotect(map, pg, PROT_NONE);
    mprotect(map + pg + body, pg, PROT_NONE);
    view = ImageU8{data, src.width, src.height, stride};
  }
  ~Guarded() {
    if (map) munmap(map, map_len);
  }
};

std::vector<Detection> fresh(const DetectorConfig& cfg, const ImageU8& v) {
  Detector d(cfg);
  std::vector<Detection> out;
  d.detect(v, out);
  return out;
}

synth::Gray8 scene(uint64_t seed, int w, int h) {
  SceneParams sp;
  sp.width = w;
  sp.height = h;
  sp.max_side = std::min(160.0, std::min(w, h) / 3.0);
  sp.min_side = std::min(sp.min_side, sp.max_side * 0.8);
  return random_scene(seed, sp).img;
}

}  // namespace

int main() {
  for (bool pattern_fit : {false, true}) {
  DetectorConfig base;
  base.backend = DetectorBackend::Fast;
  base.pattern_fit = pattern_fit;

  // 1. Odd sizes, unaligned pointers, stride > width, guard pages (both backends).
  const int sizes[][2] = {{1600, 1200}, {1601, 1201}, {1599, 1304}, {723, 491}, {640, 480}, {97, 61}, {33, 1000}, {1000, 33}};
  int nvar = 0;
  for (auto be : {DetectorBackend::Fast, DetectorBackend::Reference}) {
    if (pattern_fit && be == DetectorBackend::Reference) continue;
    DetectorConfig cfg = base;
    cfg.backend = be;
    for (int t : {1, 3}) {
      cfg.threads = t;
      for (auto& sz : sizes) {
        if (be == DetectorBackend::Reference && t != 1) continue;
        const synth::Gray8 img = scene(1000 + sz[0] * 7 + sz[1], sz[0], sz[1]);
        const Layout packed = relayout(img, img.width, 0);
        const auto want = fresh(cfg, packed.view);
        Detector det(cfg);
        std::vector<Detection> out;
        for (int offset : {0, 1, 3, 7, 13}) {
          for (int extra : {0, 1, 16, 64, 333}) {
            const Layout l = relayout(img, img.width + extra, offset);
            det.detect(l.view, out);
            CHECK_MSG(same_dets(out, want), "%s t=%d %dx%d offset %d stride +%d: results differ (%zu vs %zu)",
                      det.backend_name(), t, sz[0], sz[1], offset, extra, out.size(), want.size());
            ++nvar;
          }
        }
        // Guard pages: 64 bytes of slack is the contract; the fast backend needs none.
        for (int slack : {64, 0}) {
          if (slack == 0 && be != DetectorBackend::Fast) continue;
          for (int extra : {0, 5}) {
            Guarded g(img, img.width + extra, slack);
            CHECK(g.map != nullptr);
            if (!g.map) continue;
            det.detect(g.view, out);  // SIGSEGV here = over-read beyond `slack` (or under-read)
            CHECK_MSG(same_dets(out, want), "%s %dx%d guard slack %d stride +%d: results differ", det.backend_name(),
                      sz[0], sz[1], slack, extra);
            ++nvar;
          }
        }
      }
    }
  }
  std::printf("layout/size/guard-page variants: %d, all identical\n", nvar);

  // 2. Size changes between frames on one detector instance.
  {
    Detector det(base);
    std::vector<Detection> out;
    const int seq[][2] = {{1600, 1200}, {640, 480}, {1601, 1203}, {320, 240}, {1600, 1304}, {97, 61}, {1600, 1200}};
    for (int rep = 0; rep < 2; ++rep)
      for (auto& sz : seq) {
        const synth::Gray8 img = scene(500 + sz[0] + sz[1], sz[0], sz[1]);
        det.detect(img.view(), out);
        CHECK_MSG(same_dets(out, fresh(base, img.view())), "size change to %dx%d: results differ", sz[0], sz[1]);
      }
  }

  // 3. Configuration changes between frames (set_config), compared to fresh detectors.
  {
    std::vector<DetectorConfig> cfgs;
    for (int i = 0; i < 12; ++i) {
      DetectorConfig c = base;
      c.threads = 1 + i % 4;
      if (pattern_fit) c.pattern_fit = i % 3 != 2;
      c.quad_decimate = (i % 5 == 3) ? 2.0f : 1.0f;
      c.refine_edges = i % 3 != 1;
      c.subpixel_refine = i % 2 == 0;
      c.max_hamming = i % 3;
      c.min_decision_margin = (i % 4 == 2) ? 50.f : 30.f;
      c.contrast_floor_from_margin = i % 6 != 5;
      c.quad_sigma = (i % 7 == 4) ? 0.8f : 0.0f;
      if (i % 5 == 1) c.allowed_ids = {1, 2, 3, 100, 200, 300};
      if (i == 7) c.family = TagFamily::Tag16h5;
      cfgs.push_back(c);
    }
    Detector det(base);
    std::vector<Detection> out;
    int checks = 0;
    for (int f = 0; f < 36; ++f) {
      const synth::Gray8 img = scene(9000 + f, (f % 3) ? 800 : 1600, (f % 3) ? 600 : 1200);
      const DetectorConfig& c = cfgs[(f * 5) % cfgs.size()];
      det.set_config(c);
      det.detect(img.view(), out);
      CHECK_MSG(same_dets(out, fresh(c, img.view())), "config %zu on frame %d: results differ", (f * 5) % cfgs.size(), f);
      ++checks;
    }
    std::printf("config-change frames: %d, all identical to fresh detectors\n", checks);
  }

  // 4. Invalid inputs never crash.
  {
    Detector det(base);
    std::vector<Detection> out;
    std::vector<uint8_t> buf(64 * 64 + 64, 128);
    CHECK(det.detect(ImageU8{buf.data(), 64, 64, 63}, out) == 0);  // stride < width: rejected
    CHECK(det.detect(ImageU8{buf.data(), -5, 64, 64}, out) == 0);
    CHECK(det.detect(ImageU8{buf.data(), 64, -1, 64}, out) == 0);
    Roi bad[3] = {{-100, -100, 5000, 5000}, {50, 50, 10, 10}, {0, 0, 0, 0}};
    det.detect(ImageU8{buf.data(), 64, 64, 64}, bad, 3, out);
    CHECK(out.empty());
  }
  }
  TEST_MAIN_END();
}
