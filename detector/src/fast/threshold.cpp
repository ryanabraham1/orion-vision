// Adaptive threshold + run extraction + strip-local union-find, fused per horizontal strip so
// the strip's pixels, tile statistics and bitmasks stay in L1/L2.
#include <algorithm>

#include "fast/pipeline.h"

namespace hyperion::detail::fast {

void SegState::ensure(int w_, int h_) {
  w = w_;
  h = h_;
  words = (w + 63) / 64;
  const size_t nruns = static_cast<size_t>(w) * h;
  wbits.reserve_discard(static_cast<size_t>(words) * h);
  bbits.reserve_discard(static_cast<size_t>(words) * h);
  runs.reserve_discard(nruns);
  parent.reserve_discard(nruns);
  root.reserve_discard(nruns);
  size.reserve_discard(nruns);
  row_len.reserve_discard(static_cast<size_t>(h));
}

void ThreshScratch::ensure(int w) {
  const size_t tw = static_cast<size_t>(w / 4 + 1);
  for (int i = 0; i < 3; ++i) {
    mn[i].reserve_discard(tw);
    mx[i].reserve_discard(tw);
  }
  dmn.reserve_discard(tw);
  dmx.reserve_discard(tw);
  thr.reserve_discard(static_cast<size_t>(w));
  valid.reserve_discard(static_cast<size_t>(w));
  wr.reserve_discard(static_cast<size_t>(w));
  br.reserve_discard(static_cast<size_t>(w));
}

namespace {

inline uint32_t find(uint32_t* parent, uint32_t x) {
  while (parent[x] != x) {
    parent[x] = parent[parent[x]];  // path halving
    x = parent[x];
  }
  return x;
}

inline void unite(uint32_t* parent, uint32_t a, uint32_t b) {
  a = find(parent, a);
  b = find(parent, b);
  if (a == b) return;
  if (a < b) parent[b] = a;
  else parent[a] = b;
}

// Runs of set bits of a row mask -> [x0, x1) intervals.
int extract_runs(const uint64_t* bits, int words, int w, Run* out, uint16_t color) {
  int n = 0;
  uint64_t carry = 0;
  int start = -1;
  for (int i = 0; i < words; ++i) {
    const uint64_t m = bits[i];
    uint64_t t = m ^ ((m << 1) | carry);
    carry = m >> 63;
    while (t) {
      const int x = i * 64 + __builtin_ctzll(t);
      if (start < 0) {
        start = x;
      } else {
        out[n++] = Run{static_cast<uint16_t>(start | color), static_cast<uint16_t>(x)};
        start = -1;
      }
      t &= t - 1;
    }
  }
  if (start >= 0) out[n++] = Run{static_cast<uint16_t>(start | color), static_cast<uint16_t>(w)};
  return n;
}

}  // namespace

void union_rows(SegState& seg, int y) {
  const Run* P = seg.runs.data() + static_cast<size_t>(y - 1) * seg.w;
  const Run* C = seg.runs.data() + static_cast<size_t>(y) * seg.w;
  const int np = static_cast<int>(seg.row_len[y - 1]), nc = static_cast<int>(seg.row_len[y]);
  const uint32_t pb = static_cast<uint32_t>(y - 1) * seg.w, cb = static_cast<uint32_t>(y) * seg.w;
  uint32_t* parent = seg.parent.data();
  int j0 = 0;
  for (int i = 0; i < np; ++i) {
    const Run a = P[i];
    const int ax0 = a.x0(), ax1 = a.x1;
    while (j0 < nc && C[j0].x1 < ax0) ++j0;
    for (int j = j0; j < nc; ++j) {
      const Run c = C[j];
      const int cx0 = c.x0();
      if (cx0 > ax1) break;
      if (c.white() != a.white()) continue;
      // White: 8-connectivity (touching diagonally is enough). Black: 4-connectivity.
      if (!a.white() && !(ax0 < c.x1 && cx0 < ax1)) continue;
      unite(parent, pb + i, cb + j);
    }
  }
}

void threshold_and_label_strip(const Img& im, const Kernels& k, int min_wb_diff, int y0, int y1, SegState& seg,
                               ThreshScratch& ts) {
  const int w = im.w, h = im.h;
  const int tw = w / 4, th = h / 4;
  int slot_ty[3] = {-1, -1, -1};
  auto raw = [&](int ty, const uint8_t*& mn, const uint8_t*& mx) {
    const int s = ty % 3;
    if (slot_ty[s] != ty) {
      k.tile_minmax(im.buf + static_cast<ptrdiff_t>(ty) * 4 * im.stride, im.stride, tw, ts.mn[s].data(), ts.mx[s].data());
      slot_ty[s] = ty;
    }
    mn = ts.mn[s].data();
    mx = ts.mx[s].data();
  };

  int cur_ty = -1;
  bool cur_force = false;
  uint8_t* thr = ts.thr.data();
  uint8_t* valid = ts.valid.data();
  for (int y = y0; y < y1; ++y) {
    const int ty = std::min(y / 4, th - 1);
    const bool force = y >= th * 4;
    if (ty != cur_ty || force != cur_force) {
      const uint8_t *amn, *amx, *bmn, *bmx, *cmn, *cmx;
      raw(std::max(ty - 1, 0), amn, amx);
      raw(ty, bmn, bmx);
      raw(std::min(ty + 1, th - 1), cmn, cmx);
      // The ring may have evicted a row we hold a pointer to only if two of the three map to
      // the same slot, which happens only when they are equal rows (clamped) — still valid.
      k.dilate3(amn, bmn, cmn, tw, ts.dmn.data(), false);
      k.dilate3(amx, bmx, cmx, tw, ts.dmx.data(), true);
      const uint8_t* dmn = ts.dmn.data();
      const uint8_t* dmx = ts.dmx.data();
      for (int tx = 0; tx < tw; ++tx) {
        const int lo = dmn[tx], hi = dmx[tx];
        const uint8_t t = static_cast<uint8_t>(lo + (hi - lo) / 2);
        const uint8_t v = (force || hi - lo >= min_wb_diff) ? 0xFF : 0;
        const uint32_t t4 = t * 0x01010101u, v4 = v * 0x01010101u;
        std::memcpy(thr + 4 * tx, &t4, 4);
        std::memcpy(valid + 4 * tx, &v4, 4);
      }
      // Partial tile columns: last full tile's statistics, never "low contrast" (upstream).
      const int lo = dmn[tw - 1], hi = dmx[tw - 1];
      for (int x = tw * 4; x < w; ++x) {
        thr[x] = static_cast<uint8_t>(lo + (hi - lo) / 2);
        valid[x] = 0xFF;
      }
      cur_ty = ty;
      cur_force = force;
    }
    uint64_t* wb = seg.wbits.data() + static_cast<size_t>(y) * seg.words;
    uint64_t* bb = seg.bbits.data() + static_cast<size_t>(y) * seg.words;
    k.classify(im.buf + static_cast<ptrdiff_t>(y) * im.stride, thr, valid, w, wb, bb);

    // Runs of both classes, merged in x order.
    const int nw = extract_runs(wb, seg.words, w, ts.wr.data(), 0x8000);
    const int nb = extract_runs(bb, seg.words, w, ts.br.data(), 0);
    Run* out = seg.runs.data() + static_cast<size_t>(y) * w;
    const Run* W = ts.wr.data();
    const Run* B = ts.br.data();
    int i = 0, j = 0, n = 0;
    while (i < nw && j < nb) out[n++] = (W[i].x0() < B[j].x0()) ? W[i++] : B[j++];
    while (i < nw) out[n++] = W[i++];
    while (j < nb) out[n++] = B[j++];
    seg.row_len[y] = static_cast<uint32_t>(n);
    const uint32_t base = static_cast<uint32_t>(y) * w;
    uint32_t* parent = seg.parent.data() + base;
    uint32_t* size = seg.size.data() + base;
    for (int r = 0; r < n; ++r) {
      parent[r] = base + r;
      size[r] = 0;
    }
    if (y > y0) union_rows(seg, y);
  }
  // Compress so every run points directly at its strip-local root.
  uint32_t* parent = seg.parent.data();
  for (int y = y0; y < y1; ++y) {
    const uint32_t base = static_cast<uint32_t>(y) * w;
    for (uint32_t r = 0; r < seg.row_len[y]; ++r) parent[base + r] = find(parent, base + r);
  }
  (void)h;
}

void resolve_strip(SegState& seg, int y0, int y1) {
  const uint32_t* parent = seg.parent.data();
  uint32_t* root = seg.root.data();
  uint32_t* size = seg.size.data();
  for (int y = y0; y < y1; ++y) {
    const uint32_t base = static_cast<uint32_t>(y) * seg.w;
    const Run* R = seg.runs.data() + base;
    uint32_t last_root = ~0u, acc = 0;
    for (uint32_t r = 0; r < seg.row_len[y]; ++r) {
      uint32_t x = parent[base + r];
      while (parent[x] != x) x = parent[x];
      root[base + r] = x;
      const uint32_t len = static_cast<uint32_t>(R[r].x1 - R[r].x0());
      if (x == last_root) {
        acc += len;
      } else {
        if (last_root != ~0u) std::atomic_ref<uint32_t>(size[last_root]).fetch_add(acc, std::memory_order_relaxed);
        last_root = x;
        acc = len;
      }
    }
    if (last_root != ~0u) std::atomic_ref<uint32_t>(size[last_root]).fetch_add(acc, std::memory_order_relaxed);
  }
}

}  // namespace hyperion::detail::fast
