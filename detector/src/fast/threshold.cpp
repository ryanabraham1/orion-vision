// Adaptive threshold + run extraction + strip-local union-find, fused per horizontal strip so
// the strip's pixels, tile statistics and bitmasks stay in L1/L2.
#include <algorithm>
#include <cstring>

#include "fast/pipeline.h"

namespace orion::detail::fast {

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

void SegState::ensure_bbox() {
  const size_t nruns = static_cast<size_t>(w) * h;
  bx0.reserve_discard(nruns);
  bx1.reserve_discard(nruns);
  by0.reserve_discard(nruns);
  by1.reserve_discard(nruns);
}

void component_bboxes(SegState& seg) {
  const uint32_t* root = seg.root.data();
  uint16_t *X0 = seg.bx0.data(), *X1 = seg.bx1.data(), *Y0 = seg.by0.data(), *Y1 = seg.by1.data();
  for (int y = 0; y < seg.h; ++y) {
    const uint32_t base = static_cast<uint32_t>(y) * seg.w;
    for (uint32_t r = 0; r < seg.row_len[y]; ++r) {
      const uint32_t c = root[base + r];
      X0[c] = Y0[c] = 0xFFFF;
      X1[c] = Y1[c] = 0;
    }
  }
  for (int y = 0; y < seg.h; ++y) {
    const uint32_t base = static_cast<uint32_t>(y) * seg.w;
    const Run* R = seg.runs.data() + base;
    for (uint32_t r = 0; r < seg.row_len[y]; ++r) {
      const uint32_t c = root[base + r];
      X0[c] = std::min<uint16_t>(X0[c], static_cast<uint16_t>(R[r].x0()));
      X1[c] = std::max<uint16_t>(X1[c], static_cast<uint16_t>(R[r].x1 - 1));
      Y0[c] = std::min<uint16_t>(Y0[c], static_cast<uint16_t>(y));
      Y1[c] = std::max<uint16_t>(Y1[c], static_cast<uint16_t>(y));
    }
  }
}

namespace {
// Clear bits [a, b) of a row mask.
inline void clear_bits(uint64_t* m, int a, int b) {
  for (int x = a; x < b;) {
    const int wi = x >> 6, bi = x & 63, n = std::min(64 - bi, b - x);
    const uint64_t mask = (n == 64) ? ~uint64_t{0} : (((uint64_t{1} << n) - 1) << bi);
    m[wi] &= ~mask;
    x += n;
  }
}
}  // namespace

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

// Upstream's union-find (do_unionfind_line2) only visits pixels x in [1, w-2], linking each to
// its left, upper and (white only) upper-left / upper-right neighbours. Consequences at the
// left and right image columns, which we reproduce exactly (runs are split so that column 0
// and column w-1 are always single-pixel runs):
//  * column 0: (0,y) joins (1,y) if equal (left link from x=1); (0,y-1) joins (1,y) if both are
//    white (upper-left link from x=1). There is no vertical link inside column 0.
//  * column w-1: (w-1,y) is never linked to its own row or the row below. (w-1,y-1) joins
//    (w-2,y) only through the white upper-right link, which upstream skips when (w-2,y-1) is
//    white too (assuming the path through (w-2,y-1) -> (w-1,y-1), which does not exist).
// Everything between columns 1 and w-2 is plain 4- (black) / 8-connectivity (white); upstream's
// skipped links there are redundant.
void union_rows(SegState& seg, int y) {
  const int w = seg.w;
  const Run* P = seg.runs.data() + static_cast<size_t>(y - 1) * w;
  const Run* C = seg.runs.data() + static_cast<size_t>(y) * w;
  const int np = static_cast<int>(seg.row_len[y - 1]), nc = static_cast<int>(seg.row_len[y]);
  const uint32_t pb = static_cast<uint32_t>(y - 1) * w, cb = static_cast<uint32_t>(y) * w;
  uint32_t* parent = seg.parent.data();
  // Interior run ranges (excluding the column-0 / column-(w-1) single-pixel runs).
  const int pi0 = (np > 0 && P[0].x1 == 1) ? 1 : 0;
  const int pi1 = (np > pi0 && P[np - 1].x0() == w - 1) ? np - 1 : np;
  const int ci0 = (nc > 0 && C[0].x1 == 1) ? 1 : 0;
  const int ci1 = (nc > ci0 && C[nc - 1].x0() == w - 1) ? nc - 1 : nc;
  int j0 = ci0;
  for (int i = pi0; i < pi1; ++i) {
    const Run a = P[i];
    const int ax0 = a.x0(), ax1 = a.x1;
    while (j0 < ci1 && C[j0].x1 < ax0) ++j0;
    for (int j = j0; j < ci1; ++j) {
      const Run c = C[j];
      const int cx0 = c.x0();
      if (cx0 > ax1) break;
      if (c.white() != a.white()) continue;
      // White: 8-connectivity (touching diagonally is enough). Black: 4-connectivity.
      if (!a.white() && !(ax0 < c.x1 && cx0 < ax1)) continue;
      unite(parent, pb + i, cb + j);
    }
  }
  // (0,y-1) white -- (1,y) white.
  if (pi0 == 1 && P[0].white() && ci0 < ci1 && C[ci0].x0() == 1 && C[ci0].white()) unite(parent, pb, cb + ci0);
  // (w-1,y-1) white -- (w-2,y) white, unless (w-2,y-1) is white.
  if (pi1 == np - 1 && P[np - 1].white() && ci1 > ci0 && C[ci1 - 1].x1 == w - 1 && C[ci1 - 1].white() &&
      !(pi1 > pi0 && P[pi1 - 1].x1 == w - 1 && P[pi1 - 1].white()))
    unite(parent, pb + np - 1, cb + ci1 - 1);
}

void threshold_and_label_strip(const Img& im, const Kernels& k, int min_wb_diff, int y0, int y1, SegState& seg,
                               ThreshScratch& ts, bool fast_quads) {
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
    if (seg.band_t | seg.band_b | seg.band_l | seg.band_r) {  // exact window mode
      if (y < seg.band_t || y >= h - seg.band_b) {
        std::memset(wb, 0, sizeof(uint64_t) * static_cast<size_t>(seg.words));
        std::memset(bb, 0, sizeof(uint64_t) * static_cast<size_t>(seg.words));
      } else {
        clear_bits(wb, 0, seg.band_l);
        clear_bits(bb, 0, seg.band_l);
        clear_bits(wb, w - seg.band_r, w);
        clear_bits(bb, w - seg.band_r, w);
      }
    }

    Run* out = seg.runs.data() + static_cast<size_t>(y) * w;
    int n = 0;
    if (fast_quads) {
      // Both classes share transition positions. Close the previous run
      // and open the next in a single pass, skipping invalid gaps.
      uint64_t wc = 0, bc = 0;
      for (int i = 0; i < seg.words; ++i) {
        const uint64_t white = wb[i], black = bb[i];
        const uint64_t prev_w = (white << 1) | wc, prev_b = (black << 1) | bc;
        uint64_t changes = (white ^ prev_w) | (black ^ prev_b);
        wc = white >> 63;
        bc = black >> 63;
        while (changes) {
          const int bit = __builtin_ctzll(changes);
          const int x = 64 * i + bit;
          if (((prev_w | prev_b) >> bit) & 1) out[n - 1].x1 = static_cast<uint16_t>(x);
          if (((white | black) >> bit) & 1)
            out[n++].x0c = static_cast<uint16_t>(x | (((white >> bit) & 1) << 15));
          changes &= changes - 1;
        }
      }
      if (wc | bc) out[n - 1].x1 = static_cast<uint16_t>(w);
    } else {
      // Runs of both classes, merged in x order.
      const int nw = extract_runs(wb, seg.words, w, ts.wr.data(), 0x8000);
      const int nb = extract_runs(bb, seg.words, w, ts.br.data(), 0);
      const Run* W = ts.wr.data();
      const Run* B = ts.br.data();
      int i = 0, j = 0;
      while (i < nw && j < nb) out[n++] = (W[i].x0() < B[j].x0()) ? W[i++] : B[j++];
      while (i < nw) out[n++] = W[i++];
      while (j < nb) out[n++] = B[j++];
    }
    // Columns 0 and w-1 become single-pixel runs (upstream border connectivity, see union_rows).
    // Splitting a run longer than one pixel never exceeds the w-entry row capacity.
    if (n > 0 && out[n - 1].x1 == w && out[n - 1].x0() < w - 1) {
      out[n] = Run{static_cast<uint16_t>((w - 1) | (out[n - 1].x0c & 0x8000)), static_cast<uint16_t>(w)};
      out[n - 1].x1 = static_cast<uint16_t>(w - 1);
      ++n;
    }
    if (n > 0 && out[0].x0() == 0 && out[0].x1 > 1) {
      std::memmove(out + 1, out, static_cast<size_t>(n) * sizeof(Run));
      out[0] = Run{out[1].x0c, 1};
      out[1].x0c = static_cast<uint16_t>(1 | (out[1].x0c & 0x8000));
      ++n;
    }
    seg.row_len[y] = static_cast<uint32_t>(n);
    const uint32_t base = static_cast<uint32_t>(y) * w;
    uint32_t* parent = seg.parent.data() + base;
    uint32_t* size = seg.size.data() + base;
    for (int r = 0; r < n; ++r) {
      parent[r] = base + r;
      size[r] = 0;
    }
    // (0,y) -- (1,y): the only link of column 0 within a row.
    if (n > 1 && out[0].x1 == 1 && out[1].x0() == 1 && out[0].white() == out[1].white()) parent[1] = base;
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
        if (last_root != ~0u) __atomic_fetch_add(&size[last_root], acc, __ATOMIC_RELAXED);
        last_root = x;
        acc = len;
      }
    }
    if (last_root != ~0u) __atomic_fetch_add(&size[last_root], acc, __ATOMIC_RELAXED);
  }
}

}  // namespace orion::detail::fast
