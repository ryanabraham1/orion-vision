// Boundary points between large white and black components (upstream gradient_clusters()),
// generated per pair of overlapping runs instead of per pixel: horizontal neighbours come from
// adjacent runs in a row, vertical/diagonal neighbours from overlapping runs in consecutive rows,
// so the work is proportional to the number of runs plus the number of emitted points.
#include <algorithm>

#include "fast/pipeline.h"

namespace orion::detail::fast {

void PairMap::reset() {
  if (cap == 0) {
    cap = 1024;
    slots.reserve_discard(cap);
    for (size_t i = 0; i < cap; ++i) slots[i].gen = 0;
  }
  ++gen;
  if (gen == 0) {  // wrapped: clear stamps
    for (size_t i = 0; i < cap; ++i) slots[i].gen = 0;
    gen = 1;
  }
  used = 0;
}

void PairMap::ensure_capacity(size_t c) {
  if (c <= cap) return;
  slots.reserve_discard(c);
  cap = c;
  for (size_t i = 0; i < cap; ++i) slots[i].gen = 0;
  if (gen == 0) gen = 1;  // keep stamps distinct from the cleared slots
  used = 0;
}

namespace {
inline size_t hash_key(uint64_t k) {
  k ^= k >> 31;
  k *= 0x7fb5d329728ea185ull;
  k ^= k >> 27;
  return static_cast<size_t>(k);
}
}  // namespace

void PairMap::grow() {
  // Rehash live entries into a table twice the size (allocation only during warm-up).
  const size_t old_cap = cap;
  Buf<Slot> old(std::move(slots));
  cap = old_cap * 2;
  slots.reserve_discard(cap);
  for (size_t i = 0; i < cap; ++i) slots[i].gen = 0;
  const uint32_t g = gen;
  for (size_t i = 0; i < old_cap; ++i) {
    if (old[i].gen != g) continue;
    for (size_t b = hash_key(old[i].key) & (cap - 1);; b = (b + 1) & (cap - 1)) {
      if (slots[b].gen != g) {
        slots[b] = old[i];
        break;
      }
    }
  }
}

uint32_t PairMap::find_or_insert(uint64_t key, uint32_t next, bool& inserted) {
  if (2 * (used + 1) > cap) grow();
  for (size_t b = hash_key(key) & (cap - 1);; b = (b + 1) & (cap - 1)) {
    Slot& s = slots[b];
    if (s.gen != gen) {
      s.key = key;
      s.val = next;
      s.gen = gen;
      ++used;
      inserted = true;
      return next;
    }
    if (s.key == key) {
      inserted = false;
      return s.val;
    }
  }
}

namespace {

template <bool Spans>
struct Emitter {
  PairMap& map;
  StripPoints& out;
  size_t max_points;
  uint64_t last_key = ~uint64_t{0};
  uint32_t last_c = 0;
  bool overflow = false;

  // always_inline: clang (aarch64 build) otherwise emits real calls here, ~9 M instructions per
  // clutter frame of call overhead on the A76 (qemu instruction count).
  __attribute__((always_inline)) uint32_t cluster(uint32_t ra, uint32_t rb) {
    const uint64_t key = ra < rb ? (static_cast<uint64_t>(rb) << 32) | ra : (static_cast<uint64_t>(ra) << 32) | rb;
    if (key == last_key) return last_c;
    bool ins;
    const uint32_t c = map.find_or_insert(key, static_cast<uint32_t>(out.keys.size()), ins);
    if (ins) {
      out.keys.push(key);
      out.counts.push(0);
    }
    last_key = key;
    last_c = c;
    return c;
  }
  // Append `n` points (x = x0 + 2k, k < n) with constant y and gradient.
  __attribute__((always_inline)) void emit(uint32_t c, int hx0, int hy, int n, int gx, int gy) {
    if (n <= 0) return;
    if (out.point_count + n > max_points) {
      overflow = true;
      return;
    }
    if constexpr (Spans) {
      // Defer expansion until the global cluster has passed the size filters.
      out.pts.push(EPt{c, Pt{static_cast<uint16_t>(hx0), static_cast<uint16_t>(hy),
                             static_cast<int8_t>(gx), static_cast<int8_t>(gy)}, static_cast<uint16_t>(n)});
    } else {
      EPt* p = out.pts.grow(static_cast<size_t>(n));
      for (int k = 0; k < n; ++k) p[k] = EPt{c, Pt{static_cast<uint16_t>(hx0 + 2 * k), static_cast<uint16_t>(hy),
                                                   static_cast<int8_t>(gx), static_cast<int8_t>(gy)}, 1};
    }
    out.point_count += n;
    out.counts[c] += static_cast<uint32_t>(n);
  }
};

}  // namespace

template <bool Spans>
static bool emit_strip(const SegState& seg, int y0, int y1, PairMap& map, StripPoints& out, size_t max_points) {
  const int w = seg.w, h = seg.h;
  map.reset();
  out.clear();
  Emitter<Spans> em{map, out, max_points};
  const uint32_t* size = seg.size.data();
  const uint32_t* root = seg.root.data();
  constexpr uint32_t kBig = 25;  // upstream: components of < 25 pixels produce no boundary points
  const int xlo = 1, xhi = w - 2;  // upstream scans x in [1, w-2]
  y0 = std::max(y0, 1);
  y1 = std::min(y1, h - 1);  // pixel rows y in [1, h-2]
  for (int y = y0; y < y1 && !em.overflow; ++y) {
    const uint32_t ab = static_cast<uint32_t>(y) * w, bb = static_cast<uint32_t>(y + 1) * w;
    const Run* A = seg.runs.data() + ab;
    const Run* B = seg.runs.data() + bb;
    const int na = static_cast<int>(seg.row_len[y]), nb = static_cast<int>(seg.row_len[y + 1]);
    auto big_a = [&](int i) { return size[root[ab + i]] >= kBig; };
    auto big_b = [&](int j) { return size[root[bb + j]] >= kBig; };
    int j0 = 0;
    for (int i = 0; i < na; ++i) {
      const Run a = A[i];
      const int ax0 = a.x0(), ax1 = a.x1;
      const bool abig = big_a(i);
      const int va = a.white() ? 255 : 0;
      // (1, 0): right neighbour is the next run if adjacent.
      if (abig && i + 1 < na && A[i + 1].x0() == ax1 && A[i + 1].white() != a.white() && big_a(i + 1)) {
        const int x = ax1 - 1;
        if (x >= xlo && x <= xhi) {
          const int g = (A[i + 1].white() ? 255 : 0) - va > 0 ? 1 : -1;
          em.emit(em.cluster(root[ab + i], root[ab + i + 1]), 2 * x + 1, 2 * y, 1, g, 0);
        }
      }
      while (j0 < nb && B[j0].x1 < ax0) ++j0;
      if (!abig) continue;
      for (int j = j0; j < nb; ++j) {
        const Run b = B[j];
        const int bx0 = b.x0(), bx1 = b.x1;
        if (bx0 > ax1) break;
        if (b.white() == a.white() || !big_b(j)) continue;
        const int g = (b.white() ? 255 : 0) - va > 0 ? 1 : -1;  // sign of (v1 - v0)
        const uint32_t c = em.cluster(root[ab + i], root[bb + j]);
        // (0, 1): x in a and x in b.
        {
          const int lo = std::max({ax0, bx0, xlo}), hi = std::min({ax1, bx1, xhi + 1});
          em.emit(c, 2 * lo, 2 * y + 1, hi - lo, 0, g);
        }
        // (-1, 1): x in a, x-1 in b. Upstream skips it when (1, 1) was emitted at x-1
        // ("connected_last"), which for x-1 in a and x in b is always the case, except at the
        // first scanned column (x-1 = 0 is never scanned); so only x == a.x0, x == b.x1 and
        // x == xlo can survive, and need an explicit check.
        {
          const int lo = std::max({ax0, bx0 + 1, xlo}), hi = std::min({ax1, bx1 + 1, xhi + 1});
          const int cand[3] = {ax0, bx1, xlo};
          for (int ci = 0; ci < 3; ++ci) {
            const int x = cand[ci];
            if (x < lo || x >= hi) continue;
            if ((ci >= 1 && x == cand[0]) || (ci == 2 && x == cand[1])) continue;  // duplicate
            const bool xm1_in_a = x - 1 >= ax0;
            const bool x_in_b = x < bx1;
            if (xm1_in_a && x_in_b && x - 1 >= xlo) continue;  // (1,1) at x-1 was emitted (same pair)
            // Was (1, 1) emitted at x-1? Needs x-1 >= 1, pixel (x-1, y) big & known and pixel
            // (x, y+1) big & known & of the opposite class.
            bool skip = false;
            if (x - 1 >= xlo) {
              int pc = -1;  // class of (x-1, y): 1 white, 0 black, -1 unknown/small
              if (xm1_in_a) pc = a.white();
              else if (i > 0 && A[i - 1].x1 == ax0 && big_a(i - 1)) pc = A[i - 1].white();
              int qc = -1;  // class of (x, y+1)
              if (x_in_b) qc = big_b(j) ? b.white() : -1;
              else if (j + 1 < nb && B[j + 1].x0() == bx1 && big_b(j + 1)) qc = B[j + 1].white();
              skip = pc >= 0 && qc >= 0 && pc != qc;
            }
            if (!skip) em.emit(c, 2 * x - 1, 2 * y + 1, 1, -g, g);
          }
        }
        // (1, 1): x in a, x+1 in b.
        {
          const int lo = std::max({ax0, bx0 - 1, xlo}), hi = std::min({ax1, bx1 - 1, xhi + 1});
          em.emit(c, 2 * lo + 1, 2 * y + 1, hi - lo, g, g);
        }
      }
    }
  }
  return !em.overflow;
}

bool boundary_points_strip(const SegState& seg, int y0, int y1, PairMap& map, StripPoints& out,
                           size_t max_points, bool fast_quads) {
  return fast_quads ? emit_strip<true>(seg, y0, y1, map, out, max_points)
                    : emit_strip<false>(seg, y0, y1, map, out, max_points);
}

}  // namespace orion::detail::fast
