// Quad fitting: upstream AprilTag 3 fit_quad() semantics (angle sort, cumulative line-fit moments,
// error maxima, best 4-segment partition), re-implemented without allocations. The maths,
// floating-point types AND the order of every accumulation follow upstream exactly, so the quads
// are bit-identical to the reference backend's:
//  - points are first put into upstream's order (raster scan of the pixel each point came from,
//    then upstream's neighbour order (1,0), (0,1), (-1,1), (1,1)); our boundary-point pass emits
//    them per run pair, i.e. sorted by row but not within a row;
//  - the polarity dot product is accumulated in float in that order, as upstream;
//  - the angle sort reproduces upstream's ptsort() (sorting networks for <= 5 points, merge sort
//    that takes the right half first on equal keys) WITHOUT running it: a stable radix sort on
//    the float key, then each group of equal keys is put in the order ptsort would give it. That
//    order depends only on the points' upstream positions and the recursion structure, so it is
//    computed directly (see leaf_block()). Ties are common: upstream adds quadrant offsets of
//    2^17..2^18 to the key, which quantises it to 1/64..1/32, and large tags have long tie runs.
//    Getting them in a different order changed the cumulative moments and, on marginal clusters
//    (large occluded / blurred tags), the maxima decisions: that was the source of the remaining
//    fast-vs-reference tag-set differences (docs/DESIGN.md §2).
#include <algorithm>
#include <cmath>
#include <cstring>

#include "detmath.h"
#include "fast/fast_internal.h"

namespace orion::detail::fast {

void QuadScratch::ensure(size_t n) {
  if (seg.capacity() == 0) {
    seg.reserve_discard(static_cast<size_t>(kMaxMaxima) * kMaxMaxima);
    seg_stamp.reserve_discard(static_cast<size_t>(kMaxMaxima) * kMaxMaxima);
    std::memset(seg_stamp.data(), 0, sizeof(uint32_t) * kMaxMaxima * kMaxMaxima);
    seg_gen = 0;
  }
  if (pts.capacity() >= n) return;
  pts.reserve_discard(n);
  ord.reserve_discard(n);
  blk.reserve_discard(n);
  ord_tmp.reserve_discard(n);
  tmp.reserve_discard(n);
  slope.reserve_discard(n);
  slope_tmp.reserve_discard(n);
  idx.reserve_discard(n);
  idx_tmp.reserve_discard(n);
  lfps.reserve_discard(n);
  errs.reserve_discard(n);
  errs_tmp.reserve_discard(n);
  maxima.reserve_discard(n);
  maxima_errs.reserve_discard(n);
  maxima_errs_sorted.reserve_discard(n);
}

namespace {

// Upstream fit_line(), including its float sqrt quirks.
inline void fit_line(const LineFitPt* lfps, int sz, int i0, int i1, double* lineparm, double* err, double* mse) {
  double Mx, My, Mxx, Myy, Mxy, W;
  int N;
  if (i0 < i1) {
    N = i1 - i0 + 1;
    Mx = lfps[i1].Mx;
    My = lfps[i1].My;
    Mxx = lfps[i1].Mxx;
    Mxy = lfps[i1].Mxy;
    Myy = lfps[i1].Myy;
    W = lfps[i1].W;
    if (i0 > 0) {
      Mx -= lfps[i0 - 1].Mx;
      My -= lfps[i0 - 1].My;
      Mxx -= lfps[i0 - 1].Mxx;
      Mxy -= lfps[i0 - 1].Mxy;
      Myy -= lfps[i0 - 1].Myy;
      W -= lfps[i0 - 1].W;
    }
  } else {
    Mx = lfps[sz - 1].Mx - lfps[i0 - 1].Mx;
    My = lfps[sz - 1].My - lfps[i0 - 1].My;
    Mxx = lfps[sz - 1].Mxx - lfps[i0 - 1].Mxx;
    Mxy = lfps[sz - 1].Mxy - lfps[i0 - 1].Mxy;
    Myy = lfps[sz - 1].Myy - lfps[i0 - 1].Myy;
    W = lfps[sz - 1].W - lfps[i0 - 1].W;
    Mx += lfps[i1].Mx;
    My += lfps[i1].My;
    Mxx += lfps[i1].Mxx;
    Mxy += lfps[i1].Mxy;
    Myy += lfps[i1].Myy;
    W += lfps[i1].W;
    N = sz - i0 + i1 + 1;
  }
  const double Ex = Mx / W, Ey = My / W;
  const double Cxx = Mxx / W - Ex * Ex;
  const double Cxy = Mxy / W - Ex * Ey;
  const double Cyy = Myy / W - Ey * Ey;
  const double eig_small = 0.5 * (Cxx + Cyy - sqrtf(static_cast<float>((Cxx - Cyy) * (Cxx - Cyy) + 4 * Cxy * Cxy)));
  if (lineparm) {
    lineparm[0] = Ex;
    lineparm[1] = Ey;
    const double eig = 0.5 * (Cxx + Cyy + sqrtf(static_cast<float>((Cxx - Cyy) * (Cxx - Cyy) + 4 * Cxy * Cxy)));
    const double nx1 = Cxx - eig, ny1 = Cxy, M1 = nx1 * nx1 + ny1 * ny1;
    const double nx2 = Cxy, ny2 = Cyy - eig, M2 = nx2 * nx2 + ny2 * ny2;
    double nx, ny, M;
    if (M1 > M2) {
      nx = nx1; ny = ny1; M = M1;
    } else {
      nx = nx2; ny = ny2; M = M2;
    }
    const double length = sqrtf(static_cast<float>(M));
    if (std::fabs(length) < 1e-12) {
      lineparm[2] = lineparm[3] = 0;
    } else {
      lineparm[2] = nx / length;
      lineparm[3] = ny / length;
    }
  }
  if (err) *err = N * eig_small;
  if (mse) *mse = eig_small;
}

inline uint32_t float_key(float f) {
  uint32_t u;
  std::memcpy(&u, &f, 4);
  return (u & 0x80000000u) ? ~u : (u | 0x80000000u);
}

// --- upstream point order ---------------------------------------------------------------------
// Upstream position key of a boundary point: origin pixel (x, y) in raster order, then the
// neighbour direction in upstream's DO_CONN order. Point (px, py) = (2x + dx, 2y + dy).
inline uint32_t upstream_key(const Pt& p) {
  // dir: (1,0) y even; (0,1) y odd, x even; (-1,1) both odd, gx != gy; (1,1) both odd, gx == gy.
  const uint32_t yo = p.y & 1u, xo = p.x & 1u;
  const uint32_t dir = yo * (1u + xo * (1u + static_cast<uint32_t>(p.gx == p.gy)));
  const uint32_t ox = (p.x >> 1) + static_cast<uint32_t>(dir == 2), oy = p.y >> 1;
  return (oy << 15 | ox) << 2 | dir;  // ox < 2^15 (width <= 32767), oy < 2^15
}

// Reorder pts[0..n) into upstream order. Our points arrive sorted by origin row; within a row a
// cluster's points form a few ascending sequences (one per neighbour direction and run pair), so
// each row group is put in order by merging its natural ascending runs (stable, no comparisons
// across rows). Falls back to merging the whole array if the row order is ever broken.
void to_upstream_order(Pt* pts, int n, QuadScratch& s) {
  uint32_t* key = s.idx.data();
  bool rows_sorted = true;
  for (int i = 0; i < n; ++i) {
    key[i] = upstream_key(pts[i]);
    if (i > 0 && (key[i] >> 17) < (key[i - 1] >> 17)) rows_sorted = false;
  }
  uint32_t* tk = s.ord_tmp.data();
  Pt* tp = s.tmp.data();
  // Merge sort of [a, b) by natural runs (bottom-up, ping-pong through tk / tp).
  auto sort_range = [&](int a, int b) {
    for (;;) {
      // one pass: merge pairs of adjacent natural runs from (key, pts) into (tk, tp)
      int i = a, runs = 0;
      while (i < b) {
        int m = i + 1;
        while (m < b && key[m - 1] < key[m]) ++m;
        int e = m;
        if (m < b) {
          ++e;
          while (e < b && key[e - 1] < key[e]) ++e;
        }
        ++runs;
        int x = i, y = m, o = i;
        while (x < m && y < e) {
          if (key[y] < key[x]) {
            tk[o] = key[y];
            tp[o++] = pts[y++];
          } else {
            tk[o] = key[x];
            tp[o++] = pts[x++];
          }
        }
        while (x < m) {
          tk[o] = key[x];
          tp[o++] = pts[x++];
        }
        while (y < e) {
          tk[o] = key[y];
          tp[o++] = pts[y++];
        }
        i = e;
      }
      std::memcpy(key + a, tk + a, sizeof(uint32_t) * static_cast<size_t>(b - a));
      std::memcpy(pts + a, tp + a, sizeof(Pt) * static_cast<size_t>(b - a));
      if (runs <= 1) return;
    }
  };
  auto sorted = [&](int a, int b) {
    for (int i = a + 1; i < b; ++i)
      if (key[i] < key[i - 1]) return false;
    return true;
  };
  if (!rows_sorted) {
    if (!sorted(0, n)) sort_range(0, n);
    return;
  }
  int g0 = 0;
  for (int i = 1; i <= n; ++i)
    if (i == n || (key[i] >> 17) != (key[g0] >> 17)) {
      if (i - g0 > 1 && !sorted(g0, i)) sort_range(g0, i);
      g0 = i;
    }
}

// --- upstream ptsort() order --------------------------------------------------------------------

// Position of element `want` after upstream's sorting network for a block of n <= 5 elements
// (indices lo..lo+n-1, keys slope[]); equal keys are never swapped (MAYBE_SWAP uses > 0).
inline int network_pos(const float* slope, int lo, int n, int want) {
  int id[5];
  for (int i = 0; i < n; ++i) id[i] = lo + i;
  auto sw = [&](int a, int b) {
    if (slope[id[a]] - slope[id[b]] > 0) std::swap(id[a], id[b]);
  };
  switch (n) {
    case 2: sw(0, 1); break;
    case 3: sw(0, 1); sw(1, 2); sw(0, 1); break;
    case 4: sw(0, 1); sw(2, 3); sw(0, 2); sw(1, 3); sw(1, 2); break;
    case 5: sw(0, 1); sw(3, 4); sw(1, 2); sw(0, 1); sw(0, 3); sw(2, 4); sw(1, 2); sw(2, 3); sw(1, 2); break;
    default: break;
  }
  for (int i = 0; i < n; ++i)
    if (id[i] == want) return i;
  return 0;
}

// Upstream's ptsort(pts, sz) recursion: blocks of <= 5 elements are sorted by networks, larger
// ranges split n/2 | n - n/2 and are merged; on equal keys MERGE takes the right half first and is
// otherwise order-preserving. So among equal keys, elements of different leaf blocks come out in
// DESCENDING block order, and elements of the same block in the order the network leaves them.
// fill_leaf_blocks() writes, for every position, (block start << 3) | block size.
inline void fill_leaf_blocks(int sz, uint32_t* blk) {
  int stk_lo[64], stk_n[64], top = 0;
  stk_lo[top] = 0;
  stk_n[top++] = sz;
  while (top > 0) {
    --top;
    const int lo = stk_lo[top], n = stk_n[top];
    if (n <= 5) {
      for (int i = 0; i < n; ++i) blk[lo + i] = static_cast<uint32_t>(lo) << 3 | static_cast<uint32_t>(n);
      continue;
    }
    const int asz = n / 2;
    stk_lo[top] = lo + asz;
    stk_n[top++] = n - asz;
    stk_lo[top] = lo;
    stk_n[top++] = asz;
  }
}

// Sort pts by slope in exactly the order of upstream's ptsort. `slope` is indexed by the current
// (upstream) position and is left unchanged.
void sort_by_slope(Pt* pts, const float* slope, int n, QuadScratch& s) {
  uint32_t* key = s.idx.data();
  uint32_t* key2 = s.idx_tmp.data();
  uint32_t* id = s.ord.data();
  uint32_t* id2 = s.ord_tmp.data();
  for (int i = 0; i < n; ++i) {
    key[i] = float_key(slope[i]);
    id[i] = static_cast<uint32_t>(i);
  }
  if (n < 48) {  // stable insertion sort
    for (int i = 1; i < n; ++i) {
      const uint32_t k = key[i], v = id[i];
      int j = i - 1;
      while (j >= 0 && key[j] > k) {
        key[j + 1] = key[j];
        id[j + 1] = id[j];
        --j;
      }
      key[j + 1] = k;
      id[j + 1] = v;
    }
  } else {  // stable LSD radix sort, 8-bit digits; passes with a constant digit are skipped
    uint32_t cnt[4][256];
    std::memset(cnt, 0, sizeof cnt);
    for (int i = 0; i < n; ++i) {
      const uint32_t k = key[i];
      ++cnt[0][k & 255];
      ++cnt[1][(k >> 8) & 255];
      ++cnt[2][(k >> 16) & 255];
      ++cnt[3][k >> 24];
    }
    for (int pass = 0; pass < 4; ++pass) {
      uint32_t* c = cnt[pass];
      if (c[(key[0] >> (8 * pass)) & 255] == static_cast<uint32_t>(n)) continue;
      const int shift = 8 * pass;
      uint32_t sum = 0;
      for (int b = 0; b < 256; ++b) {
        const uint32_t v = c[b];
        c[b] = sum;
        sum += v;
      }
      for (int i = 0; i < n; ++i) {
        const uint32_t d = c[(key[i] >> shift) & 255]++;
        key2[d] = key[i];
        id2[d] = id[i];
      }
      std::swap(key, key2);
      std::swap(id, id2);
    }
  }
  // Equal-key runs (ascending upstream position after the stable sort): reverse -> descending
  // leaf block; then elements sharing a block (adjacent, <= 5) take the network's order.
  uint32_t* blk = nullptr;
  for (int r0 = 0; r0 < n;) {
    int r1 = r0 + 1;
    while (r1 < n && key[r1] == key[r0]) ++r1;
    if (r1 - r0 > 1) {
      if (!blk) {
        blk = s.blk.data();
        fill_leaf_blocks(n, blk);
      }
      std::reverse(id + r0, id + r1);
      for (int g = r0; g < r1;) {
        const uint32_t bk = blk[id[g]];
        int h = g + 1;
        while (h < r1 && blk[id[h]] == bk) ++h;  // same block (contiguous after the reverse)
        if (h - g > 1) {  // order by position after the block's network
          const int lo = static_cast<int>(bk >> 3), bn = static_cast<int>(bk & 7);
          int pos[5];
          for (int k = g; k < h; ++k) pos[k - g] = network_pos(slope, lo, bn, static_cast<int>(id[k]));
          for (int k = 1; k < h - g; ++k)
            for (int m = k; m > 0 && pos[m] < pos[m - 1]; --m) {
              std::swap(pos[m], pos[m - 1]);
              std::swap(id[g + m], id[g + m - 1]);
            }
        }
        g = h;
      }
    }
    r0 = r1;
  }
  Pt* out = s.tmp.data();
  for (int i = 0; i < n; ++i) out[i] = pts[id[i]];
  std::memcpy(pts, out, sizeof(Pt) * static_cast<size_t>(n));
}

int quad_segment_maxima(const QuadParams& qp, int sz, const LineFitPt* lfps, int indices[4], QuadScratch& s) {
  const int ksz = std::min(20, sz / 12);
  if (ksz < 2) return 0;
  double* errs = s.errs.data();
  // Windows (i - ksz, i + ksz) mod sz, without integer division (ksz < sz).
  for (int i = 0; i < sz; ++i) {
    const int a = i - ksz < 0 ? i - ksz + sz : i - ksz;
    const int b = i + ksz >= sz ? i + ksz - sz : i + ksz;
    fit_line(lfps, sz, a, b, nullptr, &errs[i], nullptr);
  }

  // Low-pass filter, sigma = 1, cutoff 0.05 -> fsz = 7 (upstream computes the same values).
  {
    // The upstream sigma and cutoff always give seven taps. Compute
    // their float-rounded values only once in the experimental path.
    constexpr int fsz = 7;
    float local[fsz];
    const float* f = local;
    if (qp.fast_quads) {
      static const float weights[fsz] = {
          static_cast<float>(detmath::exp(-4.5)), static_cast<float>(detmath::exp(-2.0)),
          static_cast<float>(detmath::exp(-0.5)), 1.f, static_cast<float>(detmath::exp(-0.5)),
          static_cast<float>(detmath::exp(-2.0)), static_cast<float>(detmath::exp(-4.5))};
      f = weights;
    } else {
      for (int i = 0; i < fsz; ++i) {
        const int j = i - fsz / 2;
        local[i] = static_cast<float>(detmath::exp(-j * j / 2.0));
      }
    }
    // Circular convolution; same summation order as upstream. The interior needs no wrap.
    double* y = s.errs_tmp.data();
    const int h = fsz / 2;
    auto tap = [&](int iy) {
      double acc = 0;
      for (int i = 0; i < fsz; ++i) {
        int j = iy + i - h;
        j = j < 0 ? j + sz : (j >= sz ? j - sz : j);
        acc += errs[j] * f[i];
      }
      return acc;
    };
    if (sz <= 2 * h) {
      for (int iy = 0; iy < sz; ++iy) y[iy] = tap(iy);
    } else {
      for (int iy = 0; iy < h; ++iy) y[iy] = tap(iy);
      for (int iy = h; iy < sz - h; ++iy) {
        const double* e = errs + iy - h;
        double acc = 0;
        for (int i = 0; i < fsz; ++i) acc += e[i] * f[i];
        y[iy] = acc;
      }
      for (int iy = sz - h; iy < sz; ++iy) y[iy] = tap(iy);
    }
    if (qp.fast_quads) errs = y;
    else std::memcpy(errs, y, sizeof(double) * sz);
  }

  int* maxima = s.maxima.data();
  double* maxima_errs = s.maxima_errs.data();
  int nmaxima = 0;
  for (int i = 0; i < sz; ++i) {
    const int nx = i + 1 == sz ? 0 : i + 1, pv = i == 0 ? sz - 1 : i - 1;
    if (errs[i] > errs[nx] && errs[i] > errs[pv]) {
      maxima[nmaxima] = i;
      maxima_errs[nmaxima] = errs[i];
      nmaxima++;
    }
  }
  if (nmaxima < 4) return 0;

  const int max_nmaxima = qp.max_nmaxima;
  if (nmaxima > max_nmaxima) {
    double* sorted = s.maxima_errs_sorted.data();
    std::memcpy(sorted, maxima_errs, sizeof(double) * nmaxima);
    // Upstream: qsort descending and take element [max_nmaxima]; nth_element gives that value.
    std::nth_element(sorted, sorted + max_nmaxima, sorted + nmaxima, [](double a, double b) { return a > b; });
    const double maxima_thresh = sorted[max_nmaxima];
    int out = 0;
    for (int in = 0; in < nmaxima; in++) {
      if (maxima_errs[in] <= maxima_thresh) continue;
      maxima[out++] = maxima[in];
    }
    nmaxima = out;
  }

  // Best 4-partition. Every segment fit between two maxima is computed once (upstream
  // recomputes them inside the nested loops; the values and the search order are the same).
  int best_indices[4] = {0, 0, 0, 0};
  double best_error = HUGE_VALF;
  const double max_dot = qp.cos_critical_rad;
  constexpr int kM = QuadScratch::kMaxMaxima;
  using Seg = QuadScratch::Seg;
  Seg* seg = s.seg.data();
  uint32_t* stamp = s.seg_stamp.data();
  if (++s.seg_gen == 0) {
    std::memset(stamp, 0, sizeof(uint32_t) * kM * kM);
    s.seg_gen = 1;
  }
  const uint32_t gen = s.seg_gen;
  // seg[a * kM + b]: fit from maxima[a] to maxima[b] (circular), computed on first use.
  auto get = [&](int a, int b) -> const Seg& {
    Seg& r = seg[a * kM + b];
    if (stamp[a * kM + b] != gen) {
      double prm[4];
      fit_line(lfps, sz, maxima[a], maxima[b], prm, &r.err, &r.mse);
      r.nx = prm[2];
      r.ny = prm[3];
      stamp[a * kM + b] = gen;
    }
    return r;
  };
  for (int m0 = 0; m0 < nmaxima - 3; m0++) {
    for (int m1 = m0 + 1; m1 < nmaxima - 2; m1++) {
      const Seg& s01 = get(m0, m1);
      if (s01.mse > qp.max_line_fit_mse) continue;
      for (int m2 = m1 + 1; m2 < nmaxima - 1; m2++) {
        const Seg& s12 = get(m1, m2);
        if (s12.mse > qp.max_line_fit_mse) continue;
        const double dot = s01.nx * s12.nx + s01.ny * s12.ny;
        if (std::fabs(dot) > max_dot) continue;
        for (int m3 = m2 + 1; m3 < nmaxima; m3++) {
          const Seg& s23 = get(m2, m3);
          if (s23.mse > qp.max_line_fit_mse) continue;
          const Seg& s30 = get(m3, m0);
          if (s30.mse > qp.max_line_fit_mse) continue;
          const double err = s01.err + s12.err + s23.err + s30.err;
          if (err < best_error) {
            best_error = err;
            best_indices[0] = maxima[m0];
            best_indices[1] = maxima[m1];
            best_indices[2] = maxima[m2];
            best_indices[3] = maxima[m3];
          }
        }
      }
    }
  }
  if (best_error == HUGE_VALF) return 0;
  for (int i = 0; i < 4; i++) indices[i] = best_indices[i];
  if (best_error / sz < qp.max_line_fit_mse) return 1;
  return 0;
}

inline double sq(double v) { return v * v; }

}  // namespace

bool fit_quad(const Img& im, Pt* pts, int sz, const QuadParams& qp, QuadScratch& s, Quad& quad) {
  if (sz < 24) return false;
  s.ensure(static_cast<size_t>(sz));

  uint16_t xmax = pts[0].x, xmin = pts[0].x, ymax = pts[0].y, ymin = pts[0].y;
  for (int i = 1; i < sz; i++) {
    xmax = std::max(xmax, pts[i].x);
    xmin = std::min(xmin, pts[i].x);
    ymax = std::max(ymax, pts[i].y);
    ymin = std::min(ymin, pts[i].y);
  }
  if ((xmax - xmin) * (ymax - ymin) < qp.tag_width) return false;
  if (qp.max_aspect > 0) {
    // Long thin cluster (blinds, cables, edges): cannot be a tag at any usable tilt. Checked on
    // the bounding box from the same pass, before polarity, angle sort and corner search.
    const int bw = xmax - xmin, bh = ymax - ymin;
    if (static_cast<float>(std::max(bw, bh)) > qp.max_aspect * static_cast<float>(std::max(1, std::min(bw, bh)))) return false;
  }

  // A compact convex boundary has roughly two samples per unit of
  // half-pixel bounding-box semiperimeter. Reject fragments and tangles.
  const int extent = (xmax - xmin) + (ymax - ymin);
  if (qp.fast_quads && (2 * sz < extent || sz > 4 * extent)) return false;

  const float cx = static_cast<float>((xmin + xmax) * 0.5 + 0.05118);
  const float cy = static_cast<float>((ymin + ymax) * 0.5 + -0.028581);
  // Border polarity first (cheap, no division): about half of all clusters are the wrong
  // polarity and are rejected before the slope computation. Upstream sums in float in its point
  // order; a double sum decides the sign whenever it is further from 0 than the float sum's error
  // bound (n * 2^-23 * sum|term|), otherwise the float sum is done exactly as upstream.
  // Axis-aligned crossings cancel around a closed contour even when
  // foreshortening makes the radial gradient score small.
  int sx = 0, sy = 0;
  double dd = 0, mag = 0;
  for (int i = 0; i < sz; i++) {
    const Pt& p = pts[i];
    const float dx = p.x - cx, dy = p.y - cy;
    const double tx = static_cast<double>(dx) * (p.gx * 255), ty = static_cast<double>(dy) * (p.gy * 255);
    if (qp.fast_quads) {
      sx += p.gy == 0 ? p.gx : 0;
      sy += p.gx == 0 ? p.gy : 0;
    }
    dd += tx + ty;
    mag += std::fabs(tx) + std::fabs(ty);
  }
  // For closed convex borders the outward flux dominates cancellation.
  if (qp.fast_quads && qp.normal_border && !qp.reversed_border && dd < 0.10 * mag) return false;
  if (qp.fast_quads && qp.normal_border && 8 * (std::abs(sx) + std::abs(sy)) > sz &&
      (dd < 0.5 * mag || sz < extent || sz > 3 * extent)) return false;
  float dot;
  const bool certain = std::fabs(dd) > sz * 0x1p-22 * mag;
  if (certain) {
    dot = dd < 0 ? -1.f : 1.f;
    if (!qp.reversed_border && dot < 0) return false;
    if (!qp.normal_border && !(dot < 0)) return false;
    to_upstream_order(pts, sz, s);
  } else {
    to_upstream_order(pts, sz, s);
    dot = 0;
    for (int i = 0; i < sz; i++) {
      const Pt& p = pts[i];
      const float dx = p.x - cx, dy = p.y - cy;
      dot += dx * static_cast<float>(p.gx * 255) + dy * static_cast<float>(p.gy * 255);
    }
  }
  quad.reversed_border = dot < 0;
  if (!qp.reversed_border && quad.reversed_border) return false;
  if (!qp.normal_border && !quad.reversed_border) return false;

  const float quadrants[2][2] = {{-1 * (2 << 15), 0}, {2 * (2 << 15), 2 << 15}};
  float* slope = s.slope.data();
  for (int i = 0; i < sz; i++) {
    const Pt& p = pts[i];
    float dx = p.x - cx;
    float dy = p.y - cy;
    const float quadrant = quadrants[dy > 0][dx > 0];
    if (dy < 0) {
      dy = -dy;
      dx = -dx;
    }
    if (dx < 0) {
      const float tmp = dx;
      dx = dy;
      dy = -tmp;
    }
    slope[i] = quadrant + dy / dx;
  }

  sort_by_slope(pts, slope, sz, s);

  // Cumulative weighted moments (upstream compute_lfps).
  LineFitPt* lfps = s.lfps.data();
  LineFitPt acc{0, 0, 0, 0, 0, 0};
  for (int i = 0; i < sz; i++) {
    const double delta = 0.5;
    const double x = pts[i].x * .5 + delta;
    const double y = pts[i].y * .5 + delta;
    const int ix = static_cast<int>(x), iy = static_cast<int>(y);
    double W = 1;
    if (ix > 0 && ix + 1 < im.w && iy > 0 && iy + 1 < im.h) {
      const int grad_x = im.at(ix + 1, iy) - im.at(ix - 1, iy);
      const int grad_y = im.at(ix, iy + 1) - im.at(ix, iy - 1);
      W = std::sqrt(static_cast<double>(grad_x * grad_x + grad_y * grad_y)) + 1;
    }
    acc.Mx += W * x;
    acc.My += W * y;
    acc.Mxx += W * x * x;
    acc.Mxy += W * x * y;
    acc.Myy += W * y * y;
    acc.W += W;
    lfps[i] = acc;
  }

  int indices[4];
  if (!quad_segment_maxima(qp, sz, lfps, indices, s)) return false;

  double lines[4][4];
  for (int i = 0; i < 4; i++) {
    const int i0 = indices[i], i1 = indices[(i + 1) & 3];
    double mse;
    fit_line(lfps, sz, i0, i1, lines[i], nullptr, &mse);
    if (mse > qp.max_line_fit_mse) return false;
  }
  for (int i = 0; i < 4; i++) {
    const double A00 = lines[i][3], A01 = -lines[(i + 1) & 3][3];
    const double A10 = -lines[i][2], A11 = lines[(i + 1) & 3][2];
    const double B0 = -lines[i][0] + lines[(i + 1) & 3][0];
    const double B1 = -lines[i][1] + lines[(i + 1) & 3][1];
    const double det = A00 * A11 - A10 * A01;
    if (std::fabs(det) < 0.001) return false;
    const double W00 = A11 / det, W01 = -A01 / det;
    const double L0 = W00 * B0 + W01 * B1;
    // Upstream stores corners as float; the angle / area checks below run on the rounded values.
    quad.p[i][0] = static_cast<float>(lines[i][0] + L0 * A00);
    quad.p[i][1] = static_cast<float>(lines[i][1] + L0 * A10);
  }
  {
    double area = 0, length[3], p;
    for (int i = 0; i < 3; i++) {
      const int a = i, b = (i + 1) % 3;
      length[i] = std::sqrt(sq(quad.p[b][0] - quad.p[a][0]) + sq(quad.p[b][1] - quad.p[a][1]));
    }
    p = (length[0] + length[1] + length[2]) / 2;
    area += std::sqrt(p * (p - length[0]) * (p - length[1]) * (p - length[2]));
    const int idxs[] = {2, 3, 0, 2};
    for (int i = 0; i < 3; i++) {
      const int a = idxs[i], b = idxs[i + 1];
      length[i] = std::sqrt(sq(quad.p[b][0] - quad.p[a][0]) + sq(quad.p[b][1] - quad.p[a][1]));
    }
    p = (length[0] + length[1] + length[2]) / 2;
    area += std::sqrt(p * (p - length[0]) * (p - length[1]) * (p - length[2]));
    if (area < 0.95 * qp.tag_width * qp.tag_width) return false;
  }
  for (int i = 0; i < 4; i++) {
    const int i0 = i, i1 = (i + 1) & 3, i2 = (i + 2) & 3;
    const double dx1 = quad.p[i1][0] - quad.p[i0][0], dy1 = quad.p[i1][1] - quad.p[i0][1];
    const double dx2 = quad.p[i2][0] - quad.p[i1][0], dy2 = quad.p[i2][1] - quad.p[i1][1];
    const double cos_dtheta = (dx1 * dx2 + dy1 * dy2) / std::sqrt((dx1 * dx1 + dy1 * dy1) * (dx2 * dx2 + dy2 * dy2));
    if ((cos_dtheta > qp.cos_critical_rad || cos_dtheta < -qp.cos_critical_rad) || dx1 * dy2 < dy1 * dx2) return false;
  }
  return true;
}

}  // namespace orion::detail::fast
