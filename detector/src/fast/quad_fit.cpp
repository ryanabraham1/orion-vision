// Quad fitting: upstream AprilTag 3 fit_quad() semantics (angle sort, cumulative line-fit moments,
// error maxima, best 4-segment partition), re-implemented without allocations. The maths and
// floating-point types follow upstream exactly so results match the reference backend; the only
// intended differences are the sort algorithm and the reversed-border dot product accumulated in
// double. The sort is a stable LSD radix sort on the float angle key; upstream uses its own
// (unstable) merge sort on points in its hash-merge order. Because upstream adds quadrant
// offsets of 2^17..2^18 to the key, keys in three quadrants are quantised to 1/64..1/32 and
// distinct points tie often, so the order inside tie groups (and with it the last bits of the
// cumulative line-fit moments) can differ from upstream. On rare marginal clusters this flips a
// maxima / angle decision: measured ~1 tag in 7000 found by only one of the two backends, in
// both directions (see tests/test_robust_differential.cpp and docs/DESIGN.md).
#include <algorithm>
#include <cmath>
#include <cstring>

#include "detmath.h"
#include "fast/fast_internal.h"

namespace hyperion::detail::fast {

void QuadScratch::ensure(size_t n) {
  if (seg.capacity() == 0) {
    seg.reserve_discard(static_cast<size_t>(kMaxMaxima) * kMaxMaxima);
    seg_stamp.reserve_discard(static_cast<size_t>(kMaxMaxima) * kMaxMaxima);
    std::memset(seg_stamp.data(), 0, sizeof(uint32_t) * kMaxMaxima * kMaxMaxima);
    seg_gen = 0;
  }
  if (pts.capacity() >= n) return;
  pts.reserve_discard(n);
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

// Sort points by slope (ascending). Stable LSD radix sort (up to 4 passes of 8 bits) for large n,
// insertion sort for small n.
void sort_by_slope(Pt* pts, float* slope, int n, QuadScratch& s) {
  if (n < 48) {
    for (int i = 1; i < n; ++i) {
      const float k = slope[i];
      const Pt p = pts[i];
      int j = i - 1;
      while (j >= 0 && slope[j] > k) {
        slope[j + 1] = slope[j];
        pts[j + 1] = pts[j];
        --j;
      }
      slope[j + 1] = k;
      pts[j + 1] = p;
    }
    return;
  }
  uint32_t* key = s.idx.data();
  uint32_t* key2 = s.idx_tmp.data();
  Pt* p2 = s.tmp.data();
  for (int i = 0; i < n; ++i) key[i] = float_key(slope[i]);
  // All four 8-bit histograms in one pass; passes whose digit is constant are skipped.
  uint32_t cnt[4][256];
  std::memset(cnt, 0, sizeof cnt);
  for (int i = 0; i < n; ++i) {
    const uint32_t k = key[i];
    ++cnt[0][k & 255];
    ++cnt[1][(k >> 8) & 255];
    ++cnt[2][(k >> 16) & 255];
    ++cnt[3][k >> 24];
  }
  Pt* src_p = pts;
  Pt* dst_p = p2;
  uint32_t* src_k = key;
  uint32_t* dst_k = key2;
  for (int pass = 0; pass < 4; ++pass) {
    uint32_t* c = cnt[pass];
    if (c[(src_k[0] >> (8 * pass)) & 255] == static_cast<uint32_t>(n)) continue;  // constant digit
    const int shift = 8 * pass;
    uint32_t sum = 0;
    for (int b = 0; b < 256; ++b) {
      const uint32_t v = c[b];
      c[b] = sum;
      sum += v;
    }
    for (int i = 0; i < n; ++i) {
      const uint32_t d = c[(src_k[i] >> shift) & 255]++;
      dst_k[d] = src_k[i];
      dst_p[d] = src_p[i];
    }
    std::swap(src_p, dst_p);
    std::swap(src_k, dst_k);
  }
  if (src_p != pts) std::memcpy(pts, src_p, sizeof(Pt) * n);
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
    constexpr double sigma = 1, cutoff = 0.05;
    int fsz = static_cast<int>(std::sqrt(-detmath::log(cutoff) * 2 * sigma * sigma)) + 1;
    fsz = 2 * fsz + 1;
    float f[32];
    for (int i = 0; i < fsz; ++i) {
      const int j = i - fsz / 2;
      f[i] = static_cast<float>(detmath::exp(-j * j / (2 * sigma * sigma)));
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
    std::memcpy(errs, y, sizeof(double) * sz);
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

  const float cx = static_cast<float>((xmin + xmax) * 0.5 + 0.05118);
  const float cy = static_cast<float>((ymin + ymax) * 0.5 + -0.028581);
  // Border polarity first (cheap, no division): about half of all clusters are the wrong
  // polarity and are rejected before the slope computation.
  double dot = 0;
  for (int i = 0; i < sz; i++) {
    const Pt& p = pts[i];
    const float dx = p.x - cx, dy = p.y - cy;
    dot += static_cast<double>(dx) * (p.gx * 255) + static_cast<double>(dy) * (p.gy * 255);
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

}  // namespace hyperion::detail::fast
