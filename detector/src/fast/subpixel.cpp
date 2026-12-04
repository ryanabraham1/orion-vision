// Sub-pixel corner refinement (beyond upstream refine_edges), run on decoded tags only.
//
// Stage 1 - outer edges. For each of the four outer edges (black border <-> white quiet zone) a
// 2-D model of a blurred step is fitted directly to image samples in a band around the edge.
// Samples lie on a regular grid in the edge's own frame (t along the edge, u along the normal
// towards white, origin at the edge midpoint), bilinearly interpolated, at most kMaxSamples:
//
//     I(t, u) = lo + (hi - lo) * S( (u cos a - t sin a - d + k t^2) / s )
//
// S is the logistic step (any symmetric step gives an unbiased centre for a symmetric blur; the
// logistic is cheaper than erf). Parameters: a (small rotation), d (offset), k (bow: lens
// distortion curves straight edges), s (blur), lo, hi. Levenberg-Marquardt with Huber weights
// (robust to occlusion, specular spots, JPEG ringing); saturated samples are censored. Long edges
// fit the bowed model, short ones a straight line. Corners = intersections of adjacent curves.
//
// Stage 2 - tone-curve shrink correction. A camera tone curve (gamma) applied after optical blur
// makes the edge profile asymmetric: the 50 % level moves into the black region, so the black
// border looks thinner and the whole tag smaller (measured: -0.1 px sharp, -0.5 px at 1.5 px blur,
// gamma 1.6). From one edge this is indistinguishable from an offset. But the inner edge of the
// black border, where it meets a white data cell (known from the decoded code), moves by the same
// amount in the opposite direction. Fitting a bar model across the border gives the measured
// border width; the homography of the stage-1 quad predicts it; the difference gives the shrink,
// and all four outer edges are moved back by it.
//
// Any failed check (implausible blur / contrast / offset / corner move) keeps the previous
// corners: stage-1 failure keeps the input, stage-2 failure keeps the stage-1 result.
#include <algorithm>
#include <cmath>
#include <cstdint>
#include <cstring>

#include "backend.h"
#include "detmath.h"
#include "fast/fast_internal.h"

namespace orion::detail::fast {

namespace {

// Sample budgets (accuracy/speed trade-off measured on the synthetic set: halving them costs
// ~0.01 px RMSE; doubling gains < 0.005 px).
constexpr int kMaxSamples = 256;    // per outer edge
constexpr int kMaxT = 32;           // positions along an outer edge
constexpr int kMaxEdgeWindow = 13;  // stage 2: samples across each of the three edges
constexpr int kMaxAlong = 6;        // stage 2: sample lines per data cell
constexpr int kMaxBarSamples = 6 * 3 * kMaxEdgeWindow * 6;  // up to 6 cells per side
constexpr double kBowMinLength = 48;  // px; shorter edges are fitted as straight lines
// px; 1-sigma corner uncertainty above which a corner on a short (straight-fitted) edge keeps
// its refine_edges position.
constexpr double kMaxCornerSd = 0.12;
// A corner keeps its sub-pixel position regardless of kMaxCornerSd only if both of its edges
// are at least this long (large tags, where lens bow makes the straight refine_edges corner
// unreliable and model mismatch inflates the uncertainty). Was kBowMinLength (48): on 50-70 px
// edges a poorly constrained fit (sd 0.2-0.6 px) could then move a good corner by 1 px.
constexpr double kFallbackExemptLength = 160;  // px

struct EdgeFit {
  // Edge frame: origin o, unit tangent e, unit normal n (towards white).
  double ox = 0, oy = 0, ex = 0, ey = 0, nx = 0, ny = 0;
  double a = 0, d = 0, k = 0, s = 0.7, lo = 0, hi = 0;
  // Parameter covariance of (a, d) from the final (Huber-weighted) normal equations.
  double var_a = 0, var_d = 0, cov_ad = 0;
  // ... and of the bow k with a and d (0 for straight edges): corner covariance only.
  double var_k = 0, cov_ak = 0, cov_dk = 0;
  double len = 0;  // edge length (px)
  // Variance of the edge's normal offset at an image point (linearised).
  double var_r(double x, double y) const {
    double t, u;
    to_frame(x, y, t, u);
    const double g = -u * detmath::sin(a) - t * detmath::cos(a);  // dr/da; dr/dd = -1
    return var_d + g * g * var_a - 2 * g * cov_ad;
  }
  void to_frame(double x, double y, double& t, double& u) const {
    const double px = x - ox, py = y - oy;
    t = px * ex + py * ey;
    u = px * nx + py * ny;
  }
  // Signed residual (~distance, > 0 on the white side) of an image point.
  double r(double x, double y) const {
    double t, u;
    to_frame(x, y, t, u);
    return u * detmath::cos(a) - t * detmath::sin(a) - d + k * t * t;
  }
  // Variance of the normal offset including the bow parameter (corner covariance; var_r above
  // is kept as is because the per-corner fallback decision depends on it).
  double var_r_full(double x, double y) const {
    double t, u;
    to_frame(x, y, t, u);
    const double g = -u * detmath::sin(a) - t * detmath::cos(a), t2 = t * t;  // dr/da, dr/dk
    return var_d + g * g * var_a - 2 * g * cov_ad + t2 * t2 * var_k + 2 * g * t2 * cov_ak - 2 * t2 * cov_dk;
  }
  // Gradient of r in image coordinates.
  void grad_r(double x, double y, double& gx, double& gy) const {
    double t, u;
    to_frame(x, y, t, u);
    const double rt = -detmath::sin(a) + 2 * k * t, ru = detmath::cos(a);
    gx = rt * ex + ru * nx;
    gy = rt * ey + ru * ny;
  }
  // u of the edge curve at position t (frame coordinates).
  double u_at(double t) const { return (d + t * detmath::sin(a) - k * t * t) / detmath::cos(a); }
};

inline float bilinear(const Img& im, double x, double y) {
  const int x0 = static_cast<int>(x), y0 = static_cast<int>(y);
  const float fx = static_cast<float>(x - x0), fy = static_cast<float>(y - y0);
  const uint8_t* p = im.buf + static_cast<ptrdiff_t>(y0) * im.stride + x0;
  const float a = p[0] + fx * (p[1] - p[0]);
  const float b = p[im.stride] + fx * (p[im.stride + 1] - p[im.stride]);
  return a + fy * (b - a);
}
inline bool inside(const Img& im, double x, double y) { return x >= 0 && y >= 0 && x < im.w - 1 && y < im.h - 1; }

// Solve the n x n SPD system A x = b by Cholesky; false if (numerically) singular.
bool solve_spd(double* A, double* b, int n) {
  for (int j = 0; j < n; ++j) {
    double s = A[j * n + j];
    for (int k = 0; k < j; ++k) s -= A[j * n + k] * A[j * n + k];
    if (!(s > 1e-18)) return false;
    const double l = std::sqrt(s);
    A[j * n + j] = l;
    for (int i = j + 1; i < n; ++i) {
      double t = A[i * n + j];
      for (int k = 0; k < j; ++k) t -= A[i * n + k] * A[j * n + k];
      A[i * n + j] = t / l;
    }
  }
  for (int i = 0; i < n; ++i) {
    double t = b[i];
    for (int k = 0; k < i; ++k) t -= A[i * n + k] * b[k];
    b[i] = t / A[i * n + i];
  }
  for (int i = n - 1; i >= 0; --i) {
    double t = b[i];
    for (int k = i + 1; k < n; ++k) t -= A[k * n + i] * b[k];
    b[i] = t / A[i * n + i];
  }
  return true;
}

constexpr int kNP = 6;  // max parameters of any model
struct Eval {
  double cost = 0;  // robust (Huber) cost
  double sq = 0;    // plain 0.5 * sum e^2 (for the robust scale)
  double JtJ[kNP * kNP] = {};
  double Jtr[kNP] = {};
};

constexpr float kLogistic = 1.702f;  // logistic slope matching a unit-sigma Gaussian CDF
constexpr int kLanes = 4;            // one 128-bit vector (SSE2 / NEON)

// GCC/Clang vector extensions: plain lane-wise arithmetic compiled to SSE2 or NEON. Every lane
// performs exactly the scalar IEEE operations, so lanes are independent of the vector width.
typedef float v4f __attribute__((vector_size(16)));
typedef int32_t v4i __attribute__((vector_size(16)));

inline v4f splat(float x) { return v4f{x, x, x, x}; }
inline v4i splat_i(int32_t x) { return v4i{x, x, x, x}; }
inline v4f load(const float* p) {
  v4f r;
  __builtin_memcpy(&r, p, sizeof r);
  return r;
}
inline v4f select(v4i mask, v4f a, v4f b) {  // mask ? a : b (mask lanes are 0 or -1)
  return reinterpret_cast<v4f>((reinterpret_cast<v4i>(a) & mask) | (reinterpret_cast<v4i>(b) & ~mask));
}
inline v4f vmin(v4f a, v4f b) { return select(a < b, a, b); }
inline v4f vmax(v4f a, v4f b) { return select(a > b, a, b); }
inline v4f vabs(v4f a) { return reinterpret_cast<v4f>(reinterpret_cast<v4i>(a) & splat_i(0x7fffffff)); }

// exp(x), x clamped to [-20, 20] (relative error ~2e-7): 2^n * poly(r), branch-free. The clamp
// keeps every product in the models' Jacobians (up to 4 logistic tails) above FLT_MIN: denormal
// operands cost ~100 cycles each and made the kernel 4x slower. exp(-20) = 2e-9 changes the
// logistic step by < 1e-6 DN.
inline v4f vexp(v4f x) {
  x = vmax(splat(-20.0f), vmin(splat(20.0f), x));
  const v4f fn = (x * 1.44269504f + 12582912.0f) - 12582912.0f;  // round to nearest
  const v4f r = (x - fn * 0.693145752f) - fn * 1.42860677e-6f;
  v4f p = splat(1.0f / 720);
  p = p * r + 1.0f / 120;
  p = p * r + 1.0f / 24;
  p = p * r + 1.0f / 6;
  p = p * r + 0.5f;
  p = p * r + 1.0f;
  p = p * r + 1.0f;
  const v4i bits = (__builtin_convertvector(fn, v4i) + 127) << 23;
  return p * reinterpret_cast<v4f>(bits);
}
inline v4f logistic(v4f z) { return 1.0f / (1.0f + vexp(z * -kLogistic)); }

// Sample arrays (structure of arrays), padded to a multiple of kLanes; padding has m = 0.
template <int Cap>
struct SampleSet {
  int n = 0;
  alignas(16) float t[Cap + kLanes];
  alignas(16) float u[Cap + kLanes];
  alignas(16) float v[Cap + kLanes];
  alignas(16) float m[Cap + kLanes];
  alignas(16) float u1[Cap + kLanes];  // bar model: expected outer-edge u at this sample
  alignas(16) float u2[Cap + kLanes];  // bar model: expected inner border edge u
  alignas(16) float u3[Cap + kLanes];  // bar model: expected white-cell / black-cell edge u
  int padded() const { return (n + kLanes - 1) / kLanes * kLanes; }
  void pad() {
    for (int i = n; i < padded(); ++i) t[i] = u[i] = v[i] = m[i] = u1[i] = u2[i] = u3[i] = 0;
  }
};

// Robust residual for a lane block: censoring of saturated samples + Huber cost and weight.
struct Robust {
  v4f e, w;
};
inline Robust robust(v4f v, v4f pred, v4f msk, v4f vscale, v4f& cost, v4f& sq) {
  const v4f zero = splat(0);
  v4f e = v - pred;
  // A saturated sample is consistent with any prediction beyond the limit.
  const v4i cens = ((v > 254.5f) & (e < 0.0f)) | ((v < 0.5f) & (e > 0.0f));
  e = select(cens, zero, e);
  const v4f ae = vabs(e);
  const v4f h = vmin(ae, vscale);    // Huber, branch-free:
  cost += msk * h * (ae - 0.5f * h);  // 0.5 e^2 | s (|e| - s/2)
  sq += msk * 0.5f * e * e;
  const v4f w = select(cens, zero, msk * vmin(splat(1.0f), vscale / vmax(ae, splat(1e-20f))));
  return {e, w};
}

// Compile-time parameter count: fully unrolled, accumulators in registers.
template <int NA, int NJ>
inline void accumulate(const v4f (&J)[NJ], v4f w, v4f e, v4f* JtJ, v4f* Jtr) {
  static_assert(NA <= NJ);
  const v4f we = w * e;
  int idx = 0;
#pragma GCC unroll 8
  for (int ia = 0; ia < NA; ++ia) {
    Jtr[ia] += we * J[ia];
    const v4f wa = w * J[ia];
#pragma GCC unroll 8
    for (int ib = 0; ib <= ia; ++ib, ++idx) JtJ[idx] += wa * J[ib];
  }
}

inline void finish(v4f cost, v4f sq, const v4f* JtJ, const v4f* Jtr, int na, bool want_j, Eval& ev) {
  auto hsum = [](v4f x) { return static_cast<double>(x[0]) + x[1] + x[2] + x[3]; };
  ev.cost = hsum(cost);
  ev.sq = hsum(sq);
  if (!want_j) return;
  int idx = 0;
  for (int a = 0; a < na; ++a) {
    ev.Jtr[a] = hsum(Jtr[a]);
    for (int b = 0; b <= a; ++b, ++idx) ev.JtJ[a * na + b] = ev.JtJ[b * na + a] = hsum(JtJ[idx]);
  }
}

using EdgeSamples = SampleSet<kMaxSamples>;
using BarSamples = SampleSet<kMaxBarSamples>;

// Step model, params [a, d, ln s, lo, hi, k] (the first NA are active).
template <int NA>
void eval_edge(const EdgeSamples& S, const double* p, float scale, bool want_j, Eval& ev) {
  const float c = static_cast<float>(detmath::cos(p[0])), sn = static_cast<float>(detmath::sin(p[0]));
  const float inv_s = static_cast<float>(detmath::exp(-p[2]));
  const float d = static_cast<float>(p[1]), k = static_cast<float>(p[5]);
  const float lo = static_cast<float>(p[3]), amp = static_cast<float>(p[4] - p[3]);
  const v4f vscale = splat(scale);
  v4f cost = splat(0), sq = splat(0), JtJ[kNP * (kNP + 1) / 2], Jtr[kNP];
  for (auto& x : JtJ) x = splat(0);
  for (auto& x : Jtr) x = splat(0);
  const int N = S.padded();
  for (int i0 = 0; i0 < N; i0 += kLanes) {
    const v4f t = load(S.t + i0), u = load(S.u + i0);
    const v4f z = (u * c - t * sn - d + k * t * t) * inv_s;
    const v4f P = logistic(z);
    const Robust R = robust(load(S.v + i0), lo + amp * P, load(S.m + i0), vscale, cost, sq);
    if (!want_j) continue;
    const v4f dens = kLogistic * P * (1.0f - P);  // dP/dz
    const v4f dfr = amp * dens * inv_s;           // d model / d r
    const v4f J[6] = {dfr * (-u * sn - t * c), -dfr, -amp * dens * z, 1.0f - P, P, dfr * t * t};
    accumulate<NA>(J, R.w, R.e, JtJ, Jtr);
  }
  finish(cost, sq, JtJ, Jtr, NA, want_j, ev);
}

// Three-edge model across border and first two data cells, params [d1, d2, d3, ln s, lo, hi]:
// white quiet zone | black border | white cell | black cell, with the edges at u1 + d1 > u2 + d2
// > u3 + d3 (u grows towards the outside).
//   I = hi - (hi - lo) * ( S((u1 + d1 - u)/s) * S((u - u2 - d2)/s) + S((u3 + d3 - u)/s) )
void eval_bar(const BarSamples& S, const double* p, float scale, bool want_j, Eval& ev) {
  const float inv_s = static_cast<float>(detmath::exp(-p[3]));
  const float d1 = static_cast<float>(p[0]), d2 = static_cast<float>(p[1]), d3 = static_cast<float>(p[2]);
  const float hi = static_cast<float>(p[5]), amp = static_cast<float>(p[5] - p[4]);
  const v4f vscale = splat(scale);
  v4f cost = splat(0), sq = splat(0), JtJ[kNP * (kNP + 1) / 2], Jtr[kNP];
  for (auto& x : JtJ) x = splat(0);
  for (auto& x : Jtr) x = splat(0);
  const int N = S.padded();
  for (int i0 = 0; i0 < N; i0 += kLanes) {
    const v4f u = load(S.u + i0);
    const v4f z1 = (load(S.u1 + i0) + d1 - u) * inv_s, z2 = (u - load(S.u2 + i0) - d2) * inv_s;
    const v4f z3 = (load(S.u3 + i0) + d3 - u) * inv_s;
    const v4f P1 = logistic(z1), P2 = logistic(z2), P3 = logistic(z3);
    const v4f D = P1 * P2 + P3;
    const Robust R = robust(load(S.v + i0), hi - amp * D, load(S.m + i0), vscale, cost, sq);
    if (!want_j) continue;
    const v4f g1 = kLogistic * P1 * (1.0f - P1) * P2;  // dD/dz1
    const v4f g2 = kLogistic * P2 * (1.0f - P2) * P1;  // dD/dz2
    const v4f g3 = kLogistic * P3 * (1.0f - P3);       // dD/dz3
    const v4f J[6] = {-amp * g1 * inv_s, amp * g2 * inv_s, -amp * g3 * inv_s,
                      amp * (g1 * z1 + g2 * z2 + g3 * z3), D, 1.0f - D};
    accumulate<6>(J, R.w, R.e, JtJ, Jtr);
  }
  finish(cost, sq, JtJ, Jtr, 6, want_j, ev);
}

// Levenberg-Marquardt over the first `na` parameters. `clampp` keeps parameters in range; `conv`
// is the convergence test on the step. Returns the final robust cost per sample.
template <class EvalFn, class ClampFn, class ConvFn>
double levmar(EvalFn&& eval, int n, double* p, int na, float scale, int iters, ClampFn&& clampp,
              ConvFn&& conv, Eval* final_eval = nullptr) {
  Eval cur, cand;
  eval(p, scale, true, cur);
  double lambda = 1e-3;
  for (int it = 0; it < iters; ++it) {
    bool accepted = false;
    for (int tries = 0; tries < 5 && !accepted; ++tries) {
      double A[kNP * kNP], g[kNP];
      std::memcpy(A, cur.JtJ, sizeof A);
      std::memcpy(g, cur.Jtr, sizeof g);
      for (int a = 0; a < na; ++a) A[a * na + a] = A[a * na + a] * (1.0 + lambda) + 1e-9;
      if (!solve_spd(A, g, na)) {
        lambda *= 10;
        continue;
      }
      double q[kNP];
      std::memcpy(q, p, sizeof q);
      double step[kNP] = {};
      for (int a = 0; a < na; ++a) q[a] += g[a], step[a] = g[a];
      clampp(q);
      eval(q, scale, true, cand);
      if (cand.cost < cur.cost) {
        std::memcpy(p, q, sizeof q);
        cur = cand;
        lambda = std::max(1e-7, lambda * 0.2);
        accepted = true;
        if (conv(step)) it = iters;
      } else {
        lambda *= 10;
      }
    }
    if (!accepted) break;
    if (it == 1) {  // robust scale from the residuals of the (roughly) converged fit
      scale = std::max(1.0f, 1.5f * static_cast<float>(std::sqrt(2.0 * cur.sq / std::max(1, n))));
      eval(p, scale, true, cur);
    }
  }
  if (final_eval) *final_eval = cur;
  return cur.cost / std::max(1, n);
}

void fit_edge(const EdgeSamples& S, EdgeFit& f, bool with_bow, int iters) {
  double p[kNP] = {f.a, f.d, detmath::log(f.s), f.lo, f.hi, with_bow ? f.k : 0.0};
  Eval fin;
  const float scale = std::max(2.0f, 0.08f * static_cast<float>(std::fabs(p[4] - p[3])));
  levmar(
      [&](const double* q, float sc, bool wj, Eval& ev) {
        if (with_bow) eval_edge<6>(S, q, sc, wj, ev);
        else eval_edge<5>(S, q, sc, wj, ev);
      },
      S.n, p, with_bow ? 6 : 5, scale, iters,
         [](double* q) {
           q[0] = std::clamp(q[0], -0.5, 0.5);
           q[2] = std::clamp(q[2], -3.0, 4.0);
         },
         [](const double* st) { return std::fabs(st[1]) + 8 * std::fabs(st[0]) < 1e-3; }, &fin);
  // Covariance = sigma^2 (J^T W J)^-1, sigma^2 from the residuals. Only (a, d) are needed.
  {
    const int na = with_bow ? 6 : 5;
    double A[kNP * kNP];
    double C0[kNP] = {}, C1[kNP] = {};
    C0[0] = 1;
    C1[1] = 1;
    std::memcpy(A, fin.JtJ, sizeof A);
    const bool ok0 = solve_spd(A, C0, na);
    std::memcpy(A, fin.JtJ, sizeof A);
    const bool ok1 = solve_spd(A, C1, na);
    const double s2 = 2 * fin.sq / std::max(1, S.n - na);
    if (ok0 && ok1) {
      f.var_a = s2 * C0[0];
      f.var_d = s2 * C1[1];
      f.cov_ad = s2 * C0[1];
    } else {
      f.var_a = f.var_d = 1e6;
      f.cov_ad = 0;
    }
    f.var_k = f.cov_ak = f.cov_dk = 0;
    if (with_bow && ok0 && ok1) {
      double C5[kNP] = {};
      C5[5] = 1;
      std::memcpy(A, fin.JtJ, sizeof A);
      if (solve_spd(A, C5, na)) {
        f.var_k = s2 * C5[5];
        f.cov_ak = s2 * C0[5];
        f.cov_dk = s2 * C1[5];
      } else {
        f.var_k = 1e6;
      }
    }
  }
  f.a = p[0];
  f.d = p[1];
  f.s = detmath::exp(p[2]);
  f.lo = p[3];
  f.hi = p[4];
  f.k = p[5];
}

bool intersect(const EdgeFit& A, const EdgeFit& B, double& x, double& y) {
  for (int it = 0; it < 20; ++it) {
    const double h = 1e-3;
    const double fa = A.r(x, y), fb = B.r(x, y);
    const double ax = (A.r(x + h, y) - A.r(x - h, y)) / (2 * h), ay = (A.r(x, y + h) - A.r(x, y - h)) / (2 * h);
    const double bx = (B.r(x + h, y) - B.r(x - h, y)) / (2 * h), by = (B.r(x, y + h) - B.r(x, y - h)) / (2 * h);
    const double det = ax * by - ay * bx;
    if (std::fabs(det) < 1e-6) return false;
    const double dx = (fa * by - fb * ay) / det, dy = (ax * fb - bx * fa) / det;
    x -= dx;
    y -= dy;
    if (!(std::isfinite(x) && std::isfinite(y))) return false;
    if (std::fabs(dx) + std::fabs(dy) < 1e-9) break;
  }
  return true;
}

// Homography from tag corners (-1,1),(1,1),(1,-1),(-1,-1) to pixel corners c[0..3] (exact DLT).
bool homography_from_corners(const double c[4][2], double H[9]) {
  const double tx[4] = {-1, 1, 1, -1}, ty[4] = {1, 1, -1, -1};
  double A[8 * 9];
  for (int i = 0; i < 4; ++i) {
    const double x = tx[i], y = ty[i], u = c[i][0], v = c[i][1];
    const double a0[9] = {x, y, 1, 0, 0, 0, -x * u, -y * u, u};
    const double a1[9] = {0, 0, 0, x, y, 1, -x * v, -y * v, v};
    std::memcpy(A + (2 * i) * 9, a0, sizeof a0);
    std::memcpy(A + (2 * i + 1) * 9, a1, sizeof a1);
  }
  for (int col = 0; col < 8; col++) {
    int best = -1;
    double bv = 0;
    for (int row = col; row < 8; row++)
      if (std::fabs(A[row * 9 + col]) > bv) bv = std::fabs(A[row * 9 + col]), best = row;
    if (best < 0 || bv < 1e-12) return false;
    if (best != col)
      for (int i = col; i < 9; i++) std::swap(A[col * 9 + i], A[best * 9 + i]);
    for (int i = col + 1; i < 8; i++) {
      const double f = A[i * 9 + col] / A[col * 9 + col];
      for (int j = col; j < 9; j++) A[i * 9 + j] -= f * A[col * 9 + j];
    }
  }
  for (int col = 7; col >= 0; col--) {
    double sum = 0;
    for (int i = col + 1; i < 8; i++) sum += A[col * 9 + i] * A[i * 9 + 8];
    A[col * 9 + 8] = (A[col * 9 + 8] - sum) / A[col * 9 + col];
  }
  for (int i = 0; i < 8; ++i) H[i] = A[i * 9 + 8];
  H[8] = 1;
  return true;
}

// Tag coordinates in [0, 1]^2 ("01" coordinates: 0 = outer border edge) -> pixels.
inline bool project01(const double H[9], double x01, double y01, double& px, double& py) {
  const double x = 2 * x01 - 1, y = 2 * y01 - 1;
  const double w = H[6] * x + H[7] * y + H[8];
  if (!(std::fabs(w) > 1e-12)) return false;
  px = (H[0] * x + H[1] * y + H[2]) / w;
  py = (H[3] * x + H[4] * y + H[5]) / w;
  return std::isfinite(px) && std::isfinite(py);
}

// Stage 1: fit the four outer edges. Returns false (and leaves F unspecified) on any failure.
bool fit_outer_edges(const Img& im, const FamilyInfo& fam, const double (*c)[2], const double Hq[9], EdgeFit F[4]) {
  double side[4];
  // Local border-cell size across each edge at both of its ends, from the quad's homography.
  // Under strong perspective the cells near the far end are much smaller than side/W, and a
  // sampling band sized from the average reaches into the data cells there and biases the fit.
  double T[4][2];
  {
    static const double U[4][2] = {{0, 0}, {1, 0}, {1, 1}, {0, 1}};
    for (int k = 0; k < 4; ++k) {
      double best = 1e300;
      for (int j = 0; j < 4; ++j) {
        double px, py;
        if (!project01(Hq, U[j][0], U[j][1], px, py)) return false;
        const double d = detmath::hypot(px - c[k][0], py - c[k][1]);
        if (d < best) best = d, T[k][0] = U[j][0], T[k][1] = U[j][1];
      }
      if (best > 0.5) return false;
    }
  }
  for (int k = 0; k < 4; ++k) side[k] = detmath::hypot(c[(k + 1) & 3][0] - c[k][0], c[(k + 1) & 3][1] - c[k][1]);
  double qx = 0, qy = 0;
  for (int k = 0; k < 4; ++k) qx += c[k][0] / 4, qy += c[k][1] / 4;
  thread_local EdgeSamples S;
  for (int k = 0; k < 4; ++k) {
    const double ax = c[k][0], ay = c[k][1], bx = c[(k + 1) & 3][0], by = c[(k + 1) & 3][1];
    const double L = side[k];
    EdgeFit& f = F[k];
    f = EdgeFit{};
    f.len = L;
    f.ex = (bx - ax) / L;
    f.ey = (by - ay) / L;
    f.nx = f.ey;
    f.ny = -f.ex;
    f.ox = (ax + bx) / 2;
    f.oy = (ay + by) / 2;
    if (f.nx * (f.ox - qx) + f.ny * (f.oy - qy) < 0) f.nx = -f.nx, f.ny = -f.ny;  // outward
    if (fam.reversed_border) f.nx = -f.nx, f.ny = -f.ny;                         // -> white side
    // Cell size across this edge, from the two adjacent sides.
    double cell = std::min(side[(k + 1) & 3], side[(k + 3) & 3]) / fam.width_at_border;
    for (int e = 0; e < 2; ++e) {  // ends c[k] (towards c[k-1]) and c[k+1] (towards c[k+2])
      const int a = (k + e) & 3, b = e ? (k + 2) & 3 : (k + 3) & 3;
      const double iw = 1.0 / fam.width_at_border;
      double px, py;
      if (!project01(Hq, T[a][0] + (T[b][0] - T[a][0]) * iw, T[a][1] + (T[b][1] - T[a][1]) * iw, px, py)) return false;
      cell = std::min(cell, std::fabs((px - ax) * (by - ay) - (py - ay) * (bx - ax)) / L);
    }
    const double band = std::clamp(0.6 * cell, 1.5, 8.0);
    const double tmargin = std::clamp(0.5 * cell, 1.5, 12.0);
    // Keep the sampling band clear of the adjacent edges: at an interior angle th the band's
    // inner samples cross the neighbouring edge unless they stay band*|cos th|/sin th (plus a
    // blur margin) away from the corner along this edge. Matters under strong perspective.
    double m[2];
    for (int e = 0; e < 2; ++e) {
      const int a = (k + e) & 3, b = e ? (k + 2) & 3 : (k + 3) & 3;  // corner, its other neighbour
      const double sx = c[b][0] - c[a][0], sy = c[b][1] - c[a][1], sl = detmath::hypot(sx, sy);
      const double dir = e ? -1.0 : 1.0;  // this edge's direction away from corner a
      const double cs = dir * (sx * f.ex + sy * f.ey) / sl;
      const double sn = std::sqrt(std::max(1e-6, 1 - cs * cs));
      m[e] = std::max(tmargin, (band * std::fabs(cs) + 1.5) / sn);
    }
    const double t_lo = -L / 2 + m[0], t_hi = L / 2 - m[1];
    const double half = (t_hi - t_lo) / 2;
    if (half < 2) return false;
    // Grid: nu offsets across (step <= 1 px), nt positions along (step >= 0.7 px).
    const int nu = std::min(17, 2 * static_cast<int>(std::ceil(band)) + 1);
    const double du = 2 * band / (nu - 1);
    const int nt = std::clamp(std::min(kMaxT, kMaxSamples / nu), 2, static_cast<int>(2 * half / 0.7) + 1);
    const double dt = 2 * half / (nt - 1);
    int n = 0;
    double sl = 0, sh = 0;
    int cl = 0, ch = 0;
    for (int it = 0; it < nt; ++it) {
      const double t = t_lo + it * dt;
      for (int iu = 0; iu < nu; ++iu) {
        const double u = -band + iu * du;
        const double x = f.ox + f.ex * t + f.nx * u, y = f.oy + f.ey * t + f.ny * u;
        if (!inside(im, x, y)) continue;
        const float v = bilinear(im, x, y);
        S.t[n] = static_cast<float>(t);
        S.u[n] = static_cast<float>(u);
        S.v[n] = v;
        S.m[n] = 1.0f;
        ++n;
        if (u < -0.75) sl += v, ++cl;
        else if (u > 0.75) sh += v, ++ch;
      }
    }
    if (n < 24 || cl < 6 || ch < 6) return false;
    S.n = n;
    S.pad();
    f.lo = sl / cl;
    f.hi = sh / ch;
    if (!(f.hi - f.lo > 8)) return false;
    if (L < kBowMinLength) {
      fit_edge(S, f, false, 10);
    } else {
      // Long edge: fit the bowed model; fall back to a straight line if the sag is implausible.
      EdgeFit g = f;
      fit_edge(S, g, true, 10);
      if (std::fabs(g.k) * std::max(t_lo * t_lo, t_hi * t_hi) < 0.05 * L) f = g;
      else fit_edge(S, f, false, 10);
    }
    if (!(f.s > 0.05 && f.s < std::max(3.0, 1.2 * cell))) return false;
    if (!(f.hi - f.lo > 8)) return false;
    if (std::fabs(f.d) > std::max(1.0, 0.25 * cell)) return false;
  }
  return true;
}

bool corners_from_edges(const EdgeFit F[4], const double (*c)[2], double max_move, double nc[4][2]) {
  for (int k = 0; k < 4; ++k) {
    // Corner k lies on edge k-1 (c[k-1] -> c[k]) and edge k (c[k] -> c[k+1]).
    double x = c[k][0], y = c[k][1];
    if (!intersect(F[(k + 3) & 3], F[k], x, y)) return false;
    if (detmath::hypot(x - c[k][0], y - c[k][1]) > max_move) return false;
    nc[k][0] = x;
    nc[k][1] = y;
  }
  return true;
}

// Stage 2: estimate the border shrink (px, > 0 = black looks thinner). Wherever a white data
// cell touches the border and the next cell inwards is black, the profile across them is
// white | black (border) | white | black, two adjacent bars of the same true width c. A tone
// curve thins the black bar to c - 2*shrink and widens the white one to c + 2*shrink, so
// shrink = (w_white - w_black) / 4 from purely local measurements (the homography only places
// the samples; lens distortion changes both widths alike). Per side; false if no evidence.
bool estimate_shrink(const Img& im, const FamilyInfo& fam, int id, const double H[9], const EdgeFit F[4],
                     double shrink[4], bool have[4], double var_shrink[4]) {
  const int W = fam.width_at_border;
  if (fam.reversed_border || W < 5 || id < 0 || id >= fam.ncodes) return false;
  const uint64_t code = fam.codes[static_cast<size_t>(id)];
  // Cell colour lookup (1 = white) by (x, y) cell coordinates.
  int8_t colour[16][16];
  if (W > 16) return false;
  std::memset(colour, -1, sizeof colour);
  for (int i = 0; i < fam.nbits; ++i) {
    const int bx = static_cast<int>(fam.bit_x[i]), by = static_cast<int>(fam.bit_y[i]);
    if (bx >= 0 && by >= 0 && bx < W && by < W) colour[by][bx] = static_cast<int8_t>((code >> (fam.nbits - 1 - i)) & 1);
  }
  thread_local BarSamples S;
  bool any = false;
  for (int k = 0; k < 4; ++k) {
    have[k] = false;
    // Tag-01 geometry of side k (corner order (-1,1),(1,1),(1,-1),(-1,-1)): the side's outer
    // border line and the inward direction.
    //   k=0: y01 = 1, inward -y     k=1: x01 = 1, inward -x
    //   k=2: y01 = 0, inward +y     k=3: x01 = 0, inward +x
    const bool horiz = (k == 0 || k == 2);
    const bool far = (k == 0 || k == 1);
    const double outer = far ? 1.0 : 0.0, inward = far ? -1.0 : 1.0;
    const int c1 = far ? W - 2 : 1, c2 = far ? W - 3 : 2;  // first / second cell row inwards
    const double cw = 1.0 / W;                             // cell width in tag-01 units
    const EdgeFit& f = F[k];
    int n = 0;
    double sl = 0, sh = 0, cell_min_px = 1e30;
    int cl = 0, ch = 0;
    for (int along = 1; along <= W - 2; ++along) {
      const int x1 = horiz ? along : c1, y1 = horiz ? c1 : along;
      const int x2 = horiz ? along : c2, y2 = horiz ? c2 : along;
      if (colour[y1][x1] != 1 || colour[y2][x2] != 0) continue;  // need white then black
      auto pt = [&](double al01, double dep01, double& px, double& py) {
        const double a01 = (along + al01) * cw, d01 = outer + inward * dep01 * cw;
        return horiz ? project01(H, a01, d01, px, py) : project01(H, d01, a01, px, py);
      };
      double p0x, p0y, p1x, p1y, q0x, q0y;
      if (!pt(0, 0, p0x, p0y) || !pt(1, 0, p1x, p1y) || !pt(0, 1, q0x, q0y)) continue;
      const double seg_px = detmath::hypot(p1x - p0x, p1y - p0y), cell_px = detmath::hypot(q0x - p0x, q0y - p0y);
      if (cell_px < 3.0) return false;  // too small for a meaningful width measurement
      cell_min_px = std::min(cell_min_px, std::min(cell_px, seg_px));
      // Depth samples concentrated around the three edges (+-R px, <= 0.5 px apart); level
      // information comes from the tails of each window.
      const double R = std::clamp(0.4 * cell_px, 1.5, 4.0);
      const int ne = std::min(kMaxEdgeWindow, static_cast<int>(std::ceil(2 * R / 0.5)) + 1);
      const int nal = std::clamp(static_cast<int>(seg_px * 0.4), 3, kMaxAlong);
      if (n + nal * 3 * ne > kMaxBarSamples) break;
      for (int ia = 0; ia < nal; ++ia) {
        const double al01 = 0.3 + 0.4 * (ia + 0.5) / nal;
        double e0x, e0y, e1x, e1y, e2x, e2y;
        if (!pt(al01, 0, e0x, e0y) || !pt(al01, 1, e1x, e1y) || !pt(al01, 2, e2x, e2y)) continue;
        double t0, u0, t1, u1_, t2, u2_;
        f.to_frame(e0x, e0y, t0, u0);
        f.to_frame(e1x, e1y, t1, u1_);
        f.to_frame(e2x, e2y, t2, u2_);
        const float eu1 = static_cast<float>(f.u_at(t0));  // stage-1 outer edge
        const float eu2 = static_cast<float>(eu1 - (u0 - u1_));
        const float eu3 = static_cast<float>(eu1 - (u0 - u2_));
        for (int idp = 0; idp < 3 * ne; ++idp) {
          const int edge = idp / ne;
          const double off_px = -R + 2 * R * (idp % ne) / (ne - 1);
          const double dep01 = edge + off_px / cell_px;
          double x, y;
          if (!pt(al01, dep01, x, y) || !inside(im, x, y)) continue;
          double t, u;
          f.to_frame(x, y, t, u);
          const float v = bilinear(im, x, y);
          S.t[n] = static_cast<float>(t);
          S.u[n] = static_cast<float>(u);
          S.v[n] = v;
          S.m[n] = 1.0f;
          S.u1[n] = eu1;
          S.u2[n] = eu2;
          S.u3[n] = eu3;
          ++n;
          if (std::fabs(off_px) > 0.6 * R) {  // tails: level estimates
            const bool dark = (off_px > 0) == (edge != 1);
            if (dark) sl += v, ++cl;
            else sh += v, ++ch;
          }
        }
      }
    }
    if (n < 24 || cl < 6 || ch < 6) continue;
    S.n = n;
    S.pad();
    double p[kNP] = {0, 0, 0, detmath::log(std::max(0.3, f.s)), sl / cl, sh / ch};
    if (!(p[5] - p[4] > 8)) continue;
    const float scale = std::max(2.0f, 0.08f * static_cast<float>(p[5] - p[4]));
    Eval fin;
    levmar([&](const double* q, float sc, bool wj, Eval& ev) { eval_bar(S, q, sc, wj, ev); }, n, p, 6, scale, 12, [](double* q) { q[3] = std::clamp(q[3], -3.0, 4.0); },
           [](const double* st) { return std::fabs(st[0]) + std::fabs(st[1]) + std::fabs(st[2]) < 1.5e-3; }, &fin);
    const double s = detmath::exp(p[3]);
    // Features just beyond the sampled area (the quiet zone's outer edge, the third cell, the
    // neighbouring cells along the side) bleed in when the blur is wide relative to a cell.
    if (!(s > 0.05 && 1.8 * s < 0.5 * cell_min_px) || !(p[5] - p[4] > 8)) continue;
    // Measured widths: black = (eu1 + d1) - (eu2 + d2), white = (eu2 + d2) - (eu3 + d3). The
    // H-predicted parts (eu) carry the true perspective difference between the two cells (the
    // tiny error from H being built on the shrunk quad is second order), so the shrink is in the
    // offsets alone: 4 * shrink = w_white - w_black - (predicted difference) = 2 d2 - d1 - d3.
    const double est = (2 * p[1] - p[0] - p[2]) / 4.0;
    if (!std::isfinite(est)) continue;
    shrink[k] = est;
    have[k] = true;
    {  // variance of (2 d2 - d1 - d3) / 4 from the bar fit (corner covariance only)
      double A[kNP * kNP], g[kNP] = {-0.25, 0.5, -0.25, 0, 0, 0};
      const double g0[3] = {-0.25, 0.5, -0.25};
      std::memcpy(A, fin.JtJ, sizeof A);
      const double s2 = 2 * fin.sq / std::max(1, n - 6);
      var_shrink[k] = solve_spd(A, g, 6) ? s2 * (g0[0] * g[0] + g0[1] * g[1] + g0[2] * g[2]) : 1e6;
    }
    any = true;
  }
  return any;
}

}  // namespace

// Covariance of the intersection of edges A and B at (x, y), the edges' normal offsets having
// variances va and vb: N^-1 diag(va, vb) N^-T, N's rows being the gradients of r_A and r_B.
void intersection_cov(const EdgeFit& A, const EdgeFit& B, double x, double y, double va, double vb, double cov[3]) {
  double ax, ay, bx, by;
  A.grad_r(x, y, ax, ay);
  B.grad_r(x, y, bx, by);
  const double det = ax * by - ay * bx;
  if (!(std::fabs(det) > 1e-9)) {
    cov[0] = cov[1] = cov[2] = std::nan("");
    return;
  }
  // N^-1 = [by -ay; -bx ax] / det; columns i0 = (by, -bx)/det, i1 = (-ay, ax)/det.
  const double i00 = by / det, i10 = -bx / det, i01 = -ay / det, i11 = ax / det;
  cov[0] = i00 * i00 * va + i01 * i01 * vb;
  cov[1] = i00 * i10 * va + i01 * i11 * vb;
  cov[2] = i10 * i10 * va + i11 * i11 * vb;
}

void subpixel_refine_detection(const Img& im, const FamilyInfo& fam, Detection& det) {
  det.corner_cov_fitted = 0;
  const double(*c)[2] = det.corners;
  double min_side = 1e300;
  for (int k = 0; k < 4; ++k)
    min_side = std::min(min_side, detmath::hypot(c[(k + 1) & 3][0] - c[k][0], c[(k + 1) & 3][1] - c[k][1]));
  if (!(min_side >= 6.0)) return;
  EdgeFit F[4];
  if (!fit_outer_edges(im, fam, c, det.homography, F)) return;
  const double max_move = std::max(1.5, 0.05 * min_side);
  double nc[4][2], H[9];
  if (!corners_from_edges(F, c, max_move, nc) || !homography_from_corners(nc, H)) return;
  // Corner uncertainty: normal-offset variances of the two edges at the corner, divided by
  // sin^2 of the angle between them (acute corners amplify line errors along the bisector).
  double sd[4];
  for (int k = 0; k < 4; ++k) {
    const EdgeFit& A = F[(k + 3) & 3];
    const EdgeFit& B = F[k];
    const double sn = std::fabs(A.nx * B.ny - A.ny * B.nx);
    const double v = (A.var_r(nc[k][0], nc[k][1]) + B.var_r(nc[k][0], nc[k][1])) / std::max(1e-6, sn * sn);
    sd[k] = std::sqrt(std::max(0.0, v));
  }

  // Per side: motion blur shrinks only the edges across the motion. Sides without evidence
  // (no white data cell along them) take the mean of the others.
  double shrink[4], var_shrink[4] = {0, 0, 0, 0};
  bool have[4];
  // Edges the final corners lie on and the extra normal-offset variance from the shrink.
  EdgeFit G[4];
  double var_extra[4] = {0, 0, 0, 0};
  for (int k = 0; k < 4; ++k) G[k] = F[k];
  if (estimate_shrink(im, fam, det.id, H, F, shrink, have, var_shrink)) {
    double mean = 0;
    int nh = 0;
    for (int k = 0; k < 4; ++k)
      if (have[k]) mean += shrink[k], ++nh;
    mean /= nh;
    const double lim = std::min(1.5, 0.25 * min_side / fam.width_at_border);
    bool ok = true;
    EdgeFit GS[4];
    for (int k = 0; k < 4; ++k) {
      const double sk = have[k] ? shrink[k] : mean;
      ok = ok && std::fabs(sk) < lim;
      GS[k] = F[k];
      GS[k].d += sk * detmath::cos(GS[k].a);  // move the edge towards white by sk
    }
    double sc[4][2], HS[9];
    if (ok && corners_from_edges(GS, c, max_move + 2 * lim, sc) && homography_from_corners(sc, HS)) {
      std::memcpy(nc, sc, sizeof nc);
      std::memcpy(H, HS, sizeof H);
      double vmean = 0;
      for (int k = 0; k < 4; ++k)
        if (have[k]) vmean += var_shrink[k];
      vmean /= static_cast<double>(nh) * nh;  // variance of the mean of nh estimates
      for (int k = 0; k < 4; ++k) {
        G[k] = GS[k];
        const double ca = detmath::cos(GS[k].a);
        var_extra[k] = (have[k] ? var_shrink[k] : vmean) * ca * ca;
      }
    }
  }
  // Per-corner fallback: a corner whose fitted position is uncertain (few samples, an acute
  // corner, noise) keeps the refine_edges position -- unless both of its edges are long
  // (>= kFallbackExemptLength). On shorter edges lens distortion is negligible and the
  // straight-line refine_edges corner is a sound fallback. Between two long edges of a large distorted tag the refine_edges corner can be
  // pixels off (and the model mismatch inflates sd), so the bowed sub-pixel fit is kept.
  // Chosen on the differential suite (2000 scenes, 6816 tags: tags > 0.3 px worse than the
  // reference 7 -> 0, RMSE 0.1193 -> 0.1189 px) and checked on the accuracy gate (all-tag RMSE
  // 0.351 without fallback, 0.358 with, 0.663 reference; JPEG / 250+ px buckets unchanged).
  // Exemption length 48 -> 160 px (2000-frame gate: RMSE 0.406 -> 0.402, 250+ px unchanged;
  // differential: worst fast-minus-reference 0.46 -> 0.30 px on the CI aarch64 scene set).
  bool any_fallback = false, fell_back[4] = {false, false, false, false};
  for (int k = 0; k < 4; ++k) {
    const bool short_edges = F[(k + 3) & 3].len < kFallbackExemptLength || F[k].len < kFallbackExemptLength;
    if (short_edges && !(sd[k] <= kMaxCornerSd))
      nc[k][0] = c[k][0], nc[k][1] = c[k][1], any_fallback = true, fell_back[k] = true;
  }
  if (any_fallback && !homography_from_corners(nc, H)) return;
  // Corner covariance of the corners that keep the fitted position (calibrated in common.cpp).
  for (int k = 0; k < 4; ++k) {
    if (fell_back[k]) continue;  // refine_edges position kept: fallback covariance
    const int ka = (k + 3) & 3;
    const double va = G[ka].var_r_full(nc[k][0], nc[k][1]) + var_extra[ka];
    const double vb = G[k].var_r_full(nc[k][0], nc[k][1]) + var_extra[k];
    double cov[3];
    intersection_cov(G[ka], G[k], nc[k][0], nc[k][1], va, vb, cov);
    const double blur = std::sqrt(0.5 * (G[ka].s * G[ka].s + G[k].s * G[k].s));
    const double sat = std::clamp((std::max(G[ka].hi, G[k].hi) - 230.0) / 25.0, 0.0, 1.0);
    set_fitted_corner_cov(det, k, cov, blur, sat, min_side, any_fallback);
  }
  std::memcpy(det.corners, nc, sizeof nc);
  std::memcpy(det.homography, H, sizeof H);
  det.center[0] = H[2] / H[8];
  det.center[1] = H[5] / H[8];
}

}  // namespace orion::detail::fast
