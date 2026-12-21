// Whole-pattern corner fit, run on decoded tags only.
//
// Once the id is known, so is the colour of every cell. Each boundary between a black and a white
// cell is measured along the tag axis it crosses, which makes its displacement linear in the eight
// parameters of a small homography in the tag frame. Interior boundaries keep the fit anchored when
// an outer edge is hidden or smeared. Boundaries are located by the area under the normalised
// profile, which is unbiased for any symmetric blur; the steepest step is not (a motion ramp has
// no single steepest step).
//
// The second stage adds, per axis, a cubic displacement field for lens curvature (its prior widens
// with tag size, so small tags stay on the plain homography; where it moves the corners much, the
// boundaries are measured again around it) and one shrink offset: a tone curve
// applied after blur moves every boundary towards black by the same amount, whichever way it faces.
#include <algorithm>
#include <cmath>
#include <cstring>

#include "fast/fast_internal.h"
#include "fast/linear_solve.h"

namespace orion::detail::fast {
namespace {

typedef float v4f __attribute__((vector_size(16)));
inline v4f load(const float* p) {
  v4f v;
  std::memcpy(&v, p, sizeof v);
  return v;
}

constexpr int kCubic = 10;
constexpr int kFit = kCubic + 1;  // + shrink
// 72 lines cells per axis: 16 outer ones with up to four samples, 56 inner ones with two.
constexpr int kMaxObs = 16 * 4 + 56 * 2;

// Corner displacement by lens curvature above which the boundaries are measured again (tag units; a cell is 0.25).
constexpr double kRemeasure = .03;
constexpr double kCornerX[4] = {-1, 1, 1, -1}, kCornerY[4] = {1, 1, -1, -1};

inline void cubic_terms(double x, double y, double* t) {
  t[0] = 1, t[1] = x, t[2] = y, t[3] = x * x, t[4] = x * y, t[5] = y * y;
  t[6] = t[3] * x, t[7] = t[3] * y, t[8] = x * t[5], t[9] = t[5] * y;
}

// Boundaries crossed by one tag axis. shift is in tag units, px converts it to pixels of
// perpendicular edge motion. Arrays are padded to whole vectors with zero weight.
struct Axis {
  int n = 0;
  alignas(16) float x[kMaxObs], y[kMaxObs], shift[kMaxObs], weight[kMaxObs], px[kMaxObs], sign[kMaxObs];
  void pad() {
    for (int i = n; i & 3; i++) x[i] = y[i] = shift[i] = weight[i] = px[i] = sign[i] = 0;
  }
};

// Add the normal equations of K columns (col[K] = shift) with Geman-McClure weights to A.
template <int K>
void accumulate(const Axis& o, const float (&col)[K + 1][kMaxObs], const double* q, double scale, double (&A)[K][K + 1]) {
  v4f S[K][K + 1];
  std::memset(S, 0, sizeof S);
  const float is = static_cast<float>(1 / scale);
  v4f qf[K];
  for (int j = 0; j < K; j++) {
    const float f = static_cast<float>(q[j]);
    qf[j] = v4f{f, f, f, f};
  }
  for (int i = 0; i < o.n; i += 4) {
    v4f t[K + 1];
    for (int j = 0; j <= K; j++) t[j] = load(col[j] + i);
    v4f e = t[K];
    for (int j = 0; j < K; j++) e -= qf[j] * t[j];
    const v4f px = load(o.px + i), r = e * px * is;
    const v4f g = 1.f / (1.f + r * r);
    const v4f w = g * g * load(o.weight + i) * px * px;
    for (int j = 0; j < K; j++) {
      const v4f wj = w * t[j];
      for (int k = j; k <= K; k++) S[j][k] += wj * t[k];
    }
  }
  for (int j = 0; j < K; j++)
    for (int k = j; k <= K; k++) A[j][k] = (double(S[j][k][0]) + S[j][k][1]) + (double(S[j][k][2]) + S[j][k][3]);
}

struct PatternFit {
  explicit PatternFit(const Img& image) : im(image) {}
  Img im;
  uint8_t cell[10][10];  // 1 = white, including the quiet zone
  double H[9];
  Axis obs[2];
  double bow[2][kFit] = {};
  double moved = 0;
  double corner_var[2][4];  // per axis, of the corner displacement, in tag units^2
  double sum_sq = 0, sum_w = 0;
  bool curved = false;  // measure around the bowed positions, not the flat ones
  double blur2[2] = {};  // per axis: squared edge spread beyond that of a sharp edge, px^2

  // Displacement of the tag point (x, y) by the curvature field, tag units.
  void displace(double x, double y, double (&d)[2]) const {
    double t[kCubic];
    cubic_terms(x, y, t);
    for (int axis = 0; axis < 2; axis++) {
      d[axis] = 0;
      for (int j = 0; j < kCubic; j++) d[axis] += bow[axis][j] * t[j];
    }
  }

  // Largest difference in corner displacement from `before` (null: from none), tag units.
  double corner_change(const PatternFit* before) const {
    double change = 0;
    for (int i = 0; i < 4; i++) {
      double d[2], e[2] = {0, 0};
      displace(kCornerX[i], kCornerY[i], d);
      if (before) before->displace(kCornerX[i], kCornerY[i], e);
      change = std::max({change, std::abs(d[0] - e[0]), std::abs(d[1] - e[1])});
    }
    return change;
  }

  bool measure(double reach_cells, int outer_samples) {
    int tried = 0;
    const float reach = static_cast<float>(reach_cells * .25);
    for (int axis = 0; axis < 2; axis++) {
      Axis& o = obs[axis];
      int n = 0;
      float spread = 0;
      for (int line = 0; line <= 8; line++)
        for (int along = 0; along < 8; along++) {
          const int before = axis ? cell[line][along + 1] : cell[along + 1][line];
          const int after = axis ? cell[line + 1][along + 1] : cell[along + 1][line + 1];
          if (before == after) continue;
          const int samples = line == 0 || line == 8 ? outer_samples : 2;
          for (int s = 0; s < samples; s++) {
            const double at = samples == 2 ? (s ? .7 : .3) : (s + .5) / samples;
            const double u = line * .25 - 1, v = (along + at) * .25 - 1;
            const double tx = axis ? v : u, ty = axis ? u : v;
            double d[2] = {0, 0};
            if (curved) displace(tx, ty, d);
            const double x = tx + d[0], y = ty + d[1];
            tried++;
            const double iw = 1 / (H[6] * x + H[7] * y + 1);
            const double X = (H[0] * x + H[1] * y + H[2]) * iw, Y = (H[3] * x + H[4] * y + H[5]) * iw;
            const float ax = float((H[axis] - X * H[6 + axis]) * iw), ay = float((H[3 + axis] - Y * H[6 + axis]) * iw);
            const float bx = float((H[1 - axis] - X * H[7 - axis]) * iw), by = float((H[4 - axis] - Y * H[7 - axis]) * iw);
            const float alen = std::sqrt(ax * ax + ay * ay), blen = std::sqrt(bx * bx + by * by);
            if (!(alen > 4 && blen > 1 && alen < 1e5f)) continue;
            const int half = std::clamp(static_cast<int>(reach * alen + .5f), 1, 6);
            const float step = std::max(1.f, reach * alen / half) / alen;
            const float sx = ax * step, sy = ay * step, ends = half + .5f;
            const float ex = std::abs(sx * ends), ey = std::abs(sy * ends);
            if (!(X - ex >= .01 && Y - ey >= .01 && X + ex < im.w - 1.01 && Y + ey < im.h - 1.01)) continue;
            const int taps = 2 * half + 2;
            // Positions relative to an integer origin keep float precision on wide images.
            const int ox = static_cast<int>(X), oy = static_cast<int>(Y);
            const float px0 = float(X - ox) - sx * ends + 64.f, py0 = float(Y - oy) - sy * ends + 64.f;
            const bool near = ex < 60 && ey < 60;
            if (!near) continue;
            const uint8_t* base = im.buf + static_cast<ptrdiff_t>(oy - 64) * im.stride + (ox - 64);
            float val[14];
            for (int k = 0; k < taps; k++) {
              const float px = px0 + sx * k, py = py0 + sy * k;
              const int ix = static_cast<int>(px), iy = static_cast<int>(py);
              const float fx = px - ix, fy = py - iy;
              const uint8_t* p = base + static_cast<ptrdiff_t>(iy) * im.stride + ix;
              const float a = p[0] + fx * (p[1] - p[0]);
              const float b = p[im.stride] + fx * (p[im.stride + 1] - p[im.stride]);
              val[k] = a + fy * (b - a);
            }
            float lo = val[0], hi = val[taps - 1];
            if (half > 1) lo = .5f * (lo + val[1]), hi = .5f * (hi + val[taps - 2]);
            const float range = hi - lo;  // signed: white follows black when positive
            if (!((before ? -range : range) > 10)) continue;
            float area = 0;
            const float inv = 1 / range;
            float width = 0;
            for (int k = 0; k < taps; k++) {
              const float level = std::clamp((val[k] - lo) * inv, 0.f, 1.f);
              area += level;
              width += level * (1 - level);
            }
            spread += width * step * alen;
            o.x[n] = float(tx);
            o.y[n] = float(ty);
            o.shift[n] = (half + 1 - area) * step + float(d[axis]);
            o.weight[n] = std::min(1.f, std::abs(range) / 120);
            o.px[n] = std::abs(ax * by - ay * bx) / blen;
            o.sign[n++] = before ? -1.f : 1.f;
          }
        }
      o.n = n;
      o.pad();
      const double mean = spread / std::max(1, n);
      blur2[axis] = std::max(0.0, mean * mean - .45 * .45);
    }
    return obs[0].n >= 10 && obs[1].n >= 10 && (obs[0].n + obs[1].n) * 5 >= tried * 2;
  }

  // Share of the boundary weight that agrees with H (within about a pixel), over the whole tag;
  // `worst` = the quadrant with the lowest share, `low` = that share. After homography().
  double agreement(int& worst, double& low) const {
    double good[4] = {}, all[4] = {1e-9, 1e-9, 1e-9, 1e-9};
    for (const Axis& o : obs)
      for (int i = 0; i < o.n; i++) {
        const double e = o.shift[i] * o.px[i], g = 1 / (1 + e * e);
        const int q = (o.x[i] > 0) + 2 * (o.y[i] > 0);
        good[q] += g * g * o.weight[i];
        all[q] += o.weight[i];
      }
    low = 2;
    for (int q = 0; q < 4; q++)
      if (good[q] < low * all[q]) low = good[q] / all[q], worst = q;
    return good[0] + good[1] + good[2] + good[3];
  }

  void ignore_quadrant(int q) {
    for (Axis& o : obs)
      for (int i = 0; i < o.n; i++)
        if ((o.x[i] > 0) + 2 * (o.y[i] > 0) == q) o.weight[i] = 0;
  }

  bool homography(double scale) {
    float col[2][6][kMaxObs];
    for (int axis = 0; axis < 2; axis++) {
      const Axis& o = obs[axis];
      for (int i = 0; i < ((o.n + 3) & ~3); i++) {
        const float t = axis ? o.y[i] : o.x[i];
        col[axis][0][i] = o.x[i];
        col[axis][1][i] = o.y[i];
        col[axis][2][i] = 1;
        col[axis][3][i] = -t * o.x[i];
        col[axis][4][i] = -t * o.y[i];
        col[axis][5][i] = o.shift[i];
      }
    }
    double q[8] = {};
    for (int it = 0; it < 4; it++) {
      double A[8][9] = {};
      for (int axis = 0; axis < 2; axis++) {
        const int id[6] = {3 * axis, 3 * axis + 1, 3 * axis + 2, 6, 7, 8};
        double part[5][6], qa[5];
        for (int j = 0; j < 5; j++) qa[j] = q[id[j]];
        accumulate<5>(obs[axis], col[axis], qa, scale, part);
        for (int j = 0; j < 5; j++)
          for (int k = j; k <= 5; k++) A[id[j]][id[k]] += part[j][k];
      }
      for (int j = 0; j < 8; j++) A[j][j] += j < 6 ? .02 : 2.;
      if (!solve<8>(A, q)) return false;
    }
    moved = 0;  // largest corner correction, tag units (a cell is 0.25)
    for (int j = 0; j < 6; j++) moved = std::max(moved, std::abs(q[j]));
    const double T[9] = {1 + q[0], q[1], q[2], q[3], 1 + q[4], q[5], q[6], q[7], 1};
    double N[9];
    for (int i = 0; i < 3; i++)
      for (int j = 0; j < 3; j++) N[3 * i + j] = H[3 * i] * T[j] + H[3 * i + 1] * T[3 + j] + H[3 * i + 2] * T[6 + j];
    if (!(N[8] > .2)) return false;
    for (int i = 0; i < 9; i++) H[i] = N[i] / N[8];
    // Leave the residual displacements for the next stage.
    for (int axis = 0; axis < 2; axis++)
      for (int i = 0; i < obs[axis].n; i++) {
        double s = 0;
        const int id[5] = {3 * axis, 3 * axis + 1, 3 * axis + 2, 6, 7};
        for (int j = 0; j < 5; j++) s += q[id[j]] * col[axis][j][i];
        obs[axis].shift[i] -= float(s);
      }
    return true;
  }

  bool curvature() {
    sum_sq = sum_w = 0;
    double mean = 0;
    for (const Axis& o : obs)
      for (int i = 0; i < o.n; i++) mean += o.px[i];
    mean /= obs[0].n + obs[1].n;
    const double rel = mean / 100, r2 = 4 * rel * rel, r3 = 2 * rel * rel * rel;
    for (int axis = 0; axis < 2; axis++) {
      const Axis& o = obs[axis];
      float col[kFit + 1][kMaxObs];
      for (int i = 0; i < ((o.n + 3) & ~3); i++) {
        double t[kCubic];
        cubic_terms(o.x[i], o.y[i], t);
        for (int j = 0; j < kCubic; j++) col[j][i] = float(t[j]);
        col[kCubic][i] = o.px[i] > 0 ? -o.sign[i] * float(mean) / o.px[i] : 0;
        col[kFit][i] = o.shift[i];
      }
      double* q = bow[axis];
      for (int it = 0; it < 4; it++) {
        double A[kFit][kFit + 1];
        accumulate<kFit>(o, col, q, it < 2 ? 1. : .4, A);
        const double ridge = .02 * mean * mean;
        for (int j = 0; j < kCubic; j++)
          A[j][j] += ridge / (j < 3 ? 1. : std::max(1e-6, j < 6 ? r2 * r2 : r3 * r3));
        A[kCubic][kCubic] += .05 * mean * mean;
        if (!solve<kFit>(A, q)) return false;
        if (it < 3) continue;
        // Residuals of the final weights, and t' A^-1 t from the triangular factor left in A.
        for (int i = 0; i < o.n; i++) {
          double e = col[kFit][i];
          for (int j = 0; j < kFit; j++) e -= q[j] * col[j][i];
          e *= o.px[i];
          const double g = 1 / (1 + e * e / .16);
          sum_sq += g * g * o.weight[i] * e * e;
          sum_w += g * g * o.weight[i];
        }
        for (int c = 0; c < 4; c++) {
          double t[kFit] = {};
          cubic_terms(kCornerX[c], kCornerY[c], t);
          corner_var[axis][c] = 0;
          for (int j = 0; j < kFit; j++) {
            for (int k = 0; k < j; k++) t[j] -= A[k][j] / A[k][k] * t[k];
            corner_var[axis][c] += t[j] * t[j] / A[j][j];
          }
        }
      }
    }
    return true;
  }
};

}  // namespace

bool fit_tag_pattern(const Img& im, const FamilyInfo& fam, int id, const double Hin[9], PatternCorners& out) {
  if (fam.nbits != 36 || fam.width_at_border != 8 || fam.reversed_border || !(std::abs(Hin[8]) > 1e-9)) return false;
  PatternFit f(im);
  std::memset(f.cell, 1, sizeof f.cell);
  for (int i = 1; i <= 8; i++) std::memset(f.cell[i] + 1, 0, 8);
  const uint64_t code = fam.codes[static_cast<size_t>(id)];
  for (int i = 0; i < 36; i++) f.cell[1 + fam.bit_y[i]][1 + fam.bit_x[i]] = (code >> (35 - i)) & 1;
  for (int i = 0; i < 9; i++) f.H[i] = Hin[i] / Hin[8];
  const double area = std::abs(f.H[0] * f.H[4] - f.H[1] * f.H[3]);  // about a quarter of the tag's
  // A poor starting quad (an occluded corner, a strongly curved edge) needs more than one step.
  for (int round = 0; round < 4 && (round == 0 || f.moved > .04); round++)
    if (!f.measure(.5, 2) || !f.homography(round ? 1.2 : std::max(1.2, .06 * std::sqrt(area)))) return false;
  const int outer = area > 25 * 25 ? 4 : 2;
  if (!f.measure(.4, outer) || !f.homography(.6)) return false;
  // Something dark at a corner of the tag can hold that corner cells away from its place, in a
  // local minimum. Refit from the other three quadrants and keep what explains more boundaries.
  int worst = 0;
  double low = 0;
  const double score = f.agreement(worst, low);
  if (low < .5) {
    PatternFit g = f;
    bool ok = true;
    for (int round = 0; ok && round < 5; round++) {
      ok = g.measure(.5, 2);
      if (ok && round < 3) g.ignore_quadrant(worst);
      ok = ok && g.homography(1.2);
    }
    int other = 0;
    double other_low = 0;
    if (ok && g.measure(.4, outer) && g.homography(.6) && g.agreement(other, other_low) > score) f = g;
  }
  if (!f.curvature()) return false;
  // Boundaries bowed further than the reach above were not measured, and the corners behind them
  // extrapolated (steep tags behind a wide lens): look again around the bowed positions until the
  // corners stay put.
  double change = f.corner_change(nullptr);
  for (int round = 0; round < 4 && change > (round ? .01 : kRemeasure); round++) {
    PatternFit g = f;
    g.curved = true;
    if (!g.measure(.4, outer) || !g.curvature()) break;
    change = g.corner_change(&f);
    f = g;
  }
  const double var = f.sum_sq / std::max(1e-6, f.sum_w);
  for (int i = 0; i < 4; i++) {
    double d[2];
    f.displace(kCornerX[i], kCornerY[i], d);
    const double x = kCornerX[i] + d[0], y = kCornerY[i] + d[1], w = f.H[6] * x + f.H[7] * y + 1;
    if (!(w > .05)) return false;
    const double X = (f.H[0] * x + f.H[1] * y + f.H[2]) / w, Y = (f.H[3] * x + f.H[4] * y + f.H[5]) / w;
    out.corners[i][0] = X;
    out.corners[i][1] = Y;
    const double xu = (f.H[0] - X * f.H[6]) / w, xv = (f.H[1] - X * f.H[7]) / w;
    const double yu = (f.H[3] - Y * f.H[6]) / w, yv = (f.H[4] - Y * f.H[7]) / w;
    for (int j = 0, r = 0; r < 2; r++)
      for (int c = r; c < 2; c++, j++) {
        const double u[2] = {xu, yu}, v[2] = {xv, yv};
        out.blur[i][j] = u[r] * u[c] / (xu * xu + yu * yu) * f.blur2[0] +
                         v[r] * v[c] / (xv * xv + yv * yv) * f.blur2[1];
      }
    const double vu = var * f.corner_var[0][i], vv = var * f.corner_var[1][i];
    out.cov[i][0] = xu * xu * vu + xv * xv * vv;
    out.cov[i][1] = xu * yu * vu + xv * yv * vv;
    out.cov[i][2] = yu * yu * vu + yv * yv * vv;
  }
  return true;
}

}  // namespace orion::detail::fast
