// Corner fit for smeared tags, run on decoded tags only.
//
// Once motion smears a tag by most of a cell, neighbouring edges run into each other and there is no
// boundary left to locate. The decoded id says what the tag looks like, so it is drawn with the
// smear (a motion vector plus a Gaussian spread) and all of it is fitted to the pixels at once:
// homography, smear and grey levels, by robust Gauss-Newton.
//
// The drawing is a table over the tag plane, kNodes per cell. Its derivatives come with it: by the
// spread, spread * Laplacian (heat equation); by the motion vector b, the gradient of the mean of
// t * pattern(p + t b) over the exposure t in [-1/2, 1/2].
#include <algorithm>
#include <cmath>
#include <cstring>

#include "fast/fast_internal.h"
#include "fast/linear_solve.h"

namespace orion::detail::fast {
namespace {

typedef float v4f __attribute__((vector_size(16)));
inline v4f splat(float f) { return v4f{f, f, f, f}; }

constexpr int kNodes = 6, kCells = 12;  // cells -2 .. 9 of the 8 x 8 tag
constexpr int kTable = kNodes * kCells;
constexpr int kPad = 14;                 // nodes, > half the longest motion + 1
constexpr double kMaxMotion = 4;         // cells
constexpr int kWide = kTable + 2 * kPad;
constexpr int kSamples = 24;             // per axis, over the tag and most of its quiet zone
constexpr double kReach = 1.2;           // tag units (the border is at 1)
constexpr int kFirst = 6, kLast = kTable - kFirst;  // nodes the samples can touch

// Homography 0-7, motion 8 9, spread 10, black level, range, tone curve, light gradient.
enum { kMotion = 8, kSpread = 10, kBlack, kRange, kTone, kLightX, kLightY, kParams };

struct Node {
  v4f a;  // value, d/dx, d/dy, Laplacian (tag units; cells for the Laplacian)
  v4f b;  // d/d motion x, d/d motion y (cells)
};

// Distribution function of a bell of standard deviation 1 (a quadratic B-spline, support +-1.5 w).
inline double bell_cdf(double x) {
  const double t = std::clamp(x * .5 + 1.5, 0., 3.);  // width 2 = 1 / sqrt(3 / 12)
  if (t < 1) return t * t * t / 6;
  if (t < 2) return (((-2 * t + 9) * t - 9) * t + 3) / 6;
  const double r = 3 - t;
  return 1 - r * r * r / 6;
}

struct BlurFit {
  uint8_t cell[10][10];  // 1 = white, including the quiet zone
  alignas(16) float soft[kWide][kWide];
  alignas(16) float mean[kTable + 2][kTable + 4], moment[kTable + 2][kTable + 4];
  Node node[kTable][kTable];
  alignas(16) float x[kSamples * kSamples], y[kSamples * kSamples], val[kSamples * kSamples];
  int n = 0;
  double soft_spread = -1;
  double A[kParams][kParams + 1];
  double sum_sq = 0, sum_w = 0;

  // The pattern with only the Gaussian spread (cells).
  void soften(double spread) {
    if (spread == soft_spread) return;
    soft_spread = spread;
    float w[kTable][kCells];
    const double inv = 1 / spread;
    for (int i = 0; i < kTable; i++) {
      const double u = (i + .5) / kNodes;
      for (int c = 0; c < kCells; c++)
        w[i][c] = static_cast<float>((c ? bell_cdf((u - c) * inv) : 1) - (c < kCells - 1 ? bell_cdf((u - c - 1) * inv) : 0));
    }
    float rows[kCells][kTable];
    for (int r = 0; r < kCells; r++)
      for (int i = 0; i < kTable; i++) {
        float s = 0;
        for (int c = 0; c < kCells; c++) {
          const bool quiet = r < 2 || c < 2 || r > 9 || c > 9;
          s += w[i][c] * (quiet ? 1.f : float(cell[r - 1][c - 1]));
        }
        rows[r][i] = s;
      }
    for (auto& row : soft) std::fill(row, row + kWide, 1.f);
    for (int j = 0; j < kTable; j++) {
      float* out = soft[j + kPad] + kPad;
      std::fill(out, out + kTable, 0.f);
      for (int r = 0; r < kCells; r++) {
        const float f = w[j][r];
        if (f == 0) continue;
        for (int i = 0; i < kTable; i++) out[i] += f * rows[r][i];
      }
    }
  }

  // Draw the pattern smeared by (bx, by) cells. Rows and columns -1 and kTable are for differences.
  void smear(double bx, double by, double spread, bool with_moment) {
    soften(spread);
    const int taps = std::clamp(static_cast<int>(std::ceil(std::max(std::abs(bx), std::abs(by)) * 4)), 1, 12);
    std::memset(mean, 0, sizeof mean);
    if (with_moment) std::memset(moment, 0, sizeof moment);
    for (int k = 0; k < taps; k++) {
      const double t = (k + .5) / taps - .5, dx = t * bx * kNodes, dy = t * by * kNodes;
      const int ix = static_cast<int>(std::floor(dx)), iy = static_cast<int>(std::floor(dy));
      const float fx = static_cast<float>(dx - ix), fy = static_cast<float>(dy - iy), share = 1.f / static_cast<float>(taps);
      const float a = (1 - fx) * (1 - fy) * share, b = fx * (1 - fy) * share, c = (1 - fx) * fy * share, d = fx * fy * share;
      const float tf = static_cast<float>(t);
      for (int j = kFirst; j < kLast + 2; j++) {
        const float *p = soft[j + kPad - 1 + iy] + kPad - 1 + ix, *q = p + kWide;
        float *m = mean[j], *o = moment[j];
        if (with_moment)
          for (int i = kFirst; i < kLast + 2; i++) {
            const float v = a * p[i] + b * p[i + 1] + c * q[i] + d * q[i + 1];
            m[i] += v;
            o[i] += tf * v;
          }
        else
          for (int i = kFirst; i < kLast + 2; i++) m[i] += a * p[i] + b * p[i + 1] + c * q[i] + d * q[i + 1];
      }
    }
  }

  void differentiate() {
    constexpr float per_tag = 4 * kNodes * .5f, per_cell = kNodes * .5f, lap = kNodes * kNodes;
    for (int j = kFirst; j < kLast; j++) {
      const float *m = mean[j + 1] + 1, *up = mean[j] + 1, *dn = mean[j + 2] + 1;
      const float *o = moment[j + 1] + 1, *ou = moment[j] + 1, *od = moment[j + 2] + 1;
      for (int i = kFirst; i < kLast; i++) {
        node[j][i].a = v4f{m[i], (m[i + 1] - m[i - 1]) * per_tag, (dn[i] - up[i]) * per_tag,
                           (m[i + 1] + m[i - 1] + up[i] + dn[i] - 4 * m[i]) * lap};
        node[j][i].b = v4f{(o[i + 1] - o[i - 1]) * per_cell, (od[i] - ou[i]) * per_cell, 0, 0};
      }
    }
  }

  // Table position of tag coordinates: node index and fraction.
  static int place(float t, float& f) {
    const float u = std::clamp((t + 1) * (4 * kNodes) + (2 * kNodes - .5f), float(kFirst), kLast - 1.01f);
    const int i = static_cast<int>(u);
    f = u - static_cast<float>(i);
    return i;
  }

  bool sample(const Img& im, const double* H) {
    n = 0;
    for (int j = 0; j < kSamples; j++)
      for (int i = 0; i < kSamples; i++) {
        const double u = ((i + .5) * 2 / kSamples - 1) * kReach, v = ((j + .5) * 2 / kSamples - 1) * kReach;
        const double w = 1 / (H[6] * u + H[7] * v + 1);
        const double X = (H[0] * u + H[1] * v + H[2]) * w, Y = (H[3] * u + H[4] * v + H[5]) * w;
        if (!(X >= 0 && Y >= 0 && X < im.w - 1.01 && Y < im.h - 1.01)) continue;
        const int ix = static_cast<int>(X), iy = static_cast<int>(Y);
        const float fx = static_cast<float>(X - ix), fy = static_cast<float>(Y - iy);
        const uint8_t* p = im.buf + static_cast<ptrdiff_t>(iy) * im.stride + ix;
        const float a = p[0] + fx * (p[1] - p[0]), b = p[im.stride] + fx * (p[im.stride + 1] - p[im.stride]);
        x[n] = static_cast<float>(u);
        y[n] = static_cast<float>(v);
        val[n++] = a + fy * (b - a);
      }
    return n >= kSamples * kSamples * 3 / 4;
  }

  // Unexplained variance of the samples for a trial smear at the starting homography.
  double misfit(double bx, double by, double spread) {
    smear(bx, by, spread, false);
    float st = 0, stt = 0, sv = 0, svt = 0, svv = 0;
    int m = 0;
    for (int i = 0; i < n; i += 2, m++) {
      float fx, fy;
      const int u = place(x[i], fx) + 1, w = place(y[i], fy) + 1;
      const float *p = mean[w] + u, *q = mean[w + 1] + u;
      const float a = p[0] + fx * (p[1] - p[0]), b = q[0] + fx * (q[1] - q[0]), t = a + fy * (b - a), v = val[i] - 128;
      st += t, stt += t * t, sv += v, svt += v * t, svv += v * v;
    }
    const float im = 1.f / static_cast<float>(m), vt = stt - st * st * im, cv = svt - st * sv * im;
    return svv - sv * sv * im - (cv > 0 && vt > 0 ? cv * cv / vt : 0);
  }

  // Robust cost at z; leaves the normal equations of a step from z in A. `anchor`: starting smear.
  // `stride` 2: from every other sample.
  double linearize(const double* z, const double* anchor, double wide, int stride) {
    smear(z[kMotion], z[kMotion + 1], z[kSpread], true);
    differentiate();
    const double range = std::max(30., std::abs(z[kRange])), sigma = wide * std::max(2.5, .05 * range), is = 1 / sigma;
    v4f S[kParams + 1][5];  // row a, columns from a / 4 * 4; the last column block starts with the residual
    std::memset(S, 0, sizeof S);
    float cost = 0, sq = 0, sw = 0;
    float f[kParams];
    for (int j = 0; j < kParams; j++) f[j] = static_cast<float>(z[j]);
    for (int i = 0; i < n; i += stride) {
      const float X = x[i], Y = y[i], w = 1 / (1 + f[6] * X + f[7] * Y);
      const float u = ((1 + f[0]) * X + f[1] * Y + f[2]) * w, v = (f[3] * X + (1 + f[4]) * Y + f[5]) * w;
      float fx, fy;
      const int c = place(u, fx), r = place(v, fy);
      const Node *p = node[r] + c, *q = node[r + 1] + c;
      const float w00 = (1 - fx) * (1 - fy), w01 = fx * (1 - fy), w10 = (1 - fx) * fy, w11 = fx * fy;
      const v4f a = p[0].a * splat(w00) + p[1].a * splat(w01) + q[0].a * splat(w10) + q[1].a * splat(w11);
      const v4f b = p[0].b * splat(w00) + p[1].b * splat(w01) + q[0].b * splat(w10) + q[1].b * splat(w11);
      const float t = a[0], bump = t * (1 - t);
      const float e = val[i] - (f[kBlack] + f[kRange] * t + f[kTone] * bump + f[kLightX] * X + f[kLightY] * Y);
      const float re = e * static_cast<float>(is), g = 1 / (1 + re * re), W = g * g;
      cost += re * re * g;
      sq += W * e * e;
      sw += W;
      const float k = f[kRange] + f[kTone] * (1 - 2 * t), kx = k * a[1] * w, ky = k * a[2] * w, kp = -(kx * u + ky * v);
      const v4f J[5] = {{kx * X, kx * Y, kx, ky * X}, {ky * Y, ky, kp * X, kp * Y},
                        {k * b[0], k * b[1], k * f[kSpread] * a[3], 1}, {t, bump, X, Y}, {e, 0, 0, 0}};
      for (int j = 0; j < kParams; j++) {
        const v4f wj = splat(W * J[j >> 2][j & 3]);
        for (int m = j >> 2; m < 5; m++) S[j][m] += wj * J[m];
      }
    }
    for (int j = 0; j < kParams; j++)
      for (int m = j; m <= kParams; m++) A[j][m] = S[j][m >> 2][m & 3];
    sum_sq = sq, sum_w = sw;
    // Weak priors: flat perspective, the starting smear, a mild tone curve and even light.
    double total = cost;
    const auto prior = [&](int j, double strength, double at) {
      const double m = strength * n / stride, d = z[j] - at;
      total += m * d * d * is * is;
      A[j][j] += m;
      A[j][kParams] -= m * d;
    };
    const double r2 = range * range;
    prior(6, .03 * r2, 0), prior(7, .03 * r2, 0);
    prior(kSpread, .01 * r2, anchor[kSpread]);
    prior(kMotion, .0001 * r2, anchor[kMotion]), prior(kMotion + 1, .0001 * r2, anchor[kMotion + 1]);
    prior(kTone, .002, 0), prior(kLightX, .001, 0), prior(kLightY, .001, 0);
    return total;
  }
};

constexpr double kCornerX[4] = {-1, 1, 1, -1}, kCornerY[4] = {1, 1, -1, -1};

}  // namespace

bool fit_smeared_tag(const Img& im, const FamilyInfo& fam, int id, const double Hin[9], PatternCorners& out, TagSmear& smear) {
  if (fam.nbits != 36 || fam.width_at_border != 8 || fam.reversed_border || !(std::abs(Hin[8]) > 1e-9)) return false;
  static thread_local BlurFit f;
  f.soft_spread = -1;
  std::memset(f.cell, 1, sizeof f.cell);
  for (int i = 1; i <= 8; i++) std::memset(f.cell[i] + 1, 0, 8);
  const uint64_t code = fam.codes[static_cast<size_t>(id)];
  for (int i = 0; i < 36; i++) f.cell[1 + fam.bit_y[i]][1 + fam.bit_x[i]] = (code >> (35 - i)) & 1;
  double H[9];
  for (int i = 0; i < 9; i++) H[i] = Hin[i] / Hin[8];
  const double cell_px = .25 * std::sqrt(std::abs(H[0] * H[4] - H[1] * H[3]));
  if (!(cell_px > 1) || !f.sample(im, H)) return false;

  // Starting smear: the best of eight directions, then of the lengths and directions around it.
  double z[kParams] = {};
  z[kSpread] = std::clamp(.6 / cell_px, .1, .5);
  static constexpr double dir[8][2] = {{1, 0}, {.924, .383}, {.707, .707}, {.383, .924},
                                       {0, 1}, {-.383, .924}, {-.707, .707}, {-.924, .383}};
  double best = f.misfit(0, 0, z[kSpread]), length = 0;
  int way = 0;
  const auto attempt = [&](double len, int d) {
    const double e = f.misfit(len * dir[d & 7][0], len * dir[d & 7][1], z[kSpread]);
    if (e < best) best = e, length = len, way = d & 7;
  };
  for (int d = 0; d < 8; d++) attempt(1.2, d);
  if (length > 0) {
    const int d = way;
    for (double len : {.6, 1.8}) attempt(len, d);
    if (length > 1.5) attempt(2.4, d);
    attempt(length, way + 1), attempt(length, way + 7);
  } else {
    for (int d = 0; d < 8; d += 2) attempt(.6, d);
    if (length == 0) return false;
  }
  z[kMotion] = length * dir[way][0];
  z[kMotion + 1] = length * dir[way][1];
  const auto [lo, hi] = std::minmax_element(f.val, f.val + f.n);
  z[kBlack] = *lo;
  z[kRange] = *hi - *lo;
  double anchor[kParams];
  std::memcpy(anchor, z, sizeof z);

  // Gauss-Newton with a robust scale that narrows from 4x to 1x, so a start up to a third of a cell
  // off still settles in the right place.
  double kept[kParams][kParams + 1];
  for (double wide : {4., 2., 1.}) {
    const int stride = wide > 1 ? 2 : 1;
    double cost = f.linearize(z, anchor, wide, stride), lambda = 1e-3;
    for (int it = 0; it < (wide > 1 ? 3 : 6); it++) {
      std::memcpy(kept, f.A, sizeof kept);
      double dz[kParams], next[kParams], step = 0;
      for (int j = 0; j < kParams; j++) f.A[j][j] = f.A[j][j] * (1 + lambda) + 1e-6;
      if (!solve<kParams>(f.A, dz)) return false;
      for (int j = 0; j < kParams; j++) next[j] = z[j] + dz[j];
      for (int j = 0; j < 6; j++) step = std::max(step, std::abs(dz[j]));
      next[kSpread] = std::clamp(next[kSpread], .06, 1.2);
      const double sq = f.sum_sq, sw = f.sum_w;
      const bool inside = std::abs(next[kMotion]) < kMaxMotion && std::abs(next[kMotion + 1]) < kMaxMotion;
      const double c = inside ? f.linearize(next, anchor, wide, stride) : 1e300;
      if (c < cost) {
        cost = c, lambda = std::max(1e-5, lambda * .2);
        std::memcpy(z, next, sizeof z);
      } else {
        std::memcpy(f.A, kept, sizeof kept);
        f.sum_sq = sq, f.sum_w = sw, lambda *= 10;
      }
      if (step < (wide > 1 ? .01 : .002)) break;
    }
  }
  if (!(z[kRange] > 5)) return false;
  smear.motion = std::sqrt(z[kMotion] * z[kMotion] + z[kMotion + 1] * z[kMotion + 1]);
  smear.spread = z[kSpread];
  smear.misfit = std::sqrt(f.sum_sq / std::max(1e-6, f.sum_w)) / z[kRange];
  smear.agreement = f.sum_w / f.n;

  // The image point H(p) turned out to be the tag point W(p), so the true homography is H W^-1.
  const double W[9] = {1 + z[0], z[1], z[2], z[3], 1 + z[4], z[5], z[6], z[7], 1};
  const double I[9] = {W[4] - W[5] * W[7], W[2] * W[7] - W[1], W[1] * W[5] - W[2] * W[4],
                       W[5] * W[6] - W[3], W[0] - W[2] * W[6], W[2] * W[3] - W[0] * W[5],
                       W[3] * W[7] - W[4] * W[6], W[1] * W[6] - W[0] * W[7], W[0] * W[4] - W[1] * W[3]};
  double N[9];
  for (int i = 0; i < 3; i++)
    for (int j = 0; j < 3; j++) N[3 * i + j] = H[3 * i] * I[j] + H[3 * i + 1] * I[3 + j] + H[3 * i + 2] * I[6 + j];
  if (!(std::abs(N[8]) > 1e-9)) return false;
  double unused[kParams];
  if (!solve<kParams>(f.A, unused)) return false;
  // Samples closer together than a pixel are not independent.
  const double spacing = kReach * 2 / kSamples * 4 * cell_px;
  const double var = f.sum_sq / std::max(1e-6, f.sum_w) / std::min(1., spacing * spacing);
  for (int c = 0; c < 4; c++) {
    const double u = kCornerX[c], v = kCornerY[c], w = (N[6] * u + N[7] * v) / N[8] + 1;
    if (!(w > .05)) return false;
    const double X = (N[0] * u + N[1] * v + N[2]) / N[8] / w, Y = (N[3] * u + N[4] * v + N[5]) / N[8] / w;
    out.corners[c][0] = X;
    out.corners[c][1] = Y;
    // Covariance of the corner's displacement in the tag, then through the homography.
    double t[2][kParams] = {{u, v, 1, 0, 0, 0, -u * u, -u * v}, {0, 0, 0, u, v, 1, -u * v, -v * v}}, C[3] = {};
    for (int j = 0; j < kParams; j++) {
      for (auto& row : t)
        for (int k = 0; k < j; k++) row[j] -= f.A[k][j] / f.A[k][k] * row[k];
      C[0] += t[0][j] * t[0][j] / f.A[j][j];
      C[1] += t[0][j] * t[1][j] / f.A[j][j];
      C[2] += t[1][j] * t[1][j] / f.A[j][j];
    }
    const double xu = (N[0] - X * N[6]) / N[8] / w, xv = (N[1] - X * N[7]) / N[8] / w;
    const double yu = (N[3] - Y * N[6]) / N[8] / w, yv = (N[4] - Y * N[7]) / N[8] / w;
    out.cov[c][0] = var * (xu * xu * C[0] + 2 * xu * xv * C[1] + xv * xv * C[2]);
    out.cov[c][1] = var * (xu * yu * C[0] + (xu * yv + xv * yu) * C[1] + xv * yv * C[2]);
    out.cov[c][2] = var * (yu * yu * C[0] + 2 * yu * yv * C[1] + yv * yv * C[2]);
    // Errors of the smear model (tone curve, uneven motion) grow with the motion.
    constexpr double kModel = .038 / 4;  // cells to tag units
    const double mx = xu * z[kMotion] + xv * z[kMotion + 1], my = yu * z[kMotion] + yv * z[kMotion + 1];
    out.blur[c][0] = out.blur[c][2] = kModel * kModel * (mx * mx + my * my);
    out.blur[c][1] = 0;
  }
  // Below about 0.7 cells the boundaries stay apart and locating each of them is more precise.
  return smear.agreement > .5 && smear.motion > .7;
}

}  // namespace orion::detail::fast
