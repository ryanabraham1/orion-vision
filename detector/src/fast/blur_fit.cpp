// Corner fit for smeared tags, run on decoded tags only.
//
// Once motion smears a tag by most of a cell, neighbouring edges run into each other and there is no
// boundary left to locate. The decoded id says what the tag looks like, so it is drawn with the
// smear (a motion vector plus a Gaussian spread) and all of it is fitted to the pixels at once:
// homography, smear and grey levels, by robust Gauss-Newton.
//
// The drawing is a table over the tag plane, kNodes per cell. Derivatives are differences of it: by the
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
inline v4f load(const float* p) {
  v4f v;
  std::memcpy(&v, p, sizeof v);
  return v;
}
inline float dot(v4f a, v4f b) {
  const v4f p = a * b;
  return (p[0] + p[1]) + (p[2] + p[3]);
}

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
  alignas(16) float x[kSamples * kSamples], y[kSamples * kSamples], val[kSamples * kSamples];
  alignas(16) float column[kParams + 4][kSamples * kSamples] = {}, weight[kSamples * kSamples];
  int n = 0;
  double soft_spread = -1;
  double A[kParams][kParams + 1];
  double sum_sq = 0, sum_w = 0;

  // The pattern with only the Gaussian spread (cells).
  void soften(double spread) {
    if (spread == soft_spread) return;
    soft_spread = spread;
    // Share of cell c at node i; the edges it depends on repeat from cell to cell.
    float edge[2 * kTable], w[kCells][kTable];
    const double inv = 1 / spread;
    for (int k = 0; k < 2 * kTable; k++) edge[k] = static_cast<float>(bell_cdf((k - kTable + .5) / kNodes * inv));
    for (int c = 0; c < kCells; c++)
      for (int i = 0; i < kTable; i++) w[c][i] = edge[i - c * kNodes + kTable] - edge[i - (c + 1) * kNodes + kTable];
    float rows[kCells][kTable];
    for (int r = 0; r < kCells; r++) {
      std::fill(rows[r], rows[r] + kTable, 1.f);
      for (int c = 2; c < 10 && r >= 2 && r < 10; c++)
        if (!cell[r - 1][c - 1])
          for (int i = 0; i < kTable; i++) rows[r][i] -= w[c][i];
    }
    for (auto& row : soft) std::fill(row, row + kWide, 1.f);
    for (int j = 0; j < kTable; j++) {
      float* out = soft[j + kPad] + kPad;
      for (int r = 2; r < 10; r++) {  // the rest is white
        const float f = w[r][j];
        if (f == 0) continue;
        for (int i = 0; i < kTable; i++) out[i] -= f * (1 - rows[r][i]);
      }
    }
  }

  // Draw the pattern smeared by (bx, by) cells. Rows and columns -1 and kTable are for differences.
  void smear(double bx, double by, double spread) {
    soften(spread);
    const int taps = count_taps(bx, by);
    std::memset(mean, 0, sizeof mean);
    std::memset(moment, 0, sizeof moment);
    for (int k = 0; k < taps; k++) {
      const double t = (k + .5) / taps - .5, dx = t * bx * kNodes, dy = t * by * kNodes;
      const int ix = static_cast<int>(std::floor(dx)), iy = static_cast<int>(std::floor(dy));
      const float fx = static_cast<float>(dx - ix), fy = static_cast<float>(dy - iy), share = 1.f / static_cast<float>(taps);
      const float a = (1 - fx) * (1 - fy) * share, b = fx * (1 - fy) * share, c = (1 - fx) * fy * share, d = fx * fy * share;
      const float tf = static_cast<float>(t);
      for (int j = kFirst; j < kLast + 2; j++) {
        const float *p = soft[j + kPad - 1 + iy] + kPad - 1 + ix, *q = p + kWide;
        float *m = mean[j], *o = moment[j];
        for (int i = kFirst; i < kLast + 2; i++) {
          const float v = a * p[i] + b * p[i + 1] + c * q[i] + d * q[i + 1];
          m[i] += v;
          o[i] += tf * v;
        }
      }
    }
  }
  static int count_taps(double bx, double by) {
    return std::clamp(static_cast<int>(std::ceil(std::max(std::abs(bx), std::abs(by)) * 4)), 1, 12);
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

  // Unexplained variance of the samples for a trial smear at the starting homography. Every seventh
  // sample covers the tag evenly.
  double misfit(double bx, double by, double spread) {
    soften(spread);
    const int taps = count_taps(bx, by);
    const float inv = 1.f / static_cast<float>(taps);
    const float gx = static_cast<float>(bx * kNodes), gy = static_cast<float>(by * kNodes);
    float st = 0, stt = 0, sv = 0, svt = 0, svv = 0;
    int m = 0;
    for (int i = 0; i < n; i += 7, m++) {
      float fx, fy, t = 0;
      const int u = place(x[i], fx), w = place(y[i], fy);
      const float px = static_cast<float>(u + kPad) + fx, py = static_cast<float>(w + kPad) + fy;
      for (int k = 0; k < taps; k++) {
        const float at = (static_cast<float>(k) + .5f) * inv - .5f, X = px + at * gx, Y = py + at * gy;
        const int ix = static_cast<int>(X), iy = static_cast<int>(Y);
        const float ax = X - static_cast<float>(ix), ay = Y - static_cast<float>(iy);
        const float *p = soft[iy] + ix, *q = p + kWide;
        const float a = p[0] + ax * (p[1] - p[0]), b = q[0] + ax * (q[1] - q[0]);
        t += a + ay * (b - a);
      }
      t *= inv;
      const float v = val[i] - 128;
      st += t, stt += t * t, sv += v, svt += v * t, svv += v * v;
    }
    const float im = 1.f / static_cast<float>(m), vt = stt - st * st * im, cv = svt - st * sv * im;
    return svv - sv * sv * im - (cv > 0 && vt > 0 ? cv * cv / vt : 0);
  }

  // Robust cost at z; leaves the normal equations of a step from z in A. `anchor`: starting smear.
  // `stride` 2: from every other sample.
  double linearize(const double* z, const double* anchor, double wide, int stride) {
    smear(z[kMotion], z[kMotion + 1], z[kSpread]);
    constexpr float per_tag = 4 * kNodes * .5f, per_cell = kNodes * .5f, lap = kNodes * kNodes;
    const double range = std::max(30., std::abs(z[kRange])), sigma = wide * std::max(2.5, .05 * range), is = 1 / sigma;
    float cost = 0, sq = 0, sw = 0;
    float f[kParams];
    for (int j = 0; j < kParams; j++) f[j] = static_cast<float>(z[j]);
    int count = 0;
    for (int i = 0; i < n; i += stride, count++) {
      const float X = x[i], Y = y[i], w = 1 / (1 + f[6] * X + f[7] * Y);
      const float u = ((1 + f[0]) * X + f[1] * Y + f[2]) * w, v = (f[3] * X + (1 + f[4]) * Y + f[5]) * w;
      float fx, fy;
      const int c = place(u, fx), r = place(v, fy);
      // Bilinear value and central differences from the 4 x 4 nodes around (table row r is mean[r + 1]).
      const v4f in{0, 1 - fx, fx, 0}, along{fx - 1, -fx, 1 - fx, fx}, beside{1 - fx, fx, 1 - fx, fx};
      const v4f f0 = splat(1 - fy), f1 = splat(fy);
      const auto rows = [&](const float (*table)[kTable + 4], v4f& mid, v4f& up, v4f& down) {
        const v4f r0 = load(table[r] + c), r1 = load(table[r + 1] + c), r2 = load(table[r + 2] + c), r3 = load(table[r + 3] + c);
        up = f0 * r0 + f1 * r1, mid = f0 * r1 + f1 * r2, down = f0 * r2 + f1 * r3;
      };
      v4f mid, up, down, mmid, mup, mdown;
      rows(mean, mid, up, down);
      rows(moment, mmid, mup, mdown);
      const float value = dot(mid, in);
      const v4f a{value, dot(mid, along) * per_tag, dot(down - up, in) * per_tag, (dot(mid, beside) + dot(up + down, in) - 4 * value) * lap};
      const float b[2] = {dot(mmid, along) * per_cell, dot(mdown - mup, in) * per_cell};
      const float t = a[0], bump = t * (1 - t);
      const float e = val[i] - (f[kBlack] + f[kRange] * t + f[kTone] * bump + f[kLightX] * X + f[kLightY] * Y);
      const float re = e * static_cast<float>(is), g = 1 / (1 + re * re), W = g * g;
      cost += re * re * g;
      sq += W * e * e;
      sw += W;
      const float k = f[kRange] + f[kTone] * (1 - 2 * t), kx = k * a[1] * w, ky = k * a[2] * w, kp = -(kx * u + ky * v);
      const float row[] = {kx * X, kx * Y, kx, ky * X, ky * Y, ky, kp * X, kp * Y, k * b[0], k * b[1], k * f[kSpread] * a[3], 1,
                           t, bump, X, Y, e};
      static_assert(sizeof row == sizeof(float) * (kParams + 1));
      for (int j = 0; j <= kParams; j++) column[j][count] = row[j];
      weight[count] = W;
    }
    for (; count % 4; count++) {
      weight[count] = 0;
      for (int j = 0; j <= kParams; j++) column[j][count] = 0;
    }
    // Weighted products of the columns, four at a time (those past the residual are zero).
    alignas(16) float left[kSamples * kSamples];
    for (int j = 0; j < kParams; j++) {
      for (int i = 0; i < count; i++) left[i] = weight[i] * column[j][i];
      for (int c = j; c <= kParams; c += 4) {
        v4f sum[4] = {};
        for (int i = 0; i < count; i += 4) {
          const v4f l = load(left + i);
          for (int q = 0; q < 4; q++) sum[q] += l * load(column[c + q] + i);
        }
        for (int q = 0; q < 4 && c + q <= kParams; q++) A[j][c + q] = (sum[q][0] + sum[q][1]) + (sum[q][2] + sum[q][3]);
      }
    }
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
      if (wide > 1 && step < .03) {  // close enough for the next stage, which evaluates it
        std::memcpy(z, next, sizeof z);
        break;
      }
      const bool inside = std::abs(next[kMotion]) < kMaxMotion && std::abs(next[kMotion + 1]) < kMaxMotion;
      const double c = inside ? f.linearize(next, anchor, wide, stride) : 1e300;
      if (c < cost) {
        cost = c, lambda = std::max(1e-5, lambda * .2);
        std::memcpy(z, next, sizeof z);
      } else {
        std::memcpy(f.A, kept, sizeof kept);
        f.sum_sq = sq, f.sum_w = sw, lambda *= 10;
      }
      if (step < .002) break;
    }
    if (wide == 2 && z[kMotion] * z[kMotion] + z[kMotion + 1] * z[kMotion + 1] < .25) return false;  // not going to reach the limit below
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
