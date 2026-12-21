// Edge refinement, homography, decoding: upstream AprilTag 3 semantics (refine_edges, quad_decode
// with the gray models and decode sharpening, quick decode with rotations) without allocations.
// Decision margins therefore mean exactly what they mean upstream.
#include <algorithm>
#include <cmath>
#include <cstring>

#include "detmath.h"
#include "fast/fast_internal.h"

namespace orion::detail::fast {

// ---------------------------------------------------------------------------------------------
// Quick decode table

namespace {
uint64_t rotate90(uint64_t w, int numBits) {
  int p = numBits;
  uint64_t l = 0;
  if (numBits % 4 == 1) {
    p = numBits - 1;
    l = 1;
  }
  w = ((w >> l) << (p / 4 + l)) | (w >> (3 * p / 4 + l) << l) | (w & l);
  w &= ((uint64_t{1} << numBits) - 1);
  return w;
}

inline uint64_t mix(uint64_t x) {
  x ^= x >> 33;
  x *= 0xff51afd7ed558ccdull;
  x ^= x >> 33;
  return x;
}
}  // namespace

void DecodeTable::build(const FamilyInfo& fam, int max_hamming) {
  if (fam_ == &fam && max_hamming_ == max_hamming) return;
  fam_ = &fam;
  max_hamming_ = max_hamming;
  nbits_ = fam.nbits;
  size_t n = fam.codes.size();
  if (max_hamming >= 1) n += fam.codes.size() * nbits_;
  if (max_hamming >= 2) n += fam.codes.size() * nbits_ * (nbits_ - 1) / 2;
  size_t cap = 64;
  while (cap < 2 * n) cap *= 2;
  table_.assign(cap, Entry{~uint64_t{0}, 0, 0});
  mask_ = cap - 1;
  auto add = [&](uint64_t code, int id, int h) {
    for (uint64_t b = mix(code) & mask_;; b = (b + 1) & mask_) {
      Entry& e = table_[b];
      if (e.code == ~uint64_t{0}) {
        e = Entry{code, static_cast<uint16_t>(id), static_cast<uint8_t>(h)};
        return;
      }
      if (e.code == code) return;  // keep the first (lowest hamming / id), like upstream's probe order
    }
  };
  // Insert by increasing hamming distance so an exact match always wins.
  for (int h = 0; h <= std::min(max_hamming, 2); ++h) {
    for (size_t i = 0; i < fam.codes.size(); ++i) {
      const uint64_t code = fam.codes[i];
      if (h == 0) add(code, static_cast<int>(i), 0);
      if (h == 1)
        for (int j = 0; j < nbits_; j++) add(code ^ (uint64_t{1} << j), static_cast<int>(i), 1);
      if (h == 2)
        for (int j = 0; j < nbits_; j++)
          for (int k = 0; k < j; k++) add(code ^ (uint64_t{1} << j) ^ (uint64_t{1} << k), static_cast<int>(i), 2);
    }
  }
}

bool DecodeTable::lookup(uint64_t rcode, int& id, int& hamming, int& rotation) const {
  for (int ridx = 0; ridx < 4; ridx++) {
    for (uint64_t b = mix(rcode) & mask_;; b = (b + 1) & mask_) {
      const Entry& e = table_[b];
      if (e.code == ~uint64_t{0}) break;
      if (e.code == rcode) {
        id = e.id;
        hamming = e.hamming;
        rotation = ridx;
        return true;
      }
    }
    rcode = rotate90(rcode, nbits_);
  }
  return false;
}

bool DecodeTable::any_within(uint64_t rcode, int max_d) const {
  for (int ridx = 0; ridx < 4; ridx++) {
    for (const uint64_t c : fam_->codes)
      if (__builtin_popcountll(c ^ rcode) <= max_d) return true;
    rcode = rotate90(rcode, nbits_);
  }
  return false;
}

// ---------------------------------------------------------------------------------------------

namespace {

struct H33 {
  double m[9];
  void project(double x, double y, double& ox, double& oy) const {
    const double xx = m[0] * x + m[1] * y + m[2];
    const double yy = m[3] * x + m[4] * y + m[5];
    const double zz = m[6] * x + m[7] * y + m[8];
    ox = xx / zz;
    oy = yy / zz;
  }
};

// Upstream homography_compute2 (8x8 Gaussian elimination with partial pivoting).
bool homography_compute2(const double c[4][4], H33& H) {
  double A[] = {
      c[0][0], c[0][1], 1, 0, 0, 0, -c[0][0] * c[0][2], -c[0][1] * c[0][2], c[0][2],
      0, 0, 0, c[0][0], c[0][1], 1, -c[0][0] * c[0][3], -c[0][1] * c[0][3], c[0][3],
      c[1][0], c[1][1], 1, 0, 0, 0, -c[1][0] * c[1][2], -c[1][1] * c[1][2], c[1][2],
      0, 0, 0, c[1][0], c[1][1], 1, -c[1][0] * c[1][3], -c[1][1] * c[1][3], c[1][3],
      c[2][0], c[2][1], 1, 0, 0, 0, -c[2][0] * c[2][2], -c[2][1] * c[2][2], c[2][2],
      0, 0, 0, c[2][0], c[2][1], 1, -c[2][0] * c[2][3], -c[2][1] * c[2][3], c[2][3],
      c[3][0], c[3][1], 1, 0, 0, 0, -c[3][0] * c[3][2], -c[3][1] * c[3][2], c[3][2],
      0, 0, 0, c[3][0], c[3][1], 1, -c[3][0] * c[3][3], -c[3][1] * c[3][3], c[3][3],
  };
  const double epsilon = 1e-10;
  for (int col = 0; col < 8; col++) {
    double max_val = 0;
    int max_val_idx = -1;
    for (int row = col; row < 8; row++) {
      const double val = std::fabs(A[row * 9 + col]);
      if (val > max_val) {
        max_val = val;
        max_val_idx = row;
      }
    }
    if (max_val_idx < 0 || max_val < epsilon) return false;
    if (max_val_idx != col)
      for (int i = col; i < 9; i++) std::swap(A[col * 9 + i], A[max_val_idx * 9 + i]);
    for (int i = col + 1; i < 8; i++) {
      const double f = A[i * 9 + col] / A[col * 9 + col];
      A[i * 9 + col] = 0;
      for (int j = col + 1; j < 9; j++) A[i * 9 + j] -= f * A[col * 9 + j];
    }
  }
  for (int col = 7; col >= 0; col--) {
    double sum = 0;
    for (int i = col + 1; i < 8; i++) sum += A[col * 9 + i] * A[i * 9 + 8];
    A[col * 9 + 8] = (A[col * 9 + 8] - sum) / A[col * 9 + col];
  }
  const double r[9] = {A[8], A[17], A[26], A[35], A[44], A[53], A[62], A[71], 1};
  std::memcpy(H.m, r, sizeof r);
  return true;
}

bool quad_homography(const Quad& q, H33& H) {
  double corr[4][4];
  for (int i = 0; i < 4; i++) {
    corr[i][0] = (i == 0 || i == 3) ? -1 : 1;
    corr[i][1] = (i == 0 || i == 1) ? -1 : 1;
    corr[i][2] = q.p[i][0];
    corr[i][3] = q.p[i][1];
  }
  if (!homography_compute2(corr, H)) return false;
  // Upstream additionally requires matd_inverse(H) != NULL (non-singular).
  const double* m = H.m;
  const double det = m[0] * (m[4] * m[8] - m[5] * m[7]) - m[1] * (m[3] * m[8] - m[5] * m[6]) +
                     m[2] * (m[3] * m[7] - m[4] * m[6]);
  return det != 0 && std::isfinite(det);
}

struct GrayModel {
  double A[3][3] = {};
  double B[3] = {};
  double C[3] = {};
  void add(double x, double y, double gray) {
    A[0][0] += x * x;
    A[0][1] += x * y;
    A[0][2] += x;
    A[1][1] += y * y;
    A[1][2] += y;
    A[2][2] += 1;
    B[0] += x * gray;
    B[1] += y * gray;
    B[2] += gray;
  }
  void solve() {
    // upstream mat33_sym_solve (Cholesky on the upper triangle).
    const double* a = &A[0][0];
    double L[9];
    L[0] = std::sqrt(a[0]);
    L[3] = a[1] / L[0];
    L[6] = a[2] / L[0];
    L[4] = std::sqrt(a[4] - L[3] * L[3]);
    L[7] = (a[5] - L[3] * L[6]) / L[4];
    L[8] = std::sqrt(a[8] - L[6] * L[6] - L[7] * L[7]);
    L[1] = L[2] = L[5] = 0;
    double M[9];
    M[0] = 1 / L[0];
    M[3] = -L[3] * M[0] / L[4];
    M[4] = 1 / L[4];
    M[6] = (-L[6] * M[0] - L[7] * M[3]) / L[8];
    M[7] = -L[7] * M[4] / L[8];
    M[8] = 1 / L[8];
    double tmp[3];
    tmp[0] = M[0] * B[0];
    tmp[1] = M[3] * B[0] + M[4] * B[1];
    tmp[2] = M[6] * B[0] + M[7] * B[1] + M[8] * B[2];
    C[0] = M[0] * tmp[0] + M[3] * tmp[1] + M[6] * tmp[2];
    C[1] = M[4] * tmp[1] + M[7] * tmp[2];
    C[2] = M[8] * tmp[2];
  }
  double interpolate(double x, double y) const { return C[0] * x + C[1] * y + C[2]; }
};

double value_for_pixel(const Img& im, double px, double py) {
  const int x1 = static_cast<int>(std::floor(px - 0.5));
  const int x2 = static_cast<int>(std::ceil(px - 0.5));
  const double x = px - 0.5 - x1;
  const int y1 = static_cast<int>(std::floor(py - 0.5));
  const int y2 = static_cast<int>(std::ceil(py - 0.5));
  const double y = py - 0.5 - y1;
  if (x1 < 0 || x2 >= im.w || y1 < 0 || y2 >= im.h) return -1;
  return im.at(x1, y1) * (1 - x) * (1 - y) + im.at(x2, y1) * x * (1 - y) + im.at(x1, y2) * (1 - x) * y +
         im.at(x2, y2) * x * y;
}

// Upstream refine_edges (operates in upstream +0.5 coordinates on the full-resolution image).
void refine_edges(const Img& im, float quad_decimate, Quad& quad, bool fast_quads) {
  double lines[4][4];
  for (int edge = 0; edge < 4; edge++) {
    const int a = edge, b = (edge + 1) & 3;
    double nx = quad.p[b][1] - quad.p[a][1];
    double ny = -quad.p[b][0] + quad.p[a][0];
    const double mag = std::sqrt(nx * nx + ny * ny);
    nx /= mag;
    ny /= mag;
    if (quad.reversed_border) {
      nx = -nx;
      ny = -ny;
    }
    const int nsamples = std::max(16, static_cast<int>(mag / 8));
    double Mx = 0, My = 0, Mxx = 0, Mxy = 0, Myy = 0, N = 0;
    for (int s = 0; s < nsamples; s++) {
      const double alpha = (1.0 + s) / (nsamples + 1);
      const double x0 = alpha * quad.p[a][0] + (1 - alpha) * quad.p[b][0];
      const double y0 = alpha * quad.p[a][1] + (1 - alpha) * quad.p[b][1];
      double Mn = 0, Mcount = 0;
      const int range = static_cast<int>(quad_decimate + 1);
      const int steps_per_unit = 4;
      const double step_length = 1.0 / steps_per_unit;
      const int max_steps = 2 * steps_per_unit * range + 1;
      const double delta = 0.5;
      // With decimation 1 the 17 pairs use only 25 distinct quarter-pixel
      // offsets. Evaluate the shared profile once. Keep the original fallback
      // for borders where pairs may be clipped independently.
      if (fast_quads && range == 2 && std::isfinite(nx) && std::isfinite(ny) && x0 >= 4 && y0 >= 4 && x0 < im.w - 4 && y0 < im.h - 4) {
        double g[25];
        for (int i = 0; i < 25; ++i) {
          const double n = -3 + 0.25 * i;
          const double x = x0 + n * nx - delta, y = y0 + n * ny - delta;
          const int ix = static_cast<int>(x), iy = static_cast<int>(y);
          const double u = x - ix, v = y - iy;
          g[i] = (1 - u) * (1 - v) * im.at(ix, iy) + u * (1 - v) * im.at(ix + 1, iy) +
                 (1 - u) * v * im.at(ix, iy + 1) + u * v * im.at(ix + 1, iy + 1);
        }
        for (int i = 0; i < 17; ++i) {
          const double diff = g[i] - g[i + 8];
          if (diff > 0) continue;
          const double weight = diff * diff;
          Mn += weight * (-2 + 0.25 * i);
          Mcount += weight;
        }
      } else {
        for (int step = 0; step < max_steps; ++step) {
          const double n = -range + step_length * step;
          const double grange = 1;
          const double x1 = x0 + (n + grange) * nx - delta;
          const double y1 = y0 + (n + grange) * ny - delta;
          // modf() == truncation + remainder (exact); a negative fraction only occurs for
          // coordinates in (-1, 0), which upstream also accepts with index 0.
          if (!(x1 > -1.0 && y1 > -1.0 && x1 < im.w && y1 < im.h)) continue;
          const int x1i = static_cast<int>(x1), y1i = static_cast<int>(y1);
          if (x1i + 1 >= im.w || y1i + 1 >= im.h) continue;
          const double a1 = x1 - x1i, b1 = y1 - y1i;
          const double x2 = x0 + (n - grange) * nx - delta;
          const double y2 = y0 + (n - grange) * ny - delta;
          if (!(x2 > -1.0 && y2 > -1.0 && x2 < im.w && y2 < im.h)) continue;
          const int x2i = static_cast<int>(x2), y2i = static_cast<int>(y2);
          if (x2i + 1 >= im.w || y2i + 1 >= im.h) continue;
          const double a2 = x2 - x2i, b2 = y2 - y2i;
          const double g1 = (1 - a1) * (1 - b1) * im.at(x1i, y1i) + a1 * (1 - b1) * im.at(x1i + 1, y1i) +
                            (1 - a1) * b1 * im.at(x1i, y1i + 1) + a1 * b1 * im.at(x1i + 1, y1i + 1);
          const double g2 = (1 - a2) * (1 - b2) * im.at(x2i, y2i) + a2 * (1 - b2) * im.at(x2i + 1, y2i) +
                            (1 - a2) * b2 * im.at(x2i, y2i + 1) + a2 * b2 * im.at(x2i + 1, y2i + 1);
          if (g1 < g2) continue;
          const double weight = (g2 - g1) * (g2 - g1);
          Mn += weight * n;
          Mcount += weight;
        }
      }
      if (Mcount == 0) continue;
      const double n0 = Mn / Mcount;
      const double bestx = x0 + n0 * nx, besty = y0 + n0 * ny;
      Mx += bestx;
      My += besty;
      Mxx += bestx * bestx;
      Mxy += bestx * besty;
      Myy += besty * besty;
      N++;
    }
    const double Ex = Mx / N, Ey = My / N;
    const double Cxx = Mxx / N - Ex * Ex, Cxy = Mxy / N - Ex * Ey, Cyy = Myy / N - Ey * Ey;
    const double normal_theta = .5 * detmath::atan2f(static_cast<float>(-2 * Cxy), static_cast<float>(Cyy - Cxx));
    nx = detmath::cosf(static_cast<float>(normal_theta));
    ny = detmath::sinf(static_cast<float>(normal_theta));
    lines[edge][0] = Ex;
    lines[edge][1] = Ey;
    lines[edge][2] = nx;
    lines[edge][3] = ny;
  }
  for (int i = 0; i < 4; i++) {
    const double A00 = lines[i][3], A01 = -lines[(i + 1) & 3][3];
    const double A10 = -lines[i][2], A11 = lines[(i + 1) & 3][2];
    const double B0 = -lines[i][0] + lines[(i + 1) & 3][0];
    const double B1 = -lines[i][1] + lines[(i + 1) & 3][1];
    const double det = A00 * A11 - A10 * A01;
    if (std::fabs(det) > 0.001) {
      const double W00 = A11 / det, W01 = -A01 / det;
      const double L0 = W00 * B0 + W01 * B1;
      quad.p[(i + 1) & 3][0] = static_cast<float>(lines[i][0] + L0 * A00);  // upstream: float corners
      quad.p[(i + 1) & 3][1] = static_cast<float>(lines[i][1] + L0 * A10);
    }
  }
}

// Upstream quad_decode. Returns the decision margin (< 0: reject).
float quad_decode(const Img& im, const FamilyInfo& family, const DecodeTable& table, double decode_sharpening,
                  const H33& H, int& id, int& hamming, int& rotation, bool& found, bool loose = false,
                  bool recover = false, bool third_bit = false, bool unsmear = false) {
  const float wb = static_cast<float>(family.width_at_border);
  const float patterns[] = {
      -0.5f, 0.5f, 0, 1, 1,  //
      0.5f, 0.5f, 0, 1, 0,   //
      wb + 0.5f, .5f, 0, 1, 1,  //
      wb - 0.5f, .5f, 0, 1, 0,  //
      0.5f, -0.5f, 1, 0, 1,  //
      0.5f, 0.5f, 1, 0, 0,   //
      0.5f, wb + 0.5f, 1, 0, 1,  //
      0.5f, wb - 0.5f, 1, 0, 0,
  };
  GrayModel whitemodel, blackmodel;
  for (int pattern_idx = 0; pattern_idx < 8; pattern_idx++) {
    const float* pattern = &patterns[pattern_idx * 5];
    const int is_white = static_cast<int>(pattern[4]);
    for (int i = 0; i < family.width_at_border; i++) {
      const double tagx01 = (pattern[0] + i * pattern[2]) / (family.width_at_border);
      const double tagy01 = (pattern[1] + i * pattern[3]) / (family.width_at_border);
      const double tagx = 2 * (tagx01 - 0.5);
      const double tagy = 2 * (tagy01 - 0.5);
      double px, py;
      H.project(tagx, tagy, px, py);
      if (!(px > -1e9 && px < 1e9 && py > -1e9 && py < 1e9)) continue;  // NaN/huge guard
      const int ix = static_cast<int>(px), iy = static_cast<int>(py);
      if (ix < 0 || iy < 0 || ix >= im.w || iy >= im.h) continue;
      const int v = im.at(ix, iy);
      if (is_white) whitemodel.add(tagx, tagy, v);
      else blackmodel.add(tagx, tagy, v);
    }
  }
  if (family.width_at_border > 1) {
    whitemodel.solve();
    blackmodel.solve();
  } else {
    whitemodel.solve();
    blackmodel.C[0] = 0;
    blackmodel.C[1] = 0;
    blackmodel.C[2] = blackmodel.B[2] / 4;
  }
  if ((whitemodel.interpolate(0, 0) - blackmodel.interpolate(0, 0) < 0) != family.reversed_border) return -1;

  float black_score = 0, white_score = 0, black_score_count = 1, white_score_count = 1;
  double values[16 * 16], raw[8][8] = {};
  const int tw = family.total_width;
  if (tw > 16) return -1;
  std::fill(values, values + tw * tw, 0.0);
  const int min_coord = (family.width_at_border - family.total_width) / 2;
  for (int i = 0; i < family.nbits; i++) {
    const int bity = static_cast<int>(family.bit_y[i]), bitx = static_cast<int>(family.bit_x[i]);
    const double tagx01 = (bitx + 0.5) / (family.width_at_border);
    const double tagy01 = (bity + 0.5) / (family.width_at_border);
    const double tagx = 2 * (tagx01 - 0.5), tagy = 2 * (tagy01 - 0.5);
    double px, py;
    H.project(tagx, tagy, px, py);
    if (!(px > -1e9 && px < 1e9 && py > -1e9 && py < 1e9)) continue;
    const double v = value_for_pixel(im, px, py);
    if (v == -1) continue;
    const double thresh = (blackmodel.interpolate(tagx, tagy) + whitemodel.interpolate(tagx, tagy)) / 2.0;
    values[tw * (bity - min_coord) + bitx - min_coord] = v - thresh;
    if (unsmear) raw[bity][bitx] = v - thresh;
  }
  // sharpen (upstream kernel 0 -1 0 / -1 4 -1 / 0 -1 0)
  {
    double sharpened[16 * 16];
    static const double kernel[9] = {0, -1, 0, -1, 4, -1, 0, -1, 0};
    for (int y = 0; y < tw; y++)
      for (int x = 0; x < tw; x++) {
        double acc = 0;
        for (int i = 0; i < 3; i++)
          for (int j = 0; j < 3; j++) {
            if ((y + i - 1) < 0 || (y + i - 1) > tw - 1 || (x + j - 1) < 0 || (x + j - 1) > tw - 1) continue;
            acc += values[(y + i - 1) * tw + (x + j - 1)] * kernel[i * 3 + j];
          }
        sharpened[y * tw + x] = acc;
      }
    for (int k = 0; k < tw * tw; k++) values[k] = values[k] + decode_sharpening * sharpened[k];
  }
  uint64_t rcode = 0;
  for (int i = 0; i < family.nbits; i++) {
    const int bity = static_cast<int>(family.bit_y[i]), bitx = static_cast<int>(family.bit_x[i]);
    rcode = (rcode << 1);
    const double v = values[(bity - min_coord) * tw + bitx - min_coord];
    if (v > 0) {
      white_score = static_cast<float>(white_score + v);  // upstream: float += double
      white_score_count++;
      rcode |= 1;
    } else {
      black_score = static_cast<float>(black_score - v);
      black_score_count++;
    }
  }
  if (loose) found = table.any_within(rcode, table.max_hamming() + 2);
  else found = table.lookup(rcode, id, hamming, rotation);
  if (recover && third_bit && !found && family.nbits == 36 && table.max_hamming() == 2 &&
      white_score > 24 * white_score_count && black_score > 24 * black_score_count) {
    for (int bit = 0; bit < 36; bit++) {
      if (table.lookup(rcode ^ (1ULL << bit), id, hamming, rotation)) {
        ++hamming;
        found = true;
        break;
      }
    }
  }
  if (unsmear && family.nbits == 36) {
    // Motion of L cells along a tag axis mixes each cell with its two neighbours. The border is
    // known to be black, so every line of cells is a small tridiagonal system.
    found = false;
    const double half = .5 * (whitemodel.interpolate(0, 0) - blackmodel.interpolate(0, 0));
    for (int k = 0; k < 6 && !found; k++) {
      const bool column = k & 1;
      const double L = 1.3 + .3 * (k / 2), side = (L - 1) / (2 * L), mid = 1 - 2 * side;
      double sharp[8][8] = {};
      for (int line = 1; line < 7; line++) {
        double c[8] = {}, r[8] = {}, x = 0;
        for (int i = 1; i < 7; i++) {
          const double v = (column ? raw[i][line] : raw[line][i]) + (i == 1 || i == 6 ? side * half : 0);
          const double m = 1 / (mid - side * c[i - 1]);
          c[i] = side * m;
          r[i] = (v - side * r[i - 1]) * m;
        }
        for (int i = 6; i > 0; i--) {
          x = r[i] - c[i] * x;
          (column ? sharp[i][line] : sharp[line][i]) = x;
        }
      }
      uint64_t code = 0;
      for (int i = 0; i < 36; i++) code = code << 1 | (sharp[family.bit_y[i]][family.bit_x[i]] > 0);
      found = table.lookup(code, id, hamming, rotation);
    }
    return std::fmin(white_score / white_score_count, black_score / black_score_count);
  }
  // In a blurred patch, the payload and the border can have different midpoints.
  // Retry two offset thresholds while keeping the same error-correction budget.
  if (recover && !found && family.nbits == 36 &&
      white_score > 13 * white_score_count && black_score > 13 * black_score_count) {
    double step = .33 * (white_score + black_score) / 36;
    for (double bias : {-step, step, -2 * step, 2 * step}) {
      uint64_t retry = 0;
      for (int i = 0; i < 36; i++) {
        int idx = (family.bit_y[i] - min_coord) * tw + family.bit_x[i] - min_coord;
        retry = (retry << 1) | (values[idx] > bias);
      }
      if (retry != rcode && table.lookup(retry, id, hamming, rotation)) {
        found = true;
        break;
      }
    }
  }
  return std::fmin(white_score / white_score_count, black_score / black_score_count);
}

}  // namespace

bool refine_and_decode(const Img& full, const FamilyInfo& fam, const DecodeTable& table, const DecodeParams& dp,
                       Quad& quad, Detection& det) {
  if (dp.refine_edges) {
    // Early rejection: on quads whose cells are >= kPrefilterCellPx pixels, the unrefined
    // corners are accurate enough (refine_edges moves them by ~1 px) for a trial decode with a
    // looser code search (hamming + 2). If even that finds no code, refining cannot plausibly
    // produce a valid one, so the expensive edge refinement is skipped.
    double min_side = 1e300;
    for (int i = 0; i < 4; ++i)
      min_side = std::min(min_side, detmath::hypot(quad.p[(i + 1) & 3][0] - quad.p[i][0], quad.p[(i + 1) & 3][1] - quad.p[i][1]));
    if (dp.prefilter && min_side >= dp.prefilter_cell_px * fam.total_width && fam.reversed_border == quad.reversed_border) {
      H33 H0;
      if (quad_homography(quad, H0)) {
        int id0 = 0, ham0 = 255, rot0 = 0;
        bool found0 = false;
        const float m0 = quad_decode(full, fam, table, dp.decode_sharpening, H0, id0, ham0, rot0, found0, true);
        if (!(m0 >= 0) || !found0) return false;
      }
    }
    refine_edges(full, dp.quad_decimate, quad, dp.fast_quads);
  }
  for (int i = 0; i < 4; ++i)
    if (!std::isfinite(quad.p[i][0]) || !std::isfinite(quad.p[i][1])) return false;
  H33 H;
  if (!quad_homography(quad, H)) return false;
  if (fam.reversed_border != quad.reversed_border) return false;
  int id = 0, hamming = 255, rotation = 0;
  bool found = false;
  const float margin = quad_decode(full, fam, table, dp.decode_sharpening, H, id, hamming, rotation, found, false,
                                   dp.recover, dp.third_bit, dp.unsmear);
  if (dp.recover) det.decision_margin = margin;
  if (!(margin >= 0) || !found) return false;
  det.id = id;
  det.hamming = hamming;
  det.decision_margin = margin;
  det.corner_cov_fitted = 0;  // set by the sub-pixel stage; the rest gets the fallback
  const double theta = rotation * M_PI / 2.0;
  const double c = detmath::cos(theta), s = detmath::sin(theta);
  // det->H = H * R, R = [c -s 0; s c 0; 0 0 1]
  const double R[9] = {c, -s, 0, s, c, 0, 0, 0, 1};
  H33 HR;
  for (int i = 0; i < 3; ++i)
    for (int j = 0; j < 3; ++j) {
      double acc = 0;
      for (int k = 0; k < 3; ++k) acc += H.m[i * 3 + k] * R[k * 3 + j];
      HR.m[i * 3 + j] = acc;
    }
  std::memcpy(det.homography, HR.m, sizeof HR.m);
  HR.project(0, 0, det.center[0], det.center[1]);
  for (int i = 0; i < 4; i++) {
    const int tcx = (i == 1 || i == 2) ? 1 : -1;
    const int tcy = (i < 2) ? 1 : -1;
    HR.project(tcx, tcy, det.corners[i][0], det.corners[i][1]);
  }
  return true;
}

}  // namespace orion::detail::fast
