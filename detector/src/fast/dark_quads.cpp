#include "fast/dark_quads.h"

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>

#include "backend.h"
#include "detmath.h"

namespace orion::detail::fast {

namespace {

constexpr int kStripRows = 32;  // a multiple of the 4 px threshold tile

void to_opencv(Detection& d) {
  for (auto& c : d.corners) c[0] -= .5, c[1] -= .5;
  d.center[0] -= .5;
  d.center[1] -= .5;
  double* H = d.homography;
  for (int c = 0; c < 3; ++c) H[c] -= .5 * H[6 + c], H[3 + c] -= .5 * H[6 + c];
}

// Fit six affine displacements and a tone curve to the decoded tag. Downweight
// pixels inconsistent with the predicted coverage, including occluded pixels.
void polish(const Img& im, const FamilyInfo& fam, Detection& d) {
  Point p[4];
  for (int i = 0; i < 4; i++) p[i] = {d.corners[i][0], d.corners[i][1]};
  Point c = (p[0] + p[1] + p[2] + p[3]) * .25;
  Point u = (p[1] - p[0] + p[2] - p[3]) * .5, v = (p[0] - p[3] + p[1] - p[2]) * .5;
  double det = u.dot(v.perp());
  if (!(det >= 36 && det <= 490) || fam.nbits != 36) return;
  Point a = v.perp() * (8 / det), b = u.perp() * (-8 / det);
  double la = a.len(), lb = b.len();
  if (la > 1.4 || lb > 1.4) return;
  unsigned char grid[12][12];
  std::memset(grid, 1, sizeof grid);
  for (int i = 2; i <= 9; i++)
    for (int j = 2; j <= 9; j++) grid[i][j] = 0;
  for (int i = 0; i < 36; i++)
    grid[2 + fam.bit_y[i]][2 + fam.bit_x[i]] = (fam.codes[d.id] >> (35 - i)) & 1;
  struct Sample {
    double x, y, U, V, I;
  };
  Sample data[840];
  int n = 0;
  int lo = 255, hi = 0;
  for (int y = std::max(0, int(c.y) - 17); y < std::min(im.h, int(c.y) + 18); ++y) {
    for (int x = std::max(0, int(c.x) - 17); x < std::min(im.w, int(c.x) + 18); ++x) {
      Point r{x - c.x, y - c.y};
      double U = a.dot(r), V = b.dot(r);
      if (std::abs(U) > 4 + .59 * la || std::abs(V) > 4 + .59 * lb) continue;
      int z = im.at(x, y);
      lo = std::min(lo, z);
      hi = std::max(hi, z);
      if (n < 840) data[n++] = {r.x, r.y, U, V, double(z)};
    }
  }
  if (hi - lo < 60) return;
  double params[7] = {0, 0, 0, 0, 0, 0, .25};
  for (int round = 0; round < 4; round++) {
    double A[7][8] = {};
    for (int i = 0; i < n; i++) {
      auto r = data[i];
      double x = r.U * .25, y = r.V * .25;
      double X = r.U + 6 + la * (params[0] + params[1] * x + params[2] * y);
      double Y = r.V + 6 + lb * (params[3] + params[4] * x + params[5] * y);
      int ix = int(X + .5), iy = int(Y + .5);
      if (ix < 1 || iy < 1 || ix > 11 || iy > 11) continue;
      double fx = (X - ix) / la + .5, fy = (Y - iy) / lb + .5;
      double dx = fx > 0 && fx < 1, dy = fy > 0 && fy < 1;
      fx = std::clamp(fx, 0., 1.);
      fy = std::clamp(fy, 0., 1.);
      double s = grid[iy - 1][ix - 1], t = grid[iy - 1][ix], w = grid[iy][ix - 1], z = grid[iy][ix];
      double g = (1 - fy) * (s + (t - s) * fx) + fy * (w + (z - w) * fx);
      double e = (r.I - lo) / (hi - lo) - g - params[6] * g * (1 - g);
      double du = dx * ((1 - fy) * (t - s) + fy * (z - w)) * (1 + params[6] * (1 - 2 * g));
      double dv = dy * ((1 - fx) * (w - s) + fx * (z - t)) * (1 + params[6] * (1 - 2 * g));
      double J[8] = {du, du * x, du * y, dv, dv * x, dv * y, g * (1 - g), e};
      double weight = 1 / (1 + 36 * e * e);
      for (int j = 0; j < 7; j++)
        for (int k = j; k < 8; k++) A[j][k] += weight * J[j] * J[k];
    }
    for (int j = 0; j < 7; j++) {
      A[j][j] += .15;
      for (int k = 0; k < j; k++) A[j][k] = A[k][j];
    }
    for (int j = 0; j < 7; j++) {
      double h = A[j][j];
      for (int k = j; k < 8; k++) A[j][k] /= h;
      for (int m = 0; m < 7; m++)
        if (m != j) {
          double f = A[m][j];
          for (int k = j; k < 8; k++) A[m][k] -= f * A[j][k];
        }
    }
    for (int i = 0; i < 7; i++) params[i] += A[i][7];
    params[6] = std::clamp(params[6], -.1, .85);
  }
  Point q[4];
  for (int i = 0; i < 4; i++) {
    double x = (i == 0 || i == 3) ? -1 : 1, y = i < 2 ? 1 : -1;
    q[i] = c + u * (x * .5 - la * (params[0] + params[1] * x + params[2] * y) / 8) +
           v * (y * .5 - lb * (params[3] + params[4] * x + params[5] * y) / 8);
    if (!((q[i] - p[i]).len() <= .65)) return;
  }
  for (int i = 0; i < 4; i++) {
    d.corners[i][0] = q[i].x;
    d.corners[i][1] = q[i].y;
  }
  for (int j = 0; j < 2; j++) {
    double* row = d.homography + 3 * j;
    auto& a = d.corners;
    double u = (a[1][j] + a[2][j] - a[0][j] - a[3][j]) * .25;
    double v = (a[0][j] + a[1][j] - a[2][j] - a[3][j]) * .25;
    double c = (a[0][j] + a[1][j] + a[2][j] + a[3][j]) * .25;
    row[0] = u;
    row[1] = v;
    row[2] = d.center[j] = c;
  }
  d.homography[6] = d.homography[7] = 0;
  d.homography[8] = 1;
}

struct Box {
  int l, r, t, b;
};

// The four lines supported by most outline points of a region, as corners clockwise on screen.
bool straight_sides(const int16_t* left, const int16_t* right, int rows, const Box& b, Point (&corner)[4]) {
  constexpr int kMax = 96;
  Point pt[2 * kMax];
  int n = 0;
  const int step = std::max(1, (rows + kMax - 1) / kMax);
  int count[2] = {0, 0};
  for (int side = 0; side < 2; side++)
    for (int i = 0; i < rows; i += step) {
      const int x = side ? right[i] : left[i];
      if (side ? x >= 0 : x < 32767) pt[n++] = {double(x), double(b.t + i)}, count[side]++;
    }
  if (count[0] < 12 || count[1] < 12) return false;
  // Structure of arrays with integer counting, so the inlier loop vectorises.
  float px[2 * kMax], py[2 * kMax];
  int32_t live[2 * kMax];
  for (int j = 0; j < n; j++) px[j] = float(pt[j].x - b.l), py[j] = float(pt[j].y - b.t), live[j] = 1;
  Point normal[4], centre{.5 * (b.l + b.r), .5 * (b.t + b.b)};
  double offset[4];
  const float tol = 1.1f;
  for (int line = 0; line < 4; line++) {
    double best = 0;
    for (int side = 0; side < 2; side++) {
      const int first = side ? count[0] : 0, m = count[side];
      for (int span : {m / 3, m / 6}) {
        if (span < 3) continue;
        for (int i = 0; i + span < m; i += std::max(1, span / 3)) {
          const int u = first + i, v = u + span;
          if (!live[u] || !live[v]) continue;
          Point dir = pt[v] - pt[u];
          const double len = dir.len();
          Point nrm = dir.perp() * (1 / len);
          const double off = nrm.dot(pt[u]);
          const float nx = float(nrm.x), ny = float(nrm.y), o = float(off - nrm.x * b.l - nrm.y * b.t);
          const float lo = o - tol, hi = o + tol;
          int32_t inliers = 0;
          for (int j = first; j < first + m; j++) {
            const float d = nx * px[j] + ny * py[j];
            inliers += live[j] & int32_t(d > lo) & int32_t(d < hi);
          }
          // Support counts length along the line: rows cover a shallow side sparsely.
          const double score = inliers * std::min(6., len / span);
          if (score > best) best = score, normal[line] = nrm, offset[line] = off;
        }
      }
    }
    if (best < 8) return false;
    if (normal[line].dot(centre) > offset[line]) normal[line] = normal[line] * -1, offset[line] = -offset[line];
    for (int j = 0; j < n; j++)
      if (std::abs(normal[line].dot(pt[j]) - offset[line]) < 1.6) live[j] = 0;
  }
  int order[4] = {0, 1, 2, 3};
  double angle[4];
  for (int i = 0; i < 4; i++) angle[i] = detmath::atan2f(float(normal[i].y), float(normal[i].x));
  std::sort(order, order + 4, [&](int i, int j) { return angle[i] < angle[j]; });
  for (int i = 0; i < 4; i++) {
    const Point &u = normal[order[(i + 3) % 4]], &v = normal[order[i]];
    const double det = u.dot(v.perp());
    if (!(det > .15 || det < -.15)) return false;
    corner[i] = (v.perp() * offset[order[(i + 3) % 4]] - u.perp() * offset[order[i]]) * (1 / det);
    if (corner[i].x < b.l - 6 || corner[i].x > b.r + 6 || corner[i].y < b.t - 6 || corner[i].y > b.b + 6) return false;
  }
  return true;
}

// Per-pixel threshold and validity of one tile row (each tile value repeated four times). Dark is
// strictly below lo + level / 8 of the contrast, hence the - 1. Kept to simple loops the compiler
// vectorises.
void expand_threshold(const uint8_t* lo, const uint8_t* hi, int n, int contrast, int level, uint8_t* thr, uint8_t* valid) {
  for (int i = 0; i < n; i++) {
    const uint32_t cut = static_cast<uint32_t>((lo[i] * (8 - level) + hi[i] * level + 4) / 8 - 1) & 0xffu;
    const uint32_t c = cut * 0x01010101u;
    std::memcpy(thr + 4 * i, &c, 4);
  }
  for (int i = 0; i < n; i++) {
    const uint32_t ok = hi[i] - lo[i] > contrast ? 0xffffffffu : 0u;
    std::memcpy(valid + 4 * i, &ok, 4);
  }
}

// Below this much smear (cells) the pattern fit has the better corners; up to one cell it has them when
// the two fits are further apart than kSmearDispute (px).
constexpr double kLightSmear = .75;
constexpr double kSmearDispute = 1;

double corner_gap(const PatternCorners& a, const PatternCorners& b) {
  double gap = 0;
  for (int k = 0; k < 4; ++k)
    gap = std::max(gap, std::hypot(a.corners[k][0] - b.corners[k][0], a.corners[k][1] - b.corners[k][1]));
  return gap;
}

// Corners of a smeared fit; `fit.cov` still needs its calibration.
bool set_smeared_corners(Detection& d, const PatternCorners& fit) {
  double h[9];
  if (!homography_from_corners(fit.corners, h)) return false;
  std::memcpy(d.corners, fit.corners, sizeof d.corners);
  std::memcpy(d.homography, h, sizeof h);
  d.center[0] = h[2];
  d.center[1] = h[5];
  for (int k = 0; k < 4; ++k) set_pattern_corner_cov(d, k, fit.cov[k], fit.blur[k]);
  fill_fallback_corner_cov(d, true, true);
  return true;
}

}  // namespace

// Dark mask of rows [32 s, 32 s + 32) of the window, its runs, and their regions within the strip. The threshold
// is midway between the darkest and brightest pixel of the surrounding 3x3 tiles of 4x4 pixels; higher
// in a smeared frame, where the black border, one cell wide, turns grey on two sides.
void DarkQuads::label_strip(const Img& im, const Kernels& k, int s, Scratch& ws) {
  Strip& st = strips_[static_cast<size_t>(s)];
  st = Strip{};
  // Window in tiles, plus one more tile on each side where the image has it for the 3x3 extrema.
  const int tiles_x = im.w / 4, tiles_y = im.h / 4, base = s * run_cap_;
  const int tx0 = win_.x0 / 4, n = win_.x1 / 4 - tx0;
  const int left = tx0 > 0, wide = n + left + (tx0 + n < tiles_x);
  const int y0 = win_.y0 + s * kStripRows, y1 = std::min(win_.y1, y0 + kStripRows);
  const int width = n * 4, words = (width + 63) / 64;
  DarkRun* const runs = runs_.data();
  const auto tile_row = [&](int t) {
    k.tile_minmax(im.buf + static_cast<ptrdiff_t>(4 * std::clamp(t, 0, tiles_y - 1)) * im.stride + 4 * (tx0 - left),
                  im.stride, wide, ws.mn[(t + 3) % 3].data(), ws.mx[(t + 3) % 3].data());
  };
  const auto find = [&](int i) {
    while (runs[i].link != i) {
      runs[i].link = runs[runs[i].link].link;
      i = runs[i].link;
    }
    return i;
  };
  int end = base, row_begin = base;
  if (y0 < y1) tile_row(y0 / 4 - 1), tile_row(y0 / 4);
  for (int y = y0; y < y1; y++) {
    if (y % 4 == 0) {
      const int t = y / 4;
      tile_row(t + 1);
      k.dilate3(ws.mn[0].data(), ws.mn[1].data(), ws.mn[2].data(), wide, ws.dmn.data(), false);
      k.dilate3(ws.mx[0].data(), ws.mx[1].data(), ws.mx[2].data(), wide, ws.dmx.data(), true);
      expand_threshold(ws.dmn.data() + left, ws.dmx.data() + left, n, frame_.contrast, frame_.grey_borders ? 5 : 4, ws.thr.data(), ws.valid.data());
    }
    k.classify(im.buf + static_cast<ptrdiff_t>(y) * im.stride + win_.x0, ws.thr.data(), ws.valid.data(), width,
               ws.wbits.data(), ws.bbits.data());
    int prev = row_begin;
    const int prev_end = end;
    row_begin = end;
    uint64_t carry = 0;
    for (int i = 0; i < words; i++) {
      const uint64_t bits = ws.bbits[i];
      uint64_t changes = bits ^ ((bits << 1) | carry);
      carry = bits >> 63;
      while (changes) {
        const int j = __builtin_ctzll(changes), x = win_.x0 + i * 64 + j;
        changes &= changes - 1;
        if ((bits >> j) & 1) {
          runs[end] = {static_cast<int16_t>(x), static_cast<int16_t>(win_.x0 + width - 1), static_cast<int16_t>(y), end, -1};
          end++;
        } else {
          runs[end - 1].r = static_cast<int16_t>(x - 1);
        }
      }
    }
    if (y == y0) st.first_row_end = end;
    for (int i = row_begin; i < end && y > y0; i++) {  // 8-connected
      while (prev < prev_end && runs[prev].r + 1 < runs[i].l) ++prev;
      for (int j = prev; j < prev_end && runs[j].l <= runs[i].r + 1; j++) {
        const int a = find(i), b = find(j);
        if (a != b) runs[std::max(a, b)].link = std::min(a, b);
      }
    }
  }
  st.runs = end - base;
  st.last_row_begin = row_begin;
  // Regions in raster order of their first run; a run's link becomes its region index. A region's
  // root is its first run, so roots are always renumbered before their members.
  int region = s * region_cap_;
  for (int i = base; i < end; i++) {
    DarkRun& r = runs[i];
    if (r.link == i) {
      regions_[static_cast<size_t>(region)] = {r.l, r.r, r.y, r.y, r.r - r.l + 1, i, i, region};
      r.link = -1 - region++;
      continue;
    }
    int root = i;
    while (runs[root].link >= 0) root = runs[root].link;
    r.link = runs[root].link;
    Region& b = regions_[static_cast<size_t>(-1 - r.link)];
    b.l = std::min<int32_t>(b.l, r.l);
    b.r = std::max<int32_t>(b.r, r.r);
    b.b = r.y;
    b.area += r.r - r.l + 1;
    runs[b.tail].next = i;
    b.tail = i;
  }
  st.regions = region - s * region_cap_;
}

int32_t DarkQuads::region_root(int32_t i) {
  while (regions_[i].parent != i) {
    regions_[i].parent = regions_[regions_[i].parent].parent;
    i = regions_[i].parent;
  }
  return i;
}

// True if no pixel outside the window can belong to the region (8-connected).
bool DarkQuads::clear_of_window(const Region& b) const {
  return (b.l > win_.x0 || !win_.x0) && (b.t > win_.y0 || !win_.y0) && (b.r < win_.x1 - 1 || win_.x1 == end_x_) &&
         (b.b < win_.y1 - 1 || win_.y1 == end_y_);
}

// Join regions across strip borders and collect the candidates in raster order.
void DarkQuads::stitch(int nstrips) {
  for (int s = 1; s < nstrips; s++) {
    const Strip &a = strips_[s - 1], &b = strips_[s];
    const int a_end = (s - 1) * run_cap_ + a.runs;
    int prev = a.last_row_begin;
    for (int i = s * run_cap_; i < b.first_row_end; i++) {
      while (prev < a_end && runs_[prev].r + 1 < runs_[i].l) ++prev;
      for (int j = prev; j < a_end && runs_[j].l <= runs_[i].r + 1; j++) {
        const int32_t p = region_root(-1 - runs_[i].link), q = region_root(-1 - runs_[j].link);
        if (p != q) regions_[std::max(p, q)].parent = std::min(p, q);
      }
    }
  }
  cand_.clear();
  for (int s = 0; s < nstrips; s++)
    for (int i = s * region_cap_, e = i + strips_[s].regions; i < e; i++) {
      const Region& r = regions_[i];
      if (r.parent == i) continue;
      Region& b = regions_[region_root(i)];
      b.l = std::min(b.l, r.l);
      b.r = std::max(b.r, r.r);
      b.t = std::min(b.t, r.t);
      b.b = std::max(b.b, r.b);
      b.area += r.area;
      runs_[b.tail].next = r.head;
      b.tail = r.tail;
    }
  for (int s = 0; s < nstrips; s++)
    for (int i = s * region_cap_, e = i + strips_[s].regions; i < e; i++) {
      const Region& b = regions_[i];
      if (b.area < 19 || b.parent != i) continue;
      const int w = b.r - b.l + 1, h = b.b - b.t + 1;
      if (w >= 6 && h >= 6 && w < 6 * h && h < 6 * w && b.area * 28ll >= int64_t(w) * h &&
          b.area * 100ll < 92ll * w * h)
        cand_.push(i);
    }
}

// Last try at a quad whose code does not read: motion mixes neighbouring cells. The extra lookups are
// paid for by requiring the image to match the drawn tag.
bool DarkQuads::read_smeared(const Img& im, const Quad& q, Detection& d) const {
  Detection r;
  Quad quad = q;
  auto dp = dp_;
  dp.refine_edges = false;
  dp.recover = dp.unsmear = true;
  if (!refine_and_decode(im, *fam_, *table_, dp, quad, r)) return false;
  to_opencv(r);
  PatternCorners fit;
  TagSmear smear;
  if (!fit_smeared_tag(im, *fam_, r.id, r.homography, fit, smear) || smear.misfit > .05 || smear.agreement < .55) return false;
  d = r;
  return set_smeared_corners(d, fit);
}

// Fit and decode the quad with corner estimates p (clockwise on screen). `area` is its area.
bool DarkQuads::fit_corners(const Img& im, const Point (&p)[4], double area, double min_side, Slot& slot) const {
  Detection& d = slot.d;
  // Fit each outer side on native pixel rows or columns. Interpolate the
  // displacement along the dominant axis from the brightest rising step.
  Point norm[4];
  double bias[4];
  for (int k = 0; k < 4; k++) {
    Point a = p[k], v = p[(k + 1) % 4] - a;
    bool vert = std::abs(v.y) > std::abs(v.x);
    double t0 = vert ? a.y : a.x, dt = vert ? v.y : v.x;
    double z0 = vert ? a.x : a.y, dz = vert ? v.x : v.y;
    int sign = (vert ? dt : -dt) > 0 ? 1 : -1;
    double tt = 0, t = 0, z = 0, tz = 0, w = 0;
    int num = 0;
    int count = int(std::abs(dt));
    int step = std::max(1, count / 30);
    const int bow = std::min(8, count / 35);  // lens curvature leaves the chord on long sides
    for (int j = 1; j < count; j += step) {
      int u = int(t0) + (dt > 0 ? j : -j);
      double pred = z0 + dz * (u - t0) / dt;
      int center = int(pred + .5);
      if (u < 0 || u >= (vert ? im.h : im.w) || center < 4 + bow || center >= (vert ? im.w : im.h) - 5 - bow) continue;
      auto ptr = im.buf + (vert ? u * im.stride + center : center * im.stride + u);
      int stride = sign * (vert ? 1 : im.stride);
      int best = 0, r = 0;
      for (int h = -1 - bow; h <= 2 + bow; h++) {
        int g = ptr[(h + 1) * stride] - ptr[h * stride];
        if (g > best) {
          best = g;
          r = h;
        }
      }
      if (best < 9) continue;
      double g0 = std::max(0, ptr[r * stride] - ptr[(r - 1) * stride]);
      double g1 = std::max(0, ptr[(r + 2) * stride] - ptr[(r + 1) * stride]);
      double hit = center + sign * (r + .5 + (g1 - g0) / (best + g0 + g1));
      double x = u - t0 - dt * .5, y = hit - pred;
      double weight = std::min(120, best);
      tt += weight * x * x;
      t += weight * x;
      z += weight * y;
      tz += weight * x * y;
      w += weight;
      num++;
    }
    if (num < 2 || num * step * 3 < count || w * tt - t * t < 1) return false;
    double slope = (w * tz - t * z) / (w * tt - t * t), offset = (z - slope * t) / w;
    double m = dz / dt + slope;
    norm[k] = vert ? Point{1, -m} : Point{-m, 1};
    bias[k] = z0 + .5 * dz + offset - m * (t0 + .5 * dt);
  }
  Quad q{};
  for (int i = 0; i < 4; i++) {
    int j = (i + 3) % 4;
    Point vec = norm[j].perp();
    double det = norm[i].dot(vec);
    if (std::abs(det) < .15) return false;
    Point a = (vec * bias[i] - norm[i].perp() * bias[j]) * (1 / det);
    if (!((a - p[i]).len() <= std::max(4., min_side * .3))) return false;
    q.p[i][0] = a.x + .5;
    q.p[i][1] = a.y + .5;
  }
  // Weak perspective prior for small quads.
  if (min_side < 16 && area < 3.5 * min_side * min_side) {
    for (int j = 0; j < 2; j++) {
      double bend = (q.p[0][j] + q.p[2][j] - q.p[1][j] - q.p[3][j]) * .235;
      if (std::abs(bend) < .6)
        for (int k = 0; k < 4; k++) q.p[k][j] += (k % 2 ? bend : -bend);
    }
  }
  auto dp = dp_;
  dp.refine_edges = false;
  dp.recover = true;
  slot.quad = true;
  if (!refine_and_decode(im, *fam_, *table_, dp, q, d)) {
    if (frame_.smeared && min_side > 14 && d.decision_margin >= 14 && read_smeared(im, q, d)) return true;
    if (min_side > 19 || area > 600 || d.decision_margin < 14) return false;
    bool ok = false;
    for (double shift : {-.13, .13, -.24}) {
      Quad alt = q;
      for (int i = 0; i < 4; i++)
        for (int j = 0; j < 2; j++) alt.p[i][j] += shift * (q.p[i][j] - q.p[(i + 2) % 4][j]) / min_side;
      if (refine_and_decode(im, *fam_, *table_, dp, alt, d) && d.decision_margin >= 24) {
        ok = true;
        break;
      }
    }
    if (!ok && min_side < 14) {
      for (double sharpen : {0.05, 0.6}) {
        dp.decode_sharpening = sharpen;
        if (refine_and_decode(im, *fam_, *table_, dp, q, d) && d.decision_margin >= 28) {
          ok = true;
          break;
        }
      }
    }
    if (!ok) return false;
  }
  to_opencv(d);
  if (!slot.whole) {
    fill_fallback_corner_cov(d, true, false);
    return true;
  }
  PatternCorners fit;
  bool fitted = false;
  if (min_side > 14) {
    double h[9];
    TagSmear smear;
    PatternCorners smeared;
    const bool smear_fitted = frame_.smeared && fit_smeared_tag(im, *fam_, d.id, d.homography, smeared, smear);
    if (smear_fitted && smear.motion >= 1) return set_smeared_corners(d, smeared);
    const bool ok = fit_tag_pattern(im, *fam_, d.id, d.homography, fit);
    // The smear fit has no lens curvature and can settle pixels off on a steep tag. The pattern fit
    // has it, and still copes with a little smear.
    if (smear_fitted && !(ok && (smear.motion < kLightSmear || corner_gap(fit, smeared) > kSmearDispute)))
      return set_smeared_corners(d, smeared);
    if (ok && homography_from_corners(fit.corners, h)) {
      std::memcpy(d.corners, fit.corners, sizeof d.corners);
      std::memcpy(d.homography, h, sizeof h);
      d.center[0] = h[2];
      d.center[1] = h[5];
      fitted = true;
    }
  }
  // Very large tags: the outer edges alone carry enough samples, and follow lens curvature better.
  if (min_side > 17 && (!fitted || min_side > 180))
    subpixel_refine_detection(im, *fam_, d);
  else if (!fitted)
    polish(im, *fam_, d);
  const auto scale_cov = [&d](int k, double sigma) {
    for (double& v : d.corner_cov[k]) v *= sigma * sigma;
  };
  const CornerCovModel& model = corner_cov_model();
  for (int k = 0; k < 4 && fitted; ++k) {
    if (d.corner_cov_fitted >> k & 1) scale_cov(k, model.pat_large);
    else set_pattern_corner_cov(d, k, fit.cov[k], fit.blur[k]);
  }
  const unsigned done = d.corner_cov_fitted;
  fill_fallback_corner_cov(d, true, true);
  if (!done)
    for (int k = 0; k < 4; ++k) scale_cov(k, model.pat_small);
  return true;
}

bool DarkQuads::try_region(const Img& im, const Region& b, int16_t* left, int16_t* right, Slot& slot) const {
  Point c{.5 * (b.l + b.r), .5 * (b.t + b.b)}, p[4] = {};
  // Only the ends of each row can be extreme points.
  const int rows = b.b - b.t + 1;
  std::fill(left, left + rows, int16_t{32767});
  std::fill(right, right + rows, int16_t{-1});
  for (int i = b.head; i >= 0; i = runs_[i].next) {
    const DarkRun& r = runs_[i];
    left[r.y - b.t] = std::min(left[r.y - b.t], r.l);
    right[r.y - b.t] = std::max(right[r.y - b.t], r.r);
  }
  int filled = 0;  // pixels inside the outline
  for (int i = 0; i < rows; i++) filled += std::max(0, right[i] - left[i] + 1);
  if (b.area > .94 * filled) return false;  // a tag has light cells inside its border
  auto far = [&](Point o) {
    double best = -1;
    Point v{};
    for (int i = 0; i < rows; i++) {
      Point a{double(left[i] + right[i] > 2 * o.x ? right[i] : left[i]), double(b.t + i)};
      double dist = (a - o).dot(a - o);
      if (dist > best) best = dist, v = a;
    }
    return v;
  };
  p[0] = far(c);
  p[2] = far(p[0]);
  Point normal = (p[2] - p[0]).perp();
  double top = -1e30, bot = 1e30;
  for (int i = 0; i < rows; i++)
    for (int x : {left[i], right[i]}) {
      Point a{double(x), double(b.t + i)};
      double v = a.dot(normal);
      if (v > top) top = v, p[1] = a;
      if (v < bot) bot = v, p[3] = a;
    }
  double area = (top - bot) * .5;
  const double box = double(b.r - b.l) * (b.b - b.t);
  double min_side = 1e9;
  for (int k = 0; k < 4; k++) min_side = std::min(min_side, (p[(k + 1) % 4] - p[k]).len());
  if (area >= 18 && area >= .105 * box && min_side >= 2.2 && b.area <= 1.4 * area && b.area <= 1.08 * area + 2 * min_side &&
      fit_corners(im, p, area, min_side, slot))
    return true;
  // Something dark touching the tag makes a false corner. Look for the four straightest sides.
  if (std::min(b.r - b.l, b.b - b.t) < 18 || b.area < .2 * box || b.area > .85 * box) return false;
  if (b.area > .9 * filled) return false;
  if (!straight_sides(left, right, rows, {b.l, b.r, b.t, b.b}, p)) return false;
  area = 0;
  min_side = 1e9;
  for (int k = 0; k < 4; k++) {
    const Point &u = p[k], &v = p[(k + 1) % 4];
    area += .5 * (u.x * v.y - v.x * u.y);
    min_side = std::min(min_side, (v - u).len());
  }
  return area >= 150 && min_side >= 9 && b.area <= 1.5 * area && b.area >= .3 * area && fit_corners(im, p, area, min_side, slot);
}

DarkQuads::Frame DarkQuads::inspect(const Img& im, int min_contrast) {
  Frame f;
  // Sensor noise: mean absolute difference of sparse neighbour pairs.
  int diff = 0, count = 0;
  for (int y = 0; y < im.h; y += 32)
    for (int x = 0; x + 1 < im.w; x += 40, count++) diff += std::min(20, std::abs(im.at(x, y) - im.at(x + 1, y)));
  f.contrast = std::max(min_contrast, count ? std::clamp(static_cast<int>(5.2 * diff / count + 4), 18, 62) : 18);
  // Smear: the share of a strong edge's height taken by its steepest one-pixel step is about 1 / L
  // after L pixels of motion. A sharp frame always has some edges above a half, in both directions.
  constexpr int kSpan = 20, kBins = 32;
  for (int axis = 0; axis < 2; axis++) {
    const int len = axis ? im.h : im.w, lines = axis ? im.w : im.h;
    const ptrdiff_t step = axis ? im.stride : 1, line = axis ? 1 : im.stride;
    int strong = 0, sharp = 0;
    for (int j = 16; j < lines; j += 32)
      for (int i = (j / 32 & 1) * 16; i + kSpan <= len; i += 32) {
        const uint8_t* p = im.buf + j * line + i * step;
        int lo = p[0], hi = p[0], steepest = 0;
        for (int k = 1; k < kSpan; k++) {
          const int v = p[k * step];
          lo = std::min(lo, v), hi = std::max(hi, v), steepest = std::max(steepest, std::abs(v - p[(k - 1) * step]));
        }
        if (hi - lo < 50) continue;
        strong++;
        sharp += kBins * steepest >= 15 * (hi - lo);
      }
    if (sharp * 5 >= strong) continue;
    f.smeared |= strong >= 12;
    f.grey_borders |= strong >= 20;
  }
  return f;
}

void DarkQuads::run(const Img& im, const Roi& window, const FamilyInfo& fam, const DecodeTable& table, const DecodeParams& dp,
                    const Frame& frame, const Kernels& k, ThreadPool& pool, std::vector<Detection>& out,
                    std::vector<Detection>* unprovable, Stats& st) {
  using Clock = std::chrono::steady_clock;
  const auto us = [](Clock::time_point a) {
    return static_cast<uint32_t>(std::chrono::duration_cast<std::chrono::microseconds>(Clock::now() - a).count());
  };
  auto t0 = Clock::now();
  st = Stats{};
  fam_ = &fam;
  table_ = &table;
  dp_ = dp;
  frame_ = frame;
  end_x_ = im.w / 4 * 4;  // pixels past the last whole tile are not searched
  end_y_ = im.h / 4 * 4;
  win_ = {window.x0, window.y0, std::min(window.x1, end_x_), std::min(window.y1, end_y_)};
  win_.x1 -= (win_.x1 - win_.x0) % 4;
  win_.y1 -= (win_.y1 - win_.y0) % 4;
  if (win_.x1 - win_.x0 < 8 || win_.y1 - win_.y0 < 8) return;
  const int nstrips = (win_.y1 - win_.y0 + kStripRows - 1) / kStripRows;
  run_cap_ = kStripRows * ((win_.x1 - win_.x0) / 2 + 1);
  region_cap_ = run_cap_;
  runs_.reserve_discard(static_cast<size_t>(nstrips) * run_cap_);
  regions_.reserve_discard(static_cast<size_t>(nstrips) * region_cap_);
  if (static_cast<int>(strips_.size()) < nstrips) strips_.resize(static_cast<size_t>(nstrips));
  if (static_cast<int>(scratch_.size()) < pool.size()) scratch_.resize(static_cast<size_t>(pool.size()));
  for (Scratch& ws : scratch_) {
    const size_t n = static_cast<size_t>(im.w);
    for (auto* b : {&ws.mn[0], &ws.mn[1], &ws.mn[2], &ws.mx[0], &ws.mx[1], &ws.mx[2], &ws.dmn, &ws.dmx, &ws.thr, &ws.valid})
      b->reserve_discard(n + 64);
    ws.left.reserve_discard(static_cast<size_t>(im.h));
    ws.right.reserve_discard(static_cast<size_t>(im.h));
    ws.wbits.reserve_discard(n / 64 + 2);
    ws.bbits.reserve_discard(n / 64 + 2);
  }
  pool.run(nstrips, [&](int s, int worker) { label_strip(im, k, s, scratch_[static_cast<size_t>(worker)]); });
  stitch(nstrips);
  st.num_regions = static_cast<uint32_t>(cand_.size());
  st.segment_us = us(t0);

  t0 = Clock::now();
  const int n = static_cast<int>(cand_.size());
  slots_.reserve_discard(static_cast<size_t>(n) + 1);
  pool.run(n, [&](int i, int worker) {
    Slot& s = slots_[i];
    s.quad = false;
    s.whole = !unprovable || clear_of_window(regions_[cand_[i]]);
    s.d = Detection{};
    s.ok = try_region(im, regions_[cand_[i]], scratch_[static_cast<size_t>(worker)].left.data(),
                      scratch_[static_cast<size_t>(worker)].right.data(), s);
  });
  found_.clear();
  whole_.clear();
  for (int i = 0; i < n; i++) {
    st.num_quads += slots_[i].quad;
    if (!slots_[i].ok) continue;
    found_.push_back(slots_[i].d);
    whole_.push(slots_[i].whole);
  }
  if (!unprovable) {
    if (found_.size() > 1) dedup_detections(found_);
    out.insert(out.end(), found_.begin(), found_.end());
  } else {
    // The full frame's de-duplication could prefer the other one of an overlapping pair.
    for (size_t i = 0; i < found_.size(); i++)
      for (size_t j = 0; j < found_.size() && whole_[i]; j++)
        if (j != i && found_[j].id == found_[i].id && quads_overlap(found_[i].corners, found_[j].corners)) whole_[i] = 0;
    for (size_t i = 0; i < found_.size(); i++) (whole_[i] ? out : *unprovable).push_back(found_[i]);
  }
  st.decode_us = us(t0);
}

}  // namespace orion::detail::fast
