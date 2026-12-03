// Template implementation for synth.h (included at the end of synth.h).
#pragma once

#include <algorithm>
#include <cmath>

namespace hyperion::synth {

namespace detail {

struct PlaneMap {
  // Undistorted normalised (x, y, 1) -> tag-plane (a, b): Hinv = [r1 r2 t]^-1.
  double Hinv[9];
  bool ok = false;
};

inline PlaneMap make_plane_map(const Pose& p) {
  const auto& R = p.R;
  const double H[9] = {R[0], R[1], p.t[0], R[3], R[4], p.t[1], R[6], R[7], p.t[2]};
  PlaneMap m;
  const double a = H[0], b = H[1], c = H[2], d = H[3], e = H[4], f = H[5], g = H[6], h = H[7], i = H[8];
  const double A = e * i - f * h, B = -(d * i - f * g), C = d * h - e * g;
  const double det = a * A + b * B + c * C;
  if (std::fabs(det) < 1e-15) return m;
  const double inv = 1.0 / det;
  m.Hinv[0] = A * inv;
  m.Hinv[1] = -(b * i - c * h) * inv;
  m.Hinv[2] = (b * f - c * e) * inv;
  m.Hinv[3] = B * inv;
  m.Hinv[4] = (a * i - c * g) * inv;
  m.Hinv[5] = -(a * f - c * d) * inv;
  m.Hinv[6] = C * inv;
  m.Hinv[7] = -(a * h - b * g) * inv;
  m.Hinv[8] = (a * e - b * d) * inv;
  m.ok = true;
  return m;
}

// Pixel (u, v) -> plane (a, b). False if behind the camera or the unprojection failed.
inline bool pixel_to_plane(const Camera& cam, const PlaneMap& m, double u, double v, double& a, double& b) {
  double x, y;
  if (!cam.unproject(u, v, x, y)) return false;
  const double A = m.Hinv[0] * x + m.Hinv[1] * y + m.Hinv[2];
  const double B = m.Hinv[3] * x + m.Hinv[4] * y + m.Hinv[5];
  const double W = m.Hinv[6] * x + m.Hinv[7] * y + m.Hinv[8];
  if (!(W > 1e-12)) return false;
  a = A / W;
  b = B / W;
  return true;
}

inline bool project_plane_point(const Camera& cam, const Pose& p, double a, double b, double& u, double& v) {
  const auto& R = p.R;
  const double X = R[0] * a + R[1] * b + p.t[0];
  const double Y = R[3] * a + R[4] * b + p.t[1];
  const double Z = R[6] * a + R[7] * b + p.t[2];
  if (Z <= 1e-6) return false;
  cam.project_normalized(X / Z, Y / Z, u, v);
  return true;
}

}  // namespace detail

template <class Shade>
void render_plane(ImageF& img, const Camera& cam, const Pose& pose, double E, Shade&& shade, int ss) {
  detail::PlaneMap m = detail::make_plane_map(pose);
  if (!m.ok) return;
  // Projected bounding box from a dense sampling of the patch outline.
  double umin = 1e300, umax = -1e300, vmin = 1e300, vmax = -1e300;
  int nvis = 0;
  const int N = 64;
  for (int s = 0; s < 4; ++s) {
    for (int k = 0; k <= N; ++k) {
      const double t = -E + 2 * E * k / N;
      double a = 0, b = 0;
      switch (s) {
        case 0: a = t; b = -E; break;
        case 1: a = E; b = t; break;
        case 2: a = t; b = E; break;
        default: a = -E; b = t; break;
      }
      double u, v;
      if (!detail::project_plane_point(cam, pose, a, b, u, v)) continue;
      ++nvis;
      umin = std::min(umin, u); umax = std::max(umax, u);
      vmin = std::min(vmin, v); vmax = std::max(vmax, v);
    }
  }
  if (nvis == 0) return;
  const int x0 = std::max(0, static_cast<int>(std::floor(umin)) - 2);
  const int x1 = std::min(img.width - 1, static_cast<int>(std::ceil(umax)) + 2);
  const int y0 = std::max(0, static_cast<int>(std::floor(vmin)) - 2);
  const int y1 = std::min(img.height - 1, static_cast<int>(std::ceil(vmax)) + 2);
  if (x0 > x1 || y0 > y1) return;

  auto eval = [&](double u, double v, float& val) -> bool {
    double a, b;
    if (!detail::pixel_to_plane(cam, m, u, v, a, b)) return false;
    if (std::fabs(a) > E || std::fabs(b) > E) return false;
    return shade(a, b, val);
  };

  for (int y = y0; y <= y1; ++y) {
    for (int x = x0; x <= x1; ++x) {
      // Probe a 3x3 lattice (corners, edge mid-points, centre); uniform -> no supersampling.
      float pv[9];
      bool pin[9];
      int k = 0;
      for (int j = -1; j <= 1; ++j)
        for (int i = -1; i <= 1; ++i, ++k) pin[k] = eval(x + 0.5 * i, y + 0.5 * j, pv[k]);
      bool uniform = true;
      for (int q = 1; q < 9 && uniform; ++q)
        uniform = (pin[q] == pin[0]) && (!pin[q] || pv[q] == pv[0]);
      float& dst = img.at(x, y);
      if (uniform) {
        if (pin[0]) dst = pv[0];
        continue;
      }
      double sum = 0;
      int inside = 0;
      for (int j = 0; j < ss; ++j) {
        for (int i = 0; i < ss; ++i) {
          float val;
          if (eval(x - 0.5 + (i + 0.5) / ss, y - 0.5 + (j + 0.5) / ss, val)) {
            sum += val;
            ++inside;
          }
        }
      }
      const double n = static_cast<double>(ss) * ss;
      dst = static_cast<float>(sum / n + dst * (1.0 - inside / n));
    }
  }
}

}  // namespace hyperion::synth
