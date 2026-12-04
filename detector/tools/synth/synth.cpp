#include "synth.h"

#include <cmath>
#include <cstdio>
#include <cstring>

#include "hyperion/tag_family.h"
#include "prng.h"

#ifdef HYPERION_SYNTH_HAVE_JPEG
#include <turbojpeg.h>
#endif

namespace hyperion::synth {

Camera Camera::from_hfov(int w, int h, double hfov_deg) {
  Camera c;
  c.width = w;
  c.height = h;
  c.fx = c.fy = (w / 2.0) / detmath::tan(hfov_deg * M_PI / 360.0);
  c.cx = (w - 1) / 2.0;
  c.cy = (h - 1) / 2.0;
  return c;
}

void Camera::project_normalized(double x, double y, double& u, double& v) const {
  double xd = x, yd = y;
  if (has_distortion()) {
    const double r2 = x * x + y * y;
    const double radial = 1 + r2 * (k1 + r2 * (k2 + r2 * k3));
    xd = x * radial + 2 * p1 * x * y + p2 * (r2 + 2 * x * x);
    yd = y * radial + p1 * (r2 + 2 * y * y) + 2 * p2 * x * y;
  }
  u = fx * xd + cx;
  v = fy * yd + cy;
}

bool Camera::unproject(double u, double v, double& x, double& y) const {
  const double xd = (u - cx) / fx, yd = (v - cy) / fy;
  x = xd;
  y = yd;
  if (!has_distortion()) return true;
  for (int it = 0; it < 30; ++it) {
    const double r2 = x * x + y * y;
    const double radial = 1 + r2 * (k1 + r2 * (k2 + r2 * k3));
    const double fxv = x * radial + 2 * p1 * x * y + p2 * (r2 + 2 * x * x) - xd;
    const double fyv = y * radial + p1 * (r2 + 2 * y * y) + 2 * p2 * x * y - yd;
    const double dR = k1 + 2 * k2 * r2 + 3 * k3 * r2 * r2;
    const double j00 = radial + 2 * x * x * dR + 2 * p1 * y + 6 * p2 * x;
    const double j01 = 2 * x * y * dR + 2 * p1 * x + 2 * p2 * y;
    const double j10 = 2 * x * y * dR + 2 * p1 * x + 2 * p2 * y;
    const double j11 = radial + 2 * y * y * dR + 6 * p1 * y + 2 * p2 * x;
    const double det = j00 * j11 - j01 * j10;
    if (!(det > 1e-9)) return false;
    const double dx = (j11 * fxv - j01 * fyv) / det;
    const double dy = (-j10 * fxv + j00 * fyv) / det;
    x -= dx;
    y -= dy;
    if (std::fabs(dx) + std::fabs(dy) < 1e-14) break;
  }
  // Verify (also rejects the folded region beyond the distortion maximum).
  double uu, vv;
  project_normalized(x, y, uu, vv);
  if (std::fabs(uu - u) > 1e-6 || std::fabs(vv - v) > 1e-6) return false;
  const double r2 = x * x + y * y;
  const double radial = 1 + r2 * (k1 + r2 * (k2 + r2 * k3));
  const double dR = k1 + 2 * k2 * r2 + 3 * k3 * r2 * r2;
  return radial + 2 * r2 * dR > 0;  // radial map still monotonic here
}

Gray8::Gray8(int w, int h, int stride_) : width(w), height(h) {
  stride = stride_ > 0 ? stride_ : w;
  buf.assign(static_cast<size_t>(stride) * h + 64, 0);
}

Pose Pose::make(double X, double Y, double Z, double tilt_deg, double tilt_axis_deg, double roll_deg) {
  Pose p;
  const double r = roll_deg * M_PI / 180, cr = detmath::cos(r), sr = detmath::sin(r);
  const double Rz[9] = {cr, -sr, 0, sr, cr, 0, 0, 0, 1};
  const double phi = tilt_axis_deg * M_PI / 180;
  const double ax = detmath::cos(phi), ay = detmath::sin(phi), az = 0;
  const double th = tilt_deg * M_PI / 180, c = detmath::cos(th), s = detmath::sin(th), C = 1 - c;
  const double Ra[9] = {c + ax * ax * C,      ax * ay * C - az * s, ax * az * C + ay * s,
                        ay * ax * C + az * s, c + ay * ay * C,      ay * az * C - ax * s,
                        az * ax * C - ay * s, az * ay * C + ax * s, c + az * az * C};
  for (int i = 0; i < 3; ++i)
    for (int j = 0; j < 3; ++j) {
      double acc = 0;
      for (int k = 0; k < 3; ++k) acc += Ra[i * 3 + k] * Rz[k * 3 + j];
      p.R[i * 3 + j] = acc;
    }
  p.t = {X, Y, Z};
  return p;
}

bool render_tag(ImageF& img, const Camera& cam, const TagSpec& tag, TagGT& gt, int ss) {
  int g = 0;
  std::vector<uint8_t> cells;
  if (!tag_cells(tag.family, tag.id, g, cells)) return false;
  const double half = tag.size / 2, cell = tag.size / g;
  const double E = half + tag.quiet_cells * cell;
  const float black = tag.black, white = tag.white;

  gt.family = tag.family;
  gt.id = tag.id;
  const double tc[4][2] = {{-half, half}, {half, half}, {half, -half}, {-half, -half}};
  for (int k = 0; k < 4; ++k)
    if (!detail::project_plane_point(cam, tag.pose, tc[k][0], tc[k][1], gt.corners[k][0], gt.corners[k][1]))
      return false;
  double mn = 1e300;
  for (int k = 0; k < 4; ++k) {
    const double dx = gt.corners[(k + 1) & 3][0] - gt.corners[k][0];
    const double dy = gt.corners[(k + 1) & 3][1] - gt.corners[k][1];
    mn = std::min(mn, std::sqrt(dx * dx + dy * dy));
  }
  gt.side_px = mn;
  // Tilt: angle between the tag normal (tag +z) and the viewing ray to the tag centre.
  {
    const auto& R = tag.pose.R;
    const double nx = R[2], ny = R[5], nz = R[8];
    const double tx = tag.pose.t[0], ty = tag.pose.t[1], tz = tag.pose.t[2];
    const double tn = std::sqrt(tx * tx + ty * ty + tz * tz);
    gt.tilt_deg = detmath::acos(std::min(1.0, std::fabs(nx * tx + ny * ty + nz * tz) / tn)) * 180 / M_PI;
  }
  // Visibility: the whole quiet zone outline must be inside the image.
  gt.fully_visible = true;
  for (int s = 0; s < 4 && gt.fully_visible; ++s)
    for (int k = 0; k <= 16; ++k) {
      const double t = -E + 2 * E * k / 16;
      const double a = (s == 0) ? t : (s == 1) ? E : (s == 2) ? t : -E;
      const double b = (s == 0) ? -E : (s == 1) ? t : (s == 2) ? E : t;
      double u, v;
      if (!detail::project_plane_point(cam, tag.pose, a, b, u, v) || u < 0.5 || v < 0.5 ||
          u > cam.width - 1.5 || v > cam.height - 1.5) {
        gt.fully_visible = false;
        break;
      }
    }

  render_plane(img, cam, tag.pose, E,
               [&](double a, double b, float& val) {
                 if (std::fabs(a) >= half || std::fabs(b) >= half) {
                   val = white;
                   return true;
                 }
                 int cx = static_cast<int>(std::floor((a + half) / cell));
                 int cy = static_cast<int>(std::floor((b + half) / cell));
                 cx = std::clamp(cx, 0, g - 1);
                 cy = std::clamp(cy, 0, g - 1);
                 val = cells[static_cast<size_t>(cy) * g + cx] ? white : black;
                 return true;
               },
               ss);
  return true;
}

namespace {
bool point_in_poly(const std::vector<std::array<double, 2>>& p, double x, double y) {
  bool in = false;
  const size_t n = p.size();
  for (size_t i = 0, j = n - 1; i < n; j = i++) {
    if ((p[i][1] > y) != (p[j][1] > y)) {
      const double xi = p[j][0] + (y - p[j][1]) * (p[i][0] - p[j][0]) / (p[i][1] - p[j][1]);
      if (x < xi) in = !in;
    }
  }
  return in;
}

template <class Inside>
void fill_shape(ImageF& img, double bx0, double by0, double bx1, double by1, float value, int ss, Inside&& inside) {
  const int x0 = std::max(0, static_cast<int>(std::floor(bx0)) - 1);
  const int x1 = std::min(img.width - 1, static_cast<int>(std::ceil(bx1)) + 1);
  const int y0 = std::max(0, static_cast<int>(std::floor(by0)) - 1);
  const int y1 = std::min(img.height - 1, static_cast<int>(std::ceil(by1)) + 1);
  for (int y = y0; y <= y1; ++y)
    for (int x = x0; x <= x1; ++x) {
      bool p[5] = {inside(x - 0.5, y - 0.5), inside(x + 0.5, y - 0.5), inside(x - 0.5, y + 0.5),
                   inside(x + 0.5, y + 0.5), inside(x, y)};
      if (p[0] == p[1] && p[1] == p[2] && p[2] == p[3] && p[3] == p[4]) {
        if (p[0]) img.at(x, y) = value;
        continue;
      }
      int cnt = 0;
      for (int j = 0; j < ss; ++j)
        for (int i = 0; i < ss; ++i)
          cnt += inside(x - 0.5 + (i + 0.5) / ss, y - 0.5 + (j + 0.5) / ss);
      const float c = static_cast<float>(cnt) / (ss * ss);
      img.at(x, y) = img.at(x, y) * (1 - c) + value * c;
    }
}
}  // namespace

void fill_polygon(ImageF& img, const std::vector<std::array<double, 2>>& poly, float value, int ss) {
  if (poly.size() < 3) return;
  double bx0 = 1e300, by0 = 1e300, bx1 = -1e300, by1 = -1e300;
  for (auto& p : poly) {
    bx0 = std::min(bx0, p[0]); bx1 = std::max(bx1, p[0]);
    by0 = std::min(by0, p[1]); by1 = std::max(by1, p[1]);
  }
  fill_shape(img, bx0, by0, bx1, by1, value, ss, [&](double x, double y) { return point_in_poly(poly, x, y); });
}

void fill_ellipse(ImageF& img, double cx, double cy, double rx, double ry, double angle, float value, int ss) {
  const double c = detmath::cos(angle), s = detmath::sin(angle), r = std::max(rx, ry);
  fill_shape(img, cx - r, cy - r, cx + r, cy + r, value, ss, [&](double x, double y) {
    const double dx = x - cx, dy = y - cy;
    const double u = (c * dx + s * dy) / rx, v = (-s * dx + c * dy) / ry;
    return u * u + v * v <= 1.0;
  });
}

void add_gaussian_spot(ImageF& img, double cx, double cy, double sigma, float amplitude) {
  const int r = static_cast<int>(std::ceil(4 * sigma));
  const int x0 = std::max(0, static_cast<int>(cx) - r), x1 = std::min(img.width - 1, static_cast<int>(cx) + r);
  const int y0 = std::max(0, static_cast<int>(cy) - r), y1 = std::min(img.height - 1, static_cast<int>(cy) + r);
  const double k = -0.5 / (sigma * sigma);
  for (int y = y0; y <= y1; ++y)
    for (int x = x0; x <= x1; ++x) {
      const double d2 = (x - cx) * (x - cx) + (y - cy) * (y - cy);
      img.at(x, y) += amplitude * static_cast<float>(detmath::exp(d2 * k));
    }
}

void gaussian_blur(ImageF& img, double sigma) {
  if (sigma <= 0.05) return;
  const int r = std::max(1, static_cast<int>(std::ceil(3.5 * sigma)));
  std::vector<float> k(2 * r + 1);
  double sum = 0;
  for (int i = -r; i <= r; ++i) sum += k[i + r] = static_cast<float>(detmath::exp(-0.5 * i * i / (sigma * sigma)));
  for (auto& v : k) v = static_cast<float>(v / sum);
  const int w = img.width, h = img.height;
  std::vector<float> tmp(img.px.size());
  for (int y = 0; y < h; ++y)
    for (int x = 0; x < w; ++x) {
      double acc = 0;
      for (int i = -r; i <= r; ++i) acc += k[i + r] * img.at(std::clamp(x + i, 0, w - 1), y);
      tmp[static_cast<size_t>(y) * w + x] = static_cast<float>(acc);
    }
  for (int y = 0; y < h; ++y)
    for (int x = 0; x < w; ++x) {
      double acc = 0;
      for (int i = -r; i <= r; ++i) acc += k[i + r] * tmp[static_cast<size_t>(std::clamp(y + i, 0, h - 1)) * w + x];
      img.at(x, y) = static_cast<float>(acc);
    }
}

void motion_blur(ImageF& img, double length_px, double angle_deg) {
  if (length_px < 0.5) return;
  const int n = std::max(2, static_cast<int>(std::ceil(length_px * 2)) + 1);
  const double dx = detmath::cos(angle_deg * M_PI / 180) * length_px, dy = detmath::sin(angle_deg * M_PI / 180) * length_px;
  const int w = img.width, h = img.height;
  ImageF out(w, h);
  auto sample = [&](double x, double y) {
    x = std::clamp(x, 0.0, w - 1.0);
    y = std::clamp(y, 0.0, h - 1.0);
    const int xi = std::min(static_cast<int>(x), w - 2 < 0 ? 0 : w - 2), yi = std::min(static_cast<int>(y), h - 2 < 0 ? 0 : h - 2);
    const double fx = x - xi, fy = y - yi;
    const int xj = std::min(xi + 1, w - 1), yj = std::min(yi + 1, h - 1);
    return (1 - fx) * (1 - fy) * img.at(xi, yi) + fx * (1 - fy) * img.at(xj, yi) + (1 - fx) * fy * img.at(xi, yj) +
           fx * fy * img.at(xj, yj);
  };
  for (int y = 0; y < h; ++y)
    for (int x = 0; x < w; ++x) {
      double acc = 0;
      for (int i = 0; i < n; ++i) {
        const double t = (static_cast<double>(i) / (n - 1)) - 0.5;
        acc += sample(x + t * dx, y + t * dy);
      }
      out.at(x, y) = static_cast<float>(acc / n);
    }
  img = std::move(out);
}

void to_gray8(const ImageF& img, Gray8& out, double gain, double gamma, double read_noise, double shot_noise,
              std::mt19937_64& rng) {
  if (out.width != img.width || out.height != img.height) out = Gray8(img.width, img.height);
  Normal nd;  // portable (prng.h)
  const double ig = 1.0 / gamma;
  for (int y = 0; y < img.height; ++y) {
    uint8_t* row = out.row(y);
    for (int x = 0; x < img.width; ++x) {
      double v = std::max(0.0, gain * img.at(x, y));
      if (shot_noise > 0) v += shot_noise * std::sqrt(v) * nd(rng);
      v = std::clamp(v, 0.0, 1.0);
      double o = detmath::pow(v, ig) * 255.0;
      if (read_noise > 0) o += read_noise * nd(rng);
      row[x] = static_cast<uint8_t>(std::clamp(std::lround(o), 0L, 255L));
    }
  }
}

bool jpeg_roundtrip(Gray8& img, int quality) {
#ifdef HYPERION_SYNTH_HAVE_JPEG
  tjhandle c = tjInitCompress();
  unsigned char* jbuf = nullptr;
  unsigned long jsize = 0;
  int rc = tjCompress2(c, img.buf.data(), img.width, img.stride, img.height, TJPF_GRAY, &jbuf, &jsize, TJSAMP_GRAY,
                       quality, TJFLAG_ACCURATEDCT);
  tjDestroy(c);
  if (rc != 0) return false;
  tjhandle d = tjInitDecompress();
  rc = tjDecompress2(d, jbuf, jsize, img.buf.data(), img.width, img.stride, img.height, TJPF_GRAY, TJFLAG_ACCURATEDCT);
  tjDestroy(d);
  tjFree(jbuf);
  return rc == 0;
#else
  (void)img;
  (void)quality;
  return false;
#endif
}

bool write_pgm(const char* path, const Gray8& img) {
  FILE* f = std::fopen(path, "wb");
  if (!f) return false;
  std::fprintf(f, "P5\n%d %d\n255\n", img.width, img.height);
  for (int y = 0; y < img.height; ++y) std::fwrite(img.row(y), 1, img.width, f);
  std::fclose(f);
  return true;
}

bool read_pgm(const char* path, Gray8& img) {
  FILE* f = std::fopen(path, "rb");
  if (!f) return false;
  char magic[3] = {};
  int w = 0, h = 0, maxv = 0;
  if (std::fscanf(f, "%2s %d %d %d", magic, &w, &h, &maxv) != 4 || std::strcmp(magic, "P5") != 0 || maxv != 255 ||
      w <= 0 || h <= 0) {
    std::fclose(f);
    return false;
  }
  std::fgetc(f);
  img = Gray8(w, h);
  bool ok = true;
  for (int y = 0; y < h && ok; ++y) ok = std::fread(img.row(y), 1, w, f) == static_cast<size_t>(w);
  std::fclose(f);
  return ok;
}

}  // namespace hyperion::synth
