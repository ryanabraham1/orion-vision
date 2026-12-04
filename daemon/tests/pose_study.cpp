// Offline study of the weighted pose solve on a synthetic scene (not a test; prints tables).
//   pose_study [--w 800] [--h 600] [--scene field] [--seeds 3] [--raw] [--frames 120]
// Renders the scene exactly like the synthetic: source (MJPEG round trip unless --raw), detects
// with the daemon's default detector config, and compares
//   1. the detector's claimed corner covariance against the true corner error, and
//   2. pose solver variants on identical detections (and on true corners + noise drawn from the
//      claimed covariances), and
//   3. the weighted cost of the unweighted vs the weighted solution (optimiser check).
#include <turbojpeg.h>

#include <algorithm>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <map>
#include <memory>
#include <numeric>
#include <random>
#include <string>
#include <vector>

#include "camera/synthetic_scene.h"
#include "decode/jpeg.h"
#include "orion/detector.h"
#include "pose/field_layout.h"
#include "pose/pose_solver.h"

using namespace orion;

namespace {

const Vec3 kCornerCv(int i, double h) {
  const Vec3 c[4] = {{-h, h, 0}, {h, h, 0}, {h, -h, 0}, {-h, -h, 0}};
  return c[i];
}

bool jpeg_roundtrip(std::vector<uint8_t>& img, int w, int h, JpegLumaDecoder& dec) {
  tjhandle tj = tjInitCompress();
  std::vector<uint8_t> uv(size_t((w + 1) / 2) * size_t((h + 1) / 2), 128);
  const unsigned char* planes[3] = {img.data(), uv.data(), uv.data()};
  int strides[3] = {w, (w + 1) / 2, (w + 1) / 2};
  unsigned char* buf = nullptr;
  unsigned long size = 0;
  int r = tjCompressFromYUVPlanes(tj, planes, w, strides, h, TJSAMP_420, &buf, &size, 92, TJFLAG_FASTDCT);
  tjDestroy(tj);
  if (r != 0) return false;
  std::string err;
  bool ok = dec.decode(buf, size, img.data(), w, w, h, &err);
  tjFree(buf);
  return ok;
}

struct Frame {
  int k = 0, seed = 0;
  Pose3 robot_true, cam_true;   // WPILib field->robot / field->camera
  std::vector<TagIn> tags;      // detections (all, sorted by id)
  std::vector<uint8_t> fitted;  // corner_cov_fitted per tag
  std::vector<std::array<std::array<double, 2>, 4>> truth;   // true raw pixel corners per tag
};

double spearman(std::vector<double> a, std::vector<double> b) {
  auto rank = [](std::vector<double>& v) {
    std::vector<size_t> idx(v.size());
    std::iota(idx.begin(), idx.end(), 0);
    std::sort(idx.begin(), idx.end(), [&](size_t i, size_t j) { return v[i] < v[j]; });
    std::vector<double> r(v.size());
    for (size_t i = 0; i < idx.size();) {
      size_t j = i;
      while (j + 1 < idx.size() && v[idx[j + 1]] == v[idx[i]]) ++j;
      for (size_t q = i; q <= j; ++q) r[idx[q]] = 0.5 * double(i + j);
      i = j + 1;
    }
    v = r;
  };
  rank(a);
  rank(b);
  const double n = double(a.size());
  double ma = std::accumulate(a.begin(), a.end(), 0.0) / n, mb = std::accumulate(b.begin(), b.end(), 0.0) / n;
  double sab = 0, saa = 0, sbb = 0;
  for (size_t i = 0; i < a.size(); ++i) {
    sab += (a[i] - ma) * (b[i] - mb);
    saa += (a[i] - ma) * (a[i] - ma);
    sbb += (b[i] - mb) * (b[i] - mb);
  }
  return sab / std::sqrt(saa * sbb);
}

// Information {a,b,c} in normalized units exactly as PoseSolver::corner_information (weighted).
void info(const CameraModel& m, const double px[2], const double xn[2], const double cov[3], double model_sigma,
          double W[3]) {
  double c[3];
  sanitize_corner_cov(cov, c);
  c[0] += model_sigma * model_sigma;
  c[2] += model_sigma * model_sigma;
  const double det = c[0] * c[2] - c[1] * c[1];
  const double si[3] = {c[2] / det, -c[1] / det, c[0] / det};
  double Jd[2][2];
  m.distort_jacobian(xn[0], xn[1], Jd);
  (void)px;
  const double a = si[0], b = si[1], d = si[2];
  const double t00 = a * Jd[0][0] + b * Jd[1][0], t01 = a * Jd[0][1] + b * Jd[1][1];
  const double t10 = b * Jd[0][0] + d * Jd[1][0], t11 = b * Jd[0][1] + d * Jd[1][1];
  W[0] = Jd[0][0] * t00 + Jd[1][0] * t10;
  W[1] = Jd[0][0] * t01 + Jd[1][0] * t11;
  W[2] = Jd[0][1] * t01 + Jd[1][1] * t11;
}

/// Weighted cost (solver's metric) of a solution given as WPILib field->camera.
double wcost(const CameraModel& m, const FieldLayout& L, double tag_size, const std::vector<TagIn>& tags,
             const Pose3& field_camera, double model_sigma, bool unit) {
  const Pose3 cv_T_field = Pose3{field_camera.R * kCvToWpiCam, field_camera.t}.inverse();
  double s = 0;
  for (const auto& t : tags) {
    const FieldTag* ft = L.find(t.id);
    if (!ft) continue;
    for (int i = 0; i < 4; ++i) {
      double xn[2];
      m.undistort_normalized(t.corners[i][0], t.corners[i][1], xn[0], xn[1]);
      double W[3] = {1, 0, 1};
      if (!unit) info(m, t.corners[i], xn, t.corner_cov[i], model_sigma, W);
      Vec3 c = cv_T_field * (ft->pose * (kCvToWpiTag * kCornerCv(i, tag_size / 2)));
      double rx = c.x / c.z - xn[0], ry = c.y / c.z - xn[1];
      s += W[0] * rx * rx + 2 * W[1] * rx * ry + W[2] * ry * ry;
    }
  }
  return s;
}

struct Acc {
  std::vector<double> ex, ey;
  double worst = 0;
  int worst_k = -1, n_fail = 0;
  void add(double x, double y, int k) {
    ex.push_back(x);
    ey.push_back(y);
    double e = std::hypot(x, y);
    if (e > worst) worst = e, worst_k = k;
  }
  static double rms(const std::vector<double>& v) {
    double s = 0;
    for (double x : v) s += x * x;
    return v.empty() ? NAN : std::sqrt(s / double(v.size()));
  }
  static double mean(const std::vector<double>& v) {
    return v.empty() ? NAN : std::accumulate(v.begin(), v.end(), 0.0) / double(v.size());
  }
};

}  // namespace

int main(int argc, char** argv) {
  int W = 800, H = 600, seeds = 3, frames = 120;
  bool raw = false;
  std::string scene = "field";
  for (int i = 1; i < argc; ++i) {
    std::string a = argv[i];
    auto next = [&] { return std::string(i + 1 < argc ? argv[++i] : ""); };
    if (a == "--w") W = std::stoi(next());
    else if (a == "--h") H = std::stoi(next());
    else if (a == "--seeds") seeds = std::stoi(next());
    else if (a == "--frames") frames = std::stoi(next());
    else if (a == "--scene") scene = next();
    else if (a == "--raw") raw = true;
  }
  FieldLayoutStore store("/nonexistent-orion-study-dir");
  store.load();
  const FieldLayout L = *store.get(FieldLayoutStore::kDefault);
  const CameraModel cam = synthetic_camera_model(W, H);
  const Pose3 r2c = pose_from_transform_cfg(0.3, 0, 0.5, 0, -10, 0);
  const double tag_size = 0.1651;

  // Daemon default detector config (DetectorCfg{} through detector_config()).
  DetectorConfig dc;
  dc.family = TagFamily::Tag36h11;
  dc.threads = 2;
  dc.quad_decimate = 1.0f;
  dc.quad_sigma = 0.0f;
  dc.refine_edges = true;
  dc.subpixel_refine = true;
  dc.decode_sharpening = 0.25f;
  dc.max_hamming = 1;
  dc.min_decision_margin = 30.0f;
  dc.min_tag_side_px = 6.0f;
  Detector det(dc);
  auto dec = make_turbo_luma_decoder();

  std::vector<Frame> all;
  for (int seed = 1; seed <= seeds; ++seed) {
    SceneParams sp;
    sp.scene = scene;
    sp.width = W;
    sp.height = H;
    sp.frames = frames;
    sp.seed = uint32_t(seed);
    const auto bg = make_scene_background(sp);
    std::vector<uint8_t> img;
    std::vector<Detection> d;
    for (int k = 0; k < frames; ++k) {
      Frame f;
      f.k = k;
      f.seed = seed;
      f.robot_true = synthetic_robot_pose(sp, k);
      f.cam_true = f.robot_true * r2c;
      render_scene(sp, cam, L, f.cam_true, k, img, bg);
      if (!raw && !jpeg_roundtrip(img, W, H, *dec)) {
        std::fprintf(stderr, "jpeg failed\n");
        return 1;
      }
      int n = det.detect(ImageU8{img.data(), W, H, W}, d);
      std::sort(d.begin(), d.begin() + n, [](const Detection& a, const Detection& b) { return a.id < b.id; });
      const Pose3 cv_T_field = Pose3{f.cam_true.R * kCvToWpiCam, f.cam_true.t}.inverse();
      for (int i = 0; i < n; ++i) {
        TagIn t;
        t.id = d[size_t(i)].id;
        t.hamming = d[size_t(i)].hamming;
        t.decision_margin = d[size_t(i)].decision_margin;
        std::memcpy(t.corners, d[size_t(i)].corners, sizeof t.corners);
        std::memcpy(t.corner_cov, d[size_t(i)].corner_cov, sizeof t.corner_cov);
        const FieldTag* ft = L.find(t.id);
        if (!ft) continue;
        std::array<std::array<double, 2>, 4> tr;
        for (int c = 0; c < 4; ++c) {
          Vec3 p = cv_T_field * (ft->pose * (kCvToWpiTag * kCornerCv(c, tag_size / 2)));
          cam.distort_project(p.x / p.z, p.y / p.z, tr[size_t(c)][0], tr[size_t(c)][1]);
        }
        f.tags.push_back(t);
        f.fitted.push_back(d[size_t(i)].corner_cov_fitted);
        f.truth.push_back(tr);
      }
      all.push_back(std::move(f));
    }
  }

  // ---------------------------------------------------------------------------------------------
  // 1. Corner covariance vs true error.
  std::printf("== 1. corners: %s %dx%d, %s, %d seeds x %d frames\n", scene.c_str(), W, H,
              raw ? "raw gray" : "MJPEG round trip (q92 4:2:0, as synthetic: MJPG)", seeds, frames);
  struct CornerStats {
    int n = 0;
    double sum_e = 0, sum_e2 = 0, sum_m2 = 0, sum_m2_model = 0;
  } cs[2];
  double mean_vec[4][2] = {}, mean_vec2[4][2] = {};
  int n_idx[4] = {};
  double radial_sum = 0, tang_sum = 0;
  int radial_n = 0;
  std::vector<double> sd_claim, e_abs;
  std::map<int, std::pair<double, int>> side_by_id;
  double sd_sum[2] = {}, sd_n[2] = {};
  for (const auto& f : all) {
    for (size_t q = 0; q < f.tags.size(); ++q) {
      const auto& t = f.tags[q];
      double cx = 0, cy = 0, side = 0;
      for (int c = 0; c < 4; ++c) {
        cx += 0.25 * f.truth[q][size_t(c)][0];
        cy += 0.25 * f.truth[q][size_t(c)][1];
        int j = (c + 1) % 4;
        side += 0.25 * std::hypot(t.corners[j][0] - t.corners[c][0], t.corners[j][1] - t.corners[c][1]);
      }
      side_by_id[t.id].first += side;
      side_by_id[t.id].second += 1;
      for (int c = 0; c < 4; ++c) {
        const double ex = t.corners[c][0] - f.truth[q][size_t(c)][0], ey = t.corners[c][1] - f.truth[q][size_t(c)][1];
        const bool fit = (f.fitted[q] >> c) & 1;
        double cv[3];
        sanitize_corner_cov(t.corner_cov[c], cv);
        auto maha = [&](double add) {
          double a = cv[0] + add, b = cv[1], d = cv[2] + add, det = a * d - b * b;
          return (d * ex * ex - 2 * b * ex * ey + a * ey * ey) / det;
        };
        CornerStats& s = cs[fit ? 1 : 0];
        s.n++;
        s.sum_e += std::hypot(ex, ey);
        s.sum_e2 += ex * ex + ey * ey;
        s.sum_m2 += maha(0);
        s.sum_m2_model += maha(0.25 * 0.25);
        mean_vec[c][0] += ex;
        mean_vec[c][1] += ey;
        mean_vec2[c][0] += ex * ex;
        mean_vec2[c][1] += ey * ey;
        n_idx[c]++;
        // radial (outward from the tag centre) and tangential components
        double rx = f.truth[q][size_t(c)][0] - cx, ry = f.truth[q][size_t(c)][1] - cy, rn = std::hypot(rx, ry);
        radial_sum += (ex * rx + ey * ry) / rn;
        tang_sum += (-ex * ry + ey * rx) / rn;
        radial_n++;
        sd_claim.push_back(corner_sd_px(cv));
        e_abs.push_back(std::hypot(ex, ey));
        sd_sum[fit ? 1 : 0] += corner_sd_px(cv);
        sd_n[fit ? 1 : 0] += 1;
      }
    }
  }
  std::printf("tag side (px, mean over sightings):");
  for (auto& [id, v] : side_by_id) std::printf("  id %d: %.1f (%d)", id, v.first / v.second, v.second);
  std::printf("\n");
  const int ntot = cs[0].n + cs[1].n;
  std::printf("%-9s %6s %7s %10s %10s %10s %12s %16s\n", "corners", "n", "frac", "claim sd", "mean|e|", "rms|e|",
              "E[maha^2]", "E[maha^2]+0.25px");
  for (int s = 1; s >= 0; --s)
    std::printf("%-9s %6d %7.3f %10.3f %10.3f %10.3f %12.2f %16.2f\n", s ? "fitted" : "fallback", cs[s].n,
                double(cs[s].n) / ntot, sd_n[s] ? sd_sum[s] / sd_n[s] : NAN, cs[s].sum_e / cs[s].n,
                std::sqrt(cs[s].sum_e2 / cs[s].n), cs[s].sum_m2 / cs[s].n, cs[s].sum_m2_model / cs[s].n);
  std::printf("per corner index: mean error vector (px) vs scatter (sd of each component)\n");
  for (int c = 0; c < 4; ++c) {
    double mx = mean_vec[c][0] / n_idx[c], my = mean_vec[c][1] / n_idx[c];
    std::printf("  corner %d: mean (%+.3f, %+.3f)  sd (%.3f, %.3f)  n %d\n", c, mx, my,
                std::sqrt(mean_vec2[c][0] / n_idx[c] - mx * mx), std::sqrt(mean_vec2[c][1] / n_idx[c] - my * my),
                n_idx[c]);
  }
  std::printf("mean radial error (outward +) %+.3f px, mean tangential %+.3f px over %d corners\n",
              radial_sum / radial_n, tang_sum / radial_n, radial_n);
  std::printf("Spearman rank corr(claimed sd, |true error|) = %.3f (n %zu)\n", spearman(sd_claim, e_abs),
              sd_claim.size());

  // Same, split by tag size, for the tags that make up the 2-tag frames vs the rest.
  double cls_scale[2] = {1, 1};   // per class (fallback, fitted): measured E[maha^2] / 2
  for (int s = 0; s < 2; ++s) cls_scale[s] = (cs[s].sum_m2 / cs[s].n) / 2.0;
  {
    struct S {
      int n = 0, nfit = 0, mixed = 0, tags = 0;
      double e2[2] = {}, sd[2] = {}, m2[2] = {}, cnt[2] = {}, rad = 0, mv[4][2] = {}, mv2[4][2] = {};
      int nidx[4] = {};
      std::vector<double> sdc, ea;
    } sz[2];   // 0: side < 20 px, 1: >= 20 px
    for (const auto& f : all)
      for (size_t q = 0; q < f.tags.size(); ++q) {
        const auto& t = f.tags[q];
        double side = 0, cx = 0, cy = 0;
        for (int c = 0; c < 4; ++c) {
          int j = (c + 1) % 4;
          side += 0.25 * std::hypot(t.corners[j][0] - t.corners[c][0], t.corners[j][1] - t.corners[c][1]);
          cx += 0.25 * f.truth[q][size_t(c)][0];
          cy += 0.25 * f.truth[q][size_t(c)][1];
        }
        S& z = sz[side < 20 ? 0 : 1];
        z.tags++;
        int nf = __builtin_popcount(f.fitted[q] & 15);
        if (nf > 0 && nf < 4) z.mixed++;
        for (int c = 0; c < 4; ++c) {
          const double ex = t.corners[c][0] - f.truth[q][size_t(c)][0], ey = t.corners[c][1] - f.truth[q][size_t(c)][1];
          const int fit = (f.fitted[q] >> c) & 1;
          double cv[3];
          sanitize_corner_cov(t.corner_cov[c], cv);
          const double det = cv[0] * cv[2] - cv[1] * cv[1];
          z.n++;
          z.nfit += fit;
          z.e2[fit] += ex * ex + ey * ey;
          z.sd[fit] += corner_sd_px(cv);
          z.m2[fit] += (cv[2] * ex * ex - 2 * cv[1] * ex * ey + cv[0] * ey * ey) / det;
          z.cnt[fit] += 1;
          double rx = f.truth[q][size_t(c)][0] - cx, ry = f.truth[q][size_t(c)][1] - cy, rn = std::hypot(rx, ry);
          z.rad += (ex * rx + ey * ry) / rn;
          z.mv[c][0] += ex, z.mv[c][1] += ey, z.mv2[c][0] += ex * ex, z.mv2[c][1] += ey * ey, z.nidx[c]++;
          z.sdc.push_back(corner_sd_px(cv));
          z.ea.push_back(std::hypot(ex, ey));
        }
      }
    for (int s = 0; s < 2; ++s) {
      S& z = sz[s];
      if (!z.n) continue;
      std::printf("\n-- tags %s 20 px: %d sightings, %d corners, fitted %.3f, tags with mixed fitted/fallback corners "
                  "%d (%.0f%%), mean radial error %+.3f px, Spearman %.3f\n",
                  s ? ">=" : "<", z.tags, z.n, double(z.nfit) / z.n, z.mixed, 100.0 * z.mixed / z.tags, z.rad / z.n,
                  spearman(z.sdc, z.ea));
      for (int f = 1; f >= 0; --f)
        if (z.cnt[f])
          std::printf("   %-8s n %5.0f  claim sd %.3f  rms|e| %.3f  E[maha^2] %.2f\n", f ? "fitted" : "fallback",
                      z.cnt[f], z.sd[f] / z.cnt[f], std::sqrt(z.e2[f] / z.cnt[f]), z.m2[f] / z.cnt[f]);
      for (int c = 0; c < 4; ++c) {
        double mx = z.mv[c][0] / z.nidx[c], my = z.mv[c][1] / z.nidx[c];
        std::printf("   corner %d: mean (%+.3f, %+.3f) sd (%.3f, %.3f)\n", c, mx, my,
                    std::sqrt(z.mv2[c][0] / z.nidx[c] - mx * mx), std::sqrt(z.mv2[c][1] / z.nidx[c] - my * my));
      }
    }
    std::printf("class rescale that would make E[maha^2] = 2: fitted x%.3f, fallback x%.3f (variance)\n", cls_scale[1],
                cls_scale[0]);
  }

  // ---------------------------------------------------------------------------------------------
  // 2. Solver variants on 2-tag frames.
  struct Variant {
    const char* name;
    bool weighted;
    double model;
    int cov_mode;   // 0 detector, 1 per-tag iso average, 2 global iso
  };
  const Variant vars[] = {{"unweighted (old)", false, 0.25, 0},     {"weighted m=0.25 (committed)", true, 0.25, 0},
                          {"weighted m=0.5", true, 0.5, 0},         {"weighted m=1.0", true, 1.0, 0},
                          {"weighted per-tag iso sigma", true, 0.25, 1}, {"weighted global sigma 0.3, m=0", true, 0.0, 2},
                          {"weighted, cov rescaled per class", true, 0.25, 3},
                          {"weighted, cov rescaled, m=0", true, 0.0, 3}};
  const int NV = int(sizeof vars / sizeof vars[0]);

  auto make_input = [&](const Frame& f, int cov_mode, int noise_mode, std::mt19937& rng) {
    std::vector<TagIn> t = f.tags;
    for (size_t q = 0; q < t.size(); ++q) {
      if (noise_mode == 2)
        for (int c = 0; c < 4; ++c) t[q].corners[c][0] = f.truth[q][size_t(c)][0], t[q].corners[c][1] = f.truth[q][size_t(c)][1];
      if (noise_mode == 1) {   // true corners + N(0, claimed cov)
        std::normal_distribution<double> N(0, 1);
        for (int c = 0; c < 4; ++c) {
          double cv[3];
          sanitize_corner_cov(f.tags[q].corner_cov[c], cv);
          double l00 = std::sqrt(cv[0]), l10 = cv[1] / l00, l11 = std::sqrt(std::max(cv[2] - l10 * l10, 1e-12));
          double z0 = N(rng), z1 = N(rng);
          t[q].corners[c][0] = f.truth[q][size_t(c)][0] + l00 * z0;
          t[q].corners[c][1] = f.truth[q][size_t(c)][1] + l10 * z0 + l11 * z1;
        }
      }
      if (cov_mode == 1) {
        double s2 = 0;
        for (int c = 0; c < 4; ++c) {
          double cv[3];
          sanitize_corner_cov(f.tags[q].corner_cov[c], cv);
          s2 += 0.125 * (cv[0] + cv[2]);
        }
        for (int c = 0; c < 4; ++c) t[q].corner_cov[c][0] = t[q].corner_cov[c][2] = s2, t[q].corner_cov[c][1] = 0;
      } else if (cov_mode == 3) {   // detector covariance scaled per class so E[maha^2] = 2
        for (int c = 0; c < 4; ++c) {
          double cv[3];
          sanitize_corner_cov(f.tags[q].corner_cov[c], cv);
          const double k = cls_scale[(f.fitted[q] >> c) & 1];
          for (int e = 0; e < 3; ++e) t[q].corner_cov[c][e] = cv[e] * k;
        }
      } else if (cov_mode == 2) {
        for (int c = 0; c < 4; ++c) t[q].corner_cov[c][0] = t[q].corner_cov[c][2] = 0.09, t[q].corner_cov[c][1] = 0;
      }
    }
    return t;
  };

  const char* mode_name[3] = {"detected corners (identical detections for every variant)",
                              "TRUE corners + Gaussian noise from the claimed covariances (same frames, seeded)",
                              "exact TRUE corners (no noise): solver / geometry sanity"};
  for (int noise_mode = 0; noise_mode < 3; ++noise_mode) {
    std::printf("\n== 2.%d pose error on 2-tag frames, %s\n", noise_mode + 1, mode_name[noise_mode]);
    std::printf("%-32s %5s %9s %9s %9s %9s %9s %12s %8s\n", "variant", "n", "rms x", "rms y", "mean x", "mean y",
                "worst", "worst frame", "err/sd");
    for (int v = 0; v < NV; ++v) {
      PoseOptions po;
      po.weighted = vars[v].weighted;
      po.model_sigma_px = vars[v].model;
      PoseSolver ps;
      ps.configure(&cam, &L, r2c, po);
      Acc acc;
      double z_max = 0;
      std::mt19937 rng(12345);
      for (const auto& f : all) {
        if (f.tags.size() != 2) continue;
        auto in = make_input(f, vars[v].cov_mode, noise_mode, rng);
        TagOut out[kMaxTags];
        RobotPoseOut r;
        ps.solve(in.data(), int(in.size()), std::nullopt, out, r);
        if (!r.valid || r.tags_used != 2) {
          acc.n_fail++;
          continue;
        }
        double ex = r.field_robot.t.x - f.robot_true.t.x, ey = r.field_robot.t.y - f.robot_true.t.y;
        acc.add(ex, ey, f.k + 1000 * f.seed);
        z_max = std::max(z_max, std::hypot(ex, ey) / std::hypot(r.std_x, r.std_y));
      }
      std::printf("%-32s %5zu %9.3f %9.3f %+9.3f %+9.3f %9.3f %7d/s%d %8.2f%s\n", vars[v].name, acc.ex.size(),
                  Acc::rms(acc.ex), Acc::rms(acc.ey), Acc::mean(acc.ex), Acc::mean(acc.ey), acc.worst,
                  acc.worst_k % 1000, acc.worst_k / 1000, z_max, acc.n_fail ? " (some invalid)" : "");
    }
  }

  // ---------------------------------------------------------------------------------------------
  // 3. Optimiser check on detected corners: weighted cost (committed metric, m = 0.25) of the
  //    weighted result vs the unweighted result; and unit cost of both.
  std::printf("\n== 3. optimiser check (2-tag frames, detected corners)\n");
  {
    PoseOptions pw, pu;
    pu.weighted = false;
    PoseSolver sw, su;
    sw.configure(&cam, &L, r2c, pw);
    su.configure(&cam, &L, r2c, pu);
    int n = 0, unw_better_w = 0, w_better_u = 0;
    double worst_ratio = 1, dist_max = 0;
    std::vector<std::tuple<double, int, int, double, double, double, double>> rows;
    for (const auto& f : all) {
      if (f.tags.size() != 2) continue;
      TagOut out[kMaxTags];
      RobotPoseOut rw, ru;
      sw.solve(f.tags.data(), 2, std::nullopt, out, rw);
      su.solve(f.tags.data(), 2, std::nullopt, out, ru);
      if (!rw.valid || !ru.valid) continue;
      ++n;
      const double cw_w = wcost(cam, L, tag_size, f.tags, rw.field_camera, 0.25, false);
      const double cw_u = wcost(cam, L, tag_size, f.tags, ru.field_camera, 0.25, false);
      const double cu_w = wcost(cam, L, tag_size, f.tags, rw.field_camera, 0, true);
      const double cu_u = wcost(cam, L, tag_size, f.tags, ru.field_camera, 0, true);
      if (cw_u < cw_w * (1 - 1e-9)) ++unw_better_w, worst_ratio = std::min(worst_ratio, cw_u / cw_w);
      if (cu_w < cu_u * (1 - 1e-9)) ++w_better_u;
      const double dist = (rw.field_robot.t - ru.field_robot.t).norm();
      dist_max = std::max(dist_max, dist);
      const double err_w = std::hypot(rw.field_robot.t.x - f.robot_true.t.x, rw.field_robot.t.y - f.robot_true.t.y);
      rows.emplace_back(err_w, f.k, f.seed, cw_w, cw_u, cu_w, cu_u);
    }
    std::printf("frames %d; unweighted solution has LOWER weighted cost than the weighted result on %d "
                "(worst ratio %.6f); weighted solution has lower UNIT cost than the unweighted result on %d; "
                "max |p_w - p_u| %.3f m\n",
                n, unw_better_w, worst_ratio, w_better_u, dist_max);
    // Per-corner detail of the worst frames: fitted bit, claimed sd, true error, relative weight.
    for (const auto& f : all) {
      if (f.tags.size() != 2 || !(f.k == 71 || f.k == 76 || f.k == 73) || f.seed != 1) continue;
      std::printf("frame %d/s%d:", f.k, f.seed);
      for (size_t q = 0; q < 2; ++q) {
        std::printf("  tag %d [", f.tags[q].id);
        for (int c = 0; c < 4; ++c) {
          double cv[3];
          sanitize_corner_cov(f.tags[q].corner_cov[c], cv);
          const double sd = corner_sd_px(cv);
          const double e = std::hypot(f.tags[q].corners[c][0] - f.truth[q][size_t(c)][0],
                                      f.tags[q].corners[c][1] - f.truth[q][size_t(c)][1]);
          std::printf(" %s sd %.2f e %.2f w %.1f;", ((f.fitted[q] >> c) & 1) ? "FIT" : "fb", sd, e,
                      (0.557 * 0.557 + 0.0625) / (sd * sd + 0.0625));
        }
        std::printf(" ]");
      }
      std::printf("\n");
    }
    std::sort(rows.rbegin(), rows.rend());
    std::printf("worst weighted-error frames: err_w | frame | Cw(weighted sol) Cw(unweighted sol) | Cu(w) Cu(u)\n");
    for (size_t i = 0; i < std::min<size_t>(6, rows.size()); ++i) {
      auto [e, k, s, a, b, c, d] = rows[i];
      std::printf("  %.3f m | %3d/s%d | %.4g %.4g | %.4g %.4g\n", e, k, s, a, b, c, d);
    }
  }
  return 0;
}
