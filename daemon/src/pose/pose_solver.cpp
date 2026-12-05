#include "pose/pose_solver.h"

#include <algorithm>
#include <cmath>

#include "pose/ippe.h"

namespace orion {

Pose3 pose_from_transform_cfg(double x, double y, double z, double roll_deg, double pitch_deg, double yaw_deg) {
  return {rot_rpy(deg2rad(roll_deg), deg2rad(pitch_deg), deg2rad(yaw_deg)), {x, y, z}};
}

void PoseSolver::configure(const CameraModel* model, const FieldLayout* layout, const Pose3& robot_to_camera,
                           const PoseOptions& opt) {
  model_ = model;
  layout_ = layout;
  robot_to_camera_ = robot_to_camera;
  opt_ = opt;
}

namespace {

// Solve 6x6 SPD system A x = b (in place Cholesky). Returns false if not positive definite.
bool solve6(double A[6][6], const double b[6], double x[6]) {
  double L[6][6] = {};
  for (int i = 0; i < 6; ++i) {
    for (int j = 0; j <= i; ++j) {
      double s = A[i][j];
      for (int k = 0; k < j; ++k) s -= L[i][k] * L[j][k];
      if (i == j) {
        if (!(s > 0)) return false;
        L[i][i] = std::sqrt(s);
      } else {
        L[i][j] = s / L[j][j];
      }
    }
  }
  double y[6];
  for (int i = 0; i < 6; ++i) {
    double s = b[i];
    for (int k = 0; k < i; ++k) s -= L[i][k] * y[k];
    y[i] = s / L[i][i];
  }
  for (int i = 5; i >= 0; --i) {
    double s = y[i];
    for (int k = i + 1; k < 6; ++k) s -= L[k][i] * x[k];
    x[i] = s / L[i][i];
  }
  return true;
}

bool solve3(const double A[3][3], const double b[3], double x[3]) {
  Mat3 M;
  for (int i = 0; i < 3; ++i)
    for (int j = 0; j < 3; ++j) M.m[i][j] = A[i][j];
  double d = M.det();
  if (std::fabs(d) < 1e-12) return false;
  for (int c = 0; c < 3; ++c) {
    Mat3 Mc = M;
    for (int r = 0; r < 3; ++r) Mc.m[r][c] = b[r];
    x[c] = Mc.det() / d;
  }
  return true;
}

double sq(double v) { return v * v; }

bool finite_pose(const Pose3& p) {
  for (int i = 0; i < 3; ++i)
    for (int j = 0; j < 3; ++j)
      if (!std::isfinite(p.R.m[i][j])) return false;
  return std::isfinite(p.t.x) && std::isfinite(p.t.y) && std::isfinite(p.t.z);
}

// Inverse of a 6x6 SPD matrix through Cholesky (6 solves). false if not positive definite.
bool inverse6(const double H[6][6], double Hi[6][6]) {
  for (int c = 0; c < 6; ++c) {
    double A[6][6], e[6] = {}, x[6];
    for (int a = 0; a < 6; ++a)
      for (int b = 0; b < 6; ++b) A[a][b] = H[a][b];
    e[c] = 1;
    if (!solve6(A, e, x)) return false;
    for (int r = 0; r < 6; ++r) Hi[r][c] = x[r];
  }
  return true;
}

// Inverse of a symmetric 3x3 matrix; false if (nearly) singular or not finite.
bool inverse3(const double A[3][3], double Ai[3][3]) {
  Mat3 M;
  for (int i = 0; i < 3; ++i)
    for (int j = 0; j < 3; ++j) M.m[i][j] = A[i][j];
  const double d = M.det();
  double scale = 0;
  for (int i = 0; i < 3; ++i) scale = std::max(scale, std::fabs(A[i][i]));
  if (!std::isfinite(d) || !(std::fabs(d) > 1e-15 * scale * scale * scale) || scale == 0) return false;
  const auto& m = M.m;
  Ai[0][0] = (m[1][1] * m[2][2] - m[1][2] * m[2][1]) / d;
  Ai[0][1] = (m[0][2] * m[2][1] - m[0][1] * m[2][2]) / d;
  Ai[0][2] = (m[0][1] * m[1][2] - m[0][2] * m[1][1]) / d;
  Ai[1][0] = (m[1][2] * m[2][0] - m[1][0] * m[2][2]) / d;
  Ai[1][1] = (m[0][0] * m[2][2] - m[0][2] * m[2][0]) / d;
  Ai[1][2] = (m[0][2] * m[1][0] - m[0][0] * m[1][2]) / d;
  Ai[2][0] = (m[1][0] * m[2][1] - m[1][1] * m[2][0]) / d;
  Ai[2][1] = (m[0][1] * m[2][0] - m[0][0] * m[2][1]) / d;
  Ai[2][2] = (m[0][0] * m[1][1] - m[0][1] * m[1][0]) / d;
  return true;
}

// Weighted squared residual r^T W r with W = {a, b, c}.
inline double wsq(const double W[3], double rx, double ry) { return W[0] * rx * rx + 2 * W[1] * rx * ry + W[2] * ry * ry; }

// Accumulate J^T W J and J^T W r for one 2-row residual with Jacobian rows ju, jv (N params).
template <int N>
inline void accumulate(const double W[3], const double* ju, const double* jv, double rx, double ry, double JtJ[N][N],
                       double Jtr[N]) {
  for (int a = 0; a < N; ++a) {
    const double wa_u = W[0] * ju[a] + W[1] * jv[a];   // (W J)^T row a, u component
    const double wa_v = W[1] * ju[a] + W[2] * jv[a];
    Jtr[a] += wa_u * rx + wa_v * ry;
    for (int b = 0; b < N; ++b) JtJ[a][b] += wa_u * ju[b] + wa_v * jv[b];
  }
}

// Residual and 2x6 Jacobian (left so3 increment, translation) of point `o` through P.
inline bool point_jac(const Pose3& P, const Vec3& o, const double img[2], double& rx, double& ry, double ju[6],
                      double jv[6]) {
  Vec3 pr = P.R * o;
  Vec3 c = pr + P.t;
  if (!(c.z > 1e-9)) return false;
  double iz = 1.0 / c.z, iz2 = iz * iz;
  rx = c.x * iz - img[0];
  ry = c.y * iz - img[1];
  double du[3] = {iz, 0, -c.x * iz2}, dv[3] = {0, iz, -c.y * iz2};
  double Jw[3][3] = {{0, pr.z, -pr.y}, {-pr.z, 0, pr.x}, {pr.y, -pr.x, 0}};
  for (int k = 0; k < 3; ++k) {
    ju[k] = du[0] * Jw[0][k] + du[1] * Jw[1][k] + du[2] * Jw[2][k];
    jv[k] = dv[0] * Jw[0][k] + dv[1] * Jw[1][k] + dv[2] * Jw[2][k];
    ju[3 + k] = du[k];
    jv[3 + k] = dv[k];
  }
  return true;
}

// J^T W J (6x6) and chi^2 = sum r^T W r at P. false if a point is behind the camera.
bool information6(const Pose3& P, const Vec3* obj, const double (*img)[2], const double (*W)[3], int n,
                  double H[6][6], double& chi2) {
  double g[6] = {};
  for (int a = 0; a < 6; ++a)
    for (int b = 0; b < 6; ++b) H[a][b] = 0;
  chi2 = 0;
  for (int i = 0; i < n; ++i) {
    double rx, ry, ju[6], jv[6];
    if (!point_jac(P, obj[i], img[i], rx, ry, ju, jv)) return false;
    accumulate<6>(W[i], ju, jv, rx, ry, H, g);
    chi2 += wsq(W[i], rx, ry);
  }
  return std::isfinite(chi2);
}

// Pose perturbed by a tangent vector (left so3 increment, translation).
Pose3 perturb(const Pose3& P, const double d[6]) {
  return {rot_from_rvec({d[0], d[1], d[2]}) * P.R, P.t + Vec3{d[3], d[4], d[5]}};
}

}  // namespace

bool sanitize_corner_cov(const double in[3], double out[3]) {
  const double fb = kFallbackCornerSigmaPx * kFallbackCornerSigmaPx;
  const double xx = in[0], xy = in[1], yy = in[2];
  if (std::isfinite(xx) && std::isfinite(xy) && std::isfinite(yy) && xx > 0 && yy > 0 && xx * yy - xy * xy > 1e-9 * xx * yy) {
    // Limit the variances (keep the correlation): no corner may claim better than 1e-3 px or be
    // worse than 100 px (beyond that it is just unknown).
    const double sx = std::clamp(xx, 1e-6, 1e4), sy = std::clamp(yy, 1e-6, 1e4);
    const double rho = xy / std::sqrt(xx * yy);
    out[0] = sx;
    out[1] = rho * std::sqrt(sx * sy);
    out[2] = sy;
    return true;
  }
  out[0] = fb;
  out[1] = 0;
  out[2] = fb;
  return false;
}

double corner_sd_px(const double c[3]) {
  const double tr = 0.5 * (c[0] + c[2]);
  const double d = std::sqrt(std::max(0.0, 0.25 * (c[0] - c[2]) * (c[0] - c[2]) + c[1] * c[1]));
  return std::sqrt(std::max(0.0, tr + d));
}

void PoseSolver::corner_information(const double px[2], const double xn[2], const double cov_px[3],
                                    double W[3]) const {
  if (!opt_.weighted) {
    // pose.weightedSolve off: unit weights, i.e. exactly the pre-0.3 unweighted LM.
    W[0] = W[2] = 1.0;
    W[1] = 0.0;
    return;
  }
  const double m2 = opt_.model_sigma_px * opt_.model_sigma_px;
  double c[3];
  sanitize_corner_cov(cov_px, c);
  c[0] += m2;
  c[2] += m2;
  // Pixel information S^-1.
  const double det = c[0] * c[2] - c[1] * c[1];
  const double si[3] = {c[2] / det, -c[1] / det, c[0] / det};
  // Jacobian of the distortion (normalized -> pixel) at the undistorted point. Information in
  // normalized units: W = Jd^T S^-1 Jd (Jd^-1 is the Jacobian of the undistortion, so this is the
  // inverse of the propagated covariance).
  double Jd[2][2];
  if (std::isfinite(xn[0]) && std::isfinite(xn[1]) && std::isfinite(px[0]) && std::isfinite(px[1])) {
    model_->distort_jacobian(xn[0], xn[1], Jd);
  } else {
    Jd[0][0] = model_->fx;
    Jd[1][1] = model_->fy;
    Jd[0][1] = Jd[1][0] = 0;
  }
  // W = Jd^T Si Jd
  const double a = si[0], b = si[1], d = si[2];
  const double t00 = a * Jd[0][0] + b * Jd[1][0], t01 = a * Jd[0][1] + b * Jd[1][1];
  const double t10 = b * Jd[0][0] + d * Jd[1][0], t11 = b * Jd[0][1] + d * Jd[1][1];
  W[0] = Jd[0][0] * t00 + Jd[1][0] * t10;
  W[1] = Jd[0][0] * t01 + Jd[1][0] * t11;
  W[2] = Jd[0][1] * t01 + Jd[1][1] * t11;
  if (!(std::isfinite(W[0]) && std::isfinite(W[1]) && std::isfinite(W[2])) || !(W[0] > 0) || !(W[2] > 0) ||
      !(W[0] * W[2] - W[1] * W[1] > 0)) {
    // Degenerate distortion Jacobian (far outside the calibrated area): plain isotropic weight.
    const double f = model_->focal();
    W[0] = W[2] = f * f / (kFallbackCornerSigmaPx * kFallbackCornerSigmaPx + m2);
    W[1] = 0;
  }
}

void PoseSolver::planar_robot(const Pose3& cam_T_field, double out[3]) const {
  const Pose3 field_cam = cv_camera_pose_to_wpi(cam_T_field.inverse());
  const Pose3 robot = field_cam * robot_to_camera_.inverse();
  double r, p, y;
  rpy_from_rot(robot.R, r, p, y);
  out[0] = robot.t.x;
  out[1] = robot.t.y;
  out[2] = y;
}

bool PoseSolver::planar_covariance(const Pose3& P, const Pose3& X, const Vec3* obj, const double (*img)[2],
                                   const double (*W)[3], int n, double cov[3][3]) const {
  double H[6][6], chi2;
  if (!information6(P, obj, img, W, n, H, chi2)) return false;
  double C[6][6];
  if (!inverse6(H, C)) return false;
  const int dof = 2 * n - 6;
  const double s = dof > 0 ? std::max(1.0, chi2 / dof) : 1.0;
  // G = d(planar robot pose)/d(tangent), central differences of the full map.
  double G[3][6];
  for (int k = 0; k < 6; ++k) {
    const double h = 1e-6;
    double dp[6] = {}, dm[6] = {};
    dp[k] = h;
    dm[k] = -h;
    double a[3], b[3];
    planar_robot(perturb(P, dp) * X, a);
    planar_robot(perturb(P, dm) * X, b);
    G[0][k] = (a[0] - b[0]) / (2 * h);
    G[1][k] = (a[1] - b[1]) / (2 * h);
    G[2][k] = wrap_angle(a[2] - b[2]) / (2 * h);
  }
  for (int i = 0; i < 3; ++i)
    for (int j = 0; j < 3; ++j) {
      double v = 0;
      for (int a = 0; a < 6; ++a)
        for (int b = 0; b < 6; ++b) v += G[i][a] * C[a][b] * G[j][b];
      cov[i][j] = v * s;
      if (!std::isfinite(cov[i][j])) return false;
    }
  return cov[0][0] > 0 && cov[1][1] > 0 && cov[2][2] > 0;
}

// Weighted Levenberg-Marquardt on the reprojection error (normalized image units, per-point 2x2
// information W), parameters = local rotation increment (so3) + translation. Analytic Jacobian
// of the pinhole projection. With W = w*I for every point this is exactly the unweighted LM.
bool PoseSolver::lm_refine(Pose3& P, const Vec3* obj, const double (*img)[2], const double (*W)[3], int n, int iters) {
  double lambda = 1e-3;
  auto cost = [&](const Pose3& Q) {
    double s = 0;
    for (int i = 0; i < n; ++i) {
      Vec3 c = Q * obj[i];
      if (c.z <= 1e-6) return 1e30;
      s += wsq(W[i], c.x / c.z - img[i][0], c.y / c.z - img[i][1]);
    }
    return s;
  };
  double cur = cost(P);
  if (!(cur < 1e29)) return false;
  for (int it = 0; it < iters; ++it) {
    double JtJ[6][6] = {}, Jtr[6] = {};
    for (int i = 0; i < n; ++i) {
      double rx, ry, ju[6], jv[6];
      if (!point_jac(P, obj[i], img[i], rx, ry, ju, jv)) return false;
      accumulate<6>(W[i], ju, jv, rx, ry, JtJ, Jtr);
    }
    bool improved = false;
    for (int tries = 0; tries < 8; ++tries) {
      double A[6][6];
      for (int a = 0; a < 6; ++a)
        for (int b = 0; b < 6; ++b) A[a][b] = JtJ[a][b] + (a == b ? lambda * (JtJ[a][a] + 1e-12) : 0);
      double neg[6], dx[6];
      for (int a = 0; a < 6; ++a) neg[a] = -Jtr[a];
      if (!solve6(A, neg, dx)) {
        lambda *= 10;
        continue;
      }
      Pose3 Q;
      Q.R = orthonormalize(rot_from_rvec({dx[0], dx[1], dx[2]}) * P.R);
      Q.t = P.t + Vec3{dx[3], dx[4], dx[5]};
      double c2 = cost(Q);
      if (c2 < cur) {
        double rel = (cur - c2) / std::max(cur, 1e-30);
        P = Q;
        cur = c2;
        lambda = std::max(lambda * 0.2, 1e-9);
        improved = true;
        if (rel < 1e-10) return true;
        break;
      }
      lambda *= 10;
    }
    if (!improved) break;
  }
  return true;
}

void PoseSolver::solve(const TagIn* tags, int n_in, std::optional<double> heading_yaw, TagOut* out,
                       RobotPoseOut& robot, double heading_rate) {
  robot = RobotPoseOut{};
  const int n = std::min(n_in, kMaxTags);
  if (!model_) {
    robot.reason = "no camera model";
    return;
  }
  const double f = model_->focal();
  const double h = opt_.tag_size_m / 2.0;
  const bool weighted = opt_.weighted;   // false: the pre-0.3 solver, bit for bit
  const Vec3 corner_cv[4] = {{-h, h, 0}, {h, h, 0}, {h, -h, 0}, {-h, -h, 0}};
  const Pose3 tagcv_T_tagwpi{kCvToWpiTag.transposed(), {0, 0, 0}};
  const double img_area = double(std::max(1, model_->width)) * double(std::max(1, model_->height));

  // 1. Per-tag: undistort, corner information, IPPE both solutions, weighted LM on both.
  for (int k = 0; k < n; ++k) {
    TagOut& o = out[k];
    o = TagOut{};
    const auto& c = tags[k].corners;
    double area = 0;
    for (int i = 0; i < 4; ++i) {
      int j = (i + 1) % 4;
      area += c[i][0] * c[j][1] - c[j][0] * c[i][1];
    }
    o.area_px = std::fabs(area) * 0.5;
    bool finite = true;
    for (int i = 0; i < 4; ++i) {
      if (!std::isfinite(c[i][0]) || !std::isfinite(c[i][1])) finite = false;
      model_->undistort_normalized(c[i][0], c[i][1], norm_[size_t(k)][i][0], norm_[size_t(k)][i][1]);
    }
    if (!finite || o.area_px < 4.0) continue;
    for (int i = 0; i < 4; ++i)
      corner_information(c[i], norm_[size_t(k)][i], tags[k].corner_cov[i], winfo_[size_t(k)][i]);
    Pose3 best, alt;
    double eb, ea;
    if (!ippe_square(norm_[size_t(k)], opt_.tag_size_m, best, eb, alt, ea)) continue;
    lm_refine(best, corner_cv, norm_[size_t(k)], winfo_[size_t(k)], 4, 10);
    lm_refine(alt, corner_cv, norm_[size_t(k)], winfo_[size_t(k)], 4, 10);
    // Best / alt and the ambiguity ratio stay defined on the unweighted RMS (pixels).
    eb = reproj_rms(best, corner_cv, norm_[size_t(k)], 4);
    ea = reproj_rms(alt, corner_cv, norm_[size_t(k)], 4);
    if (ea < eb) {
      std::swap(best, alt);
      std::swap(ea, eb);
    }
    if (!finite_pose(best) || best.t.z <= 0) continue;
    o.solved = true;
    o.err_best_px = eb * f;
    o.err_alt_px = (finite_pose(alt) && alt.t.z > 0) ? ea * f : 1e6;
    o.ambiguity = std::clamp(o.err_best_px / std::max(o.err_alt_px, 1e-9), 0.0, 1.0);
    o.distance_m = best.t.norm();
    o.best = cv_cam_tag_to_wpi(best);
    o.alt = finite_pose(alt) ? cv_cam_tag_to_wpi(alt) : o.best;
    if (layout_) o.in_layout = layout_->find(tags[k].id) != nullptr;
  }

  if (!layout_) {
    robot.reason = "no field layout";
    return;
  }

  // 2. Select tags for the robot pose.
  int used_idx[kMaxTags];
  int nu = 0;
  double dist_sum = 0, area_sum = 0;
  for (int k = 0; k < n; ++k) {
    TagOut& o = out[k];
    if (!o.solved || !o.in_layout) continue;
    if (o.distance_m > opt_.max_tag_distance_m) continue;
    used_idx[nu++] = k;
    dist_sum += o.distance_m;
    area_sum += o.area_px;
  }
  if (nu == 0) {
    robot.reason = "no usable tags in layout";
    return;
  }
  // Build correspondences: field points <-> normalized image points (+ information).
  int np = 0;
  for (int u = 0; u < nu; ++u) {
    int k = used_idx[u];
    const FieldTag* ft = layout_->find(tags[k].id);
    for (int i = 0; i < 4; ++i) {
      Vec3 wpi_corner = kCvToWpiTag * corner_cv[i];
      obj_[size_t(np)] = ft->pose * wpi_corner;
      img_[size_t(np)][0] = norm_[size_t(k)][i][0];
      img_[size_t(np)][1] = norm_[size_t(k)][i][1];
      for (int q = 0; q < 3; ++q) w_[size_t(np)][q] = winfo_[size_t(k)][i][q];
      ++np;
    }
  }
  // TagOut stores WPILib cam->tag; back to OpenCV: P_cv = C^T P_wpi T.
  auto cv_cam_tag = [&](int k, bool use_alt) {
    const Pose3& w = use_alt ? out[k].alt : out[k].best;
    return Pose3{kCvToWpiCam.transposed() * w.R * kCvToWpiTag, kCvToWpiCam.transposed() * w.t};
  };
  auto tag_T_field = [&](int k) { return tagcv_T_tagwpi * layout_->find(tags[k].id)->pose.inverse(); };
  // (left-associated exactly as before 0.3, so weightedSolve off is bit-identical)
  auto cam_T_field_from_tag = [&](int k, bool use_alt) {
    return cv_cam_tag(k, use_alt) * tagcv_T_tagwpi * layout_->find(tags[k].id)->pose.inverse();
  };
  auto wcost = [&](const Pose3& P) {
    double s = 0;
    for (int i = 0; i < np; ++i) {
      Vec3 c = P * obj_[size_t(i)];
      if (!(c.z > 1e-9)) return 1e300;
      s += wsq(w_[size_t(i)], c.x / c.z - img_[size_t(i)][0], c.y / c.z - img_[size_t(i)][1]);
    }
    return std::isfinite(s) ? s : 1e300;
  };

  Pose3 cam_T_field;
  double err = 0;
  bool cov_ok = false;
  double cov[3][3] = {};
  bool multi = nu >= 2 && opt_.multi_tag;
  bool use_heading = heading_yaw.has_value() && std::isfinite(*heading_yaw) &&
                     (opt_.heading == PoseOptions::Heading::Always ||
                      (opt_.heading == PoseOptions::Heading::Auto && !multi));
  if (use_heading && opt_.heading_gate_rad > 0) {
    // Consistency gate: the tags must agree with the heading. Each tag alone gives two candidate
    // robot yaws (IPPE best / alt); a right heading is near one of them for at least one tag.
    // This catches gross errors (unseeded or flipped heading) only: a few degrees pass.
    bool agrees = false;
    for (int u = 0; u < nu && !agrees; ++u) {
      const int k = used_idx[u];
      for (int s = 0; s < 2 && !agrees; ++s) {
        const Pose3 cand = cam_T_field_from_tag(k, s == 1);
        if (!finite_pose(cand)) continue;
        double pr[3];
        planar_robot(cand, pr);
        agrees = std::isfinite(pr[2]) && std::fabs(wrap_angle(pr[2] - *heading_yaw)) <= opt_.heading_gate_rad;
      }
    }
    if (!agrees) {
      use_heading = false;
      robot.heading_rejected = true;
    }
  }
  if (use_heading) {
    // Heading-constrained: robot roll = pitch = 0, yaw from the gyro => camera rotation known.
    // Camera centre from all corner rays by linear least squares (initial value), then a
    // weighted Gauss-Newton refinement of the centre on the reprojection error.
    const Mat3 R_field_cvcam = rot_z(*heading_yaw) * robot_to_camera_.R * kCvToWpiCam;
    double A[3][3] = {}, b[3] = {};
    for (int i = 0; i < np; ++i) {
      Vec3 d = (R_field_cvcam * Vec3{img_[size_t(i)][0], img_[size_t(i)][1], 1.0}).normalized();
      double M[3][3];
      const double dv[3] = {d.x, d.y, d.z};
      for (int r = 0; r < 3; ++r)
        for (int c = 0; c < 3; ++c) M[r][c] = (r == c ? 1.0 : 0.0) - dv[r] * dv[c];
      const double P[3] = {obj_[size_t(i)].x, obj_[size_t(i)].y, obj_[size_t(i)].z};
      for (int r = 0; r < 3; ++r)
        for (int c = 0; c < 3; ++c) {
          A[r][c] += M[r][c];
          b[r] += M[r][c] * P[c];
        }
    }
    double C[3];
    if (!solve3(A, b, C)) {
      robot.reason = "heading-constrained solve degenerate";
      return;
    }
    const Mat3 Rt = R_field_cvcam.transposed();
    // Normal equations of the weighted reprojection error in C (camera centre, field frame) for
    // a given camera rotation.
    auto normal3 = [&](const Mat3& Rt_, const double Cc[3], double H3[3][3], double g3[3], double& chi2) {
      for (int a = 0; a < 3; ++a) {
        g3[a] = 0;
        for (int bb = 0; bb < 3; ++bb) H3[a][bb] = 0;
      }
      chi2 = 0;
      const Vec3 Cv{Cc[0], Cc[1], Cc[2]};
      for (int i = 0; i < np; ++i) {
        const Vec3 c = Rt_ * (obj_[size_t(i)] - Cv);
        if (!(c.z > 1e-9)) return false;
        const double iz = 1.0 / c.z, iz2 = iz * iz;
        const double rx = c.x * iz - img_[size_t(i)][0], ry = c.y * iz - img_[size_t(i)][1];
        const double du[3] = {iz, 0, -c.x * iz2}, dv[3] = {0, iz, -c.y * iz2};
        double ju[3], jv[3];
        for (int k = 0; k < 3; ++k) {   // dc/dC = -Rt
          ju[k] = -(du[0] * Rt_.m[0][k] + du[1] * Rt_.m[1][k] + du[2] * Rt_.m[2][k]);
          jv[k] = -(dv[0] * Rt_.m[0][k] + dv[1] * Rt_.m[1][k] + dv[2] * Rt_.m[2][k]);
        }
        accumulate<3>(w_[size_t(i)], ju, jv, rx, ry, H3, g3);
        chi2 += wsq(w_[size_t(i)], rx, ry);
      }
      return std::isfinite(chi2);
    };
    double H3[3][3], g3[3], chi2 = 0;
    bool have_h = false;
    for (int it = 0; weighted && it < 6; ++it) {
      if (!normal3(Rt, C, H3, g3, chi2)) break;
      double ng[3] = {-g3[0], -g3[1], -g3[2]}, dC[3];
      if (!solve3(H3, ng, dC)) break;
      double Cn[3] = {C[0] + dC[0], C[1] + dC[1], C[2] + dC[2]}, H3n[3][3], g3n[3], chi2n;
      if (!normal3(Rt, Cn, H3n, g3n, chi2n) || !(chi2n <= chi2)) break;
      for (int q = 0; q < 3; ++q) C[q] = Cn[q];
      if (chi2 - chi2n <= 1e-12 * std::max(chi2, 1e-300)) break;
    }
    have_h = weighted && normal3(Rt, C, H3, g3, chi2);
    Pose3 field_T_cvcam{R_field_cvcam, {C[0], C[1], C[2]}};
    cam_T_field = field_T_cvcam.inverse();
    err = reproj_rms(cam_T_field, obj_.data(), img_.data(), np);
    robot.heading_constrained = true;
    robot.multi_tag = nu >= 2;
    // Covariance of the robot xy: (J^T W J)^-1 (chi^2-inflated) plus the gyro heading error
    // pushed through (re-solved centre and the lever arm of the camera mount).
    double Hi[3][3];
    if (have_h && inverse3(H3, Hi)) {
      const int dof = 2 * np - 3;
      const double sc = dof > 0 ? std::max(1.0, chi2 / dof) : 1.0;
      const double dpsi = 1e-5;
      const Mat3 Rt_p = (rot_z(*heading_yaw + dpsi) * robot_to_camera_.R * kCvToWpiCam).transposed();
      double Hp[3][3], gp[3], chip;
      if (normal3(Rt_p, C, Hp, gp, chip)) {
        double dCdpsi[3];
        for (int r = 0; r < 3; ++r) dCdpsi[r] = -(Hi[r][0] * gp[0] + Hi[r][1] * gp[1] + Hi[r][2] * gp[2]) / dpsi;
        // robot t = C - Rz(psi) r2c.t (WPILib camera and OpenCV camera share the centre).
        const double sp = std::sin(*heading_yaw), cp = std::cos(*heading_yaw);
        const Vec3& m = robot_to_camera_.t;
        const double gx = dCdpsi[0] - (-sp * m.x - cp * m.y);
        const double gy = dCdpsi[1] - (cp * m.x - sp * m.y);
        // Gyro error plus the stamp-timing error while turning.
        const double rate = std::isfinite(heading_rate) ? heading_rate : 0.0;
        const double sh2 = opt_.heading_sigma_rad * opt_.heading_sigma_rad +
                           sq(rate * std::max(0.0, opt_.heading_time_sigma_s));
        cov[0][0] = Hi[0][0] * sc + gx * gx * sh2;
        cov[0][1] = cov[1][0] = Hi[0][1] * sc + gx * gy * sh2;
        cov[1][1] = Hi[1][1] * sc + gy * gy * sh2;
        cov[2][2] = 1e6;
        cov_ok = std::isfinite(cov[0][0]) && std::isfinite(cov[0][1]) && std::isfinite(cov[1][1]) && cov[0][0] > 0 &&
                 cov[1][1] > 0 && cov[0][0] * cov[1][1] > cov[0][1] * cov[0][1];
      }
    }
  } else if (multi) {
    // Candidate initial poses from each tag's IPPE solutions; keep the best (weighted cost) after
    // the weighted LM.
    double best_cost = 1e300;
    for (int u = 0; u < nu; ++u) {
      int k = used_idx[u];
      for (int s = 0; s < 2; ++s) {
        if (s == 1 && out[k].ambiguity < 0.05) continue;   // alt clearly wrong, skip
        Pose3 cand = cam_T_field_from_tag(k, s == 1);
        if (!finite_pose(cand)) continue;
        double e0 = reproj_rms(cand, obj_.data(), img_.data(), np);
        if (e0 > 1.0) continue;   // wildly wrong (normalized units)
        lm_refine(cand, obj_.data(), img_.data(), w_.data(), np, 30);
        double c = weighted ? wcost(cand) : reproj_rms(cand, obj_.data(), img_.data(), np);
        if (c < best_cost) {
          best_cost = c;
          cam_T_field = cand;
        }
      }
    }
    if (best_cost >= 1e299) {
      robot.reason = "multi-tag solve failed";
      return;
    }
    err = reproj_rms(cam_T_field, obj_.data(), img_.data(), np);
    robot.multi_tag = true;
    cov_ok = weighted && planar_covariance(cam_T_field, Pose3{}, obj_.data(), img_.data(), w_.data(), np, cov);
  } else {
    // Single tag: best IPPE solution (ambiguity flagged).
    int k = used_idx[0];
    if (nu > 1) {   // multi-tag disabled: use the largest tag
      for (int u = 1; u < nu; ++u)
        if (out[used_idx[u]].area_px > out[k].area_px) k = used_idx[u];
    }
    cam_T_field = cam_T_field_from_tag(k, false);
    err = out[k].err_best_px / f;
    robot.ambiguity = out[k].ambiguity;
    Pose3 alt_cam_T_field = cam_T_field_from_tag(k, true);
    Pose3 alt_field_cam = cv_camera_pose_to_wpi(alt_cam_T_field.inverse());
    Pose3 alt_robot = alt_field_cam * robot_to_camera_.inverse();
    double r_, p_, y_;
    rpy_from_rot(alt_robot.R, r_, p_, y_);
    robot.alt_x = alt_robot.t.x;
    robot.alt_y = alt_robot.t.y;
    robot.alt_yaw = y_;
    cov_ok = weighted && planar_covariance(cv_cam_tag(k, false), tag_T_field(k), corner_cv, norm_[size_t(k)], winfo_[size_t(k)], 4,
                               cov);
    nu = 1;
    used_idx[0] = k;
    dist_sum = out[k].distance_m;
    area_sum = out[k].area_px;
  }

  for (int u = 0; u < nu; ++u) out[used_idx[u]].used = true;
  robot.field_camera = cv_camera_pose_to_wpi(cam_T_field.inverse());
  robot.field_robot = robot.field_camera * robot_to_camera_.inverse();
  robot.reproj_px = err * f;
  robot.tags_used = nu;
  robot.avg_distance_m = dist_sum / nu;
  robot.area_fraction = area_sum / img_area;

  const bool single = !robot.multi_tag && !robot.heading_constrained;
  if (cov_ok) {
    // Measurement covariance. Single tag: the local covariance says nothing about the other
    // IPPE solution, so all three std devs keep the ambiguity inflation (the flip changes the
    // tag's apparent tilt, i.e. mostly yaw, so theta is inflated as well as xy).
    for (int i = 0; i < 3; ++i)
      for (int j = 0; j < 3; ++j) robot.cov[i][j] = cov[i][j];
    const double amb = single ? 1.0 + 10.0 * robot.ambiguity : 1.0;
    const double sx = std::sqrt(cov[0][0]), sy = std::sqrt(cov[1][1]), st = std::sqrt(cov[2][2]);
    robot.std_x = std::clamp(sx * amb, 0.005, 1e3);
    robot.std_y = std::clamp(sy * amb, 0.005, 1e3);
    robot.std_theta = robot.heading_constrained ? 1e3 : std::clamp(st * amb, 0.005, 1e3);
    robot.corr_xy = std::clamp(cov[0][1] / (sx * sy), -1.0, 1.0);
    if (!robot.heading_constrained) {
      robot.corr_xt = std::clamp(cov[0][2] / (sx * st), -1.0, 1.0);
      robot.corr_yt = std::clamp(cov[1][2] / (sy * st), -1.0, 1.0);
    }
    robot.covariance_valid = std::isfinite(robot.corr_xy) && std::isfinite(robot.corr_xt) &&
                             std::isfinite(robot.corr_yt) && std::isfinite(robot.std_x) &&
                             std::isfinite(robot.std_y) && std::isfinite(robot.std_theta);
  }
  if (!robot.covariance_valid) {
    // Fallback: distance heuristic (grows with distance^2, shrinks with tag count, inflated with
    // ambiguity and reprojection error).
    robot.corr_xy = robot.corr_xt = robot.corr_yt = 0;
    for (auto& row : robot.cov)
      for (double& v : row) v = 0;
    const double d2 = sq(std::max(robot.avg_distance_m, 0.3));
    double xy, th;
    if (robot.multi_tag) {
      xy = 0.01 * d2 / nu + 0.01;
      th = 0.02 * d2 / nu + 0.01;
    } else {
      xy = (0.04 * d2 + 0.02) * (1.0 + 10.0 * robot.ambiguity);
      th = 0.5 + 0.2 * d2;   // single-tag heading is poor
    }
    if (robot.heading_constrained) th = 1e3;   // heading came from the gyro; don't feed it back
    xy *= 1.0 + std::max(0.0, robot.reproj_px - 1.0) * 0.5;
    robot.std_x = robot.std_y = std::clamp(xy, 0.005, 1e3);
    robot.std_theta = std::clamp(th, 0.005, 1e3);
    if (!std::isfinite(robot.std_x)) robot.std_x = robot.std_y = 1e3;
  }

  // Validity.
  robot.valid = true;
  if (!finite_pose(robot.field_robot) || !std::isfinite(robot.reproj_px)) {
    robot.valid = false;
    robot.reason = "non-finite pose";
  } else if (!robot.multi_tag && !robot.heading_constrained && robot.ambiguity > opt_.max_ambiguity) {
    robot.valid = false;
    robot.reason = "ambiguous single-tag pose";
  } else if (robot.reproj_px > 20.0) {
    robot.valid = false;
    robot.reason = "reprojection error too large";
  } else {
    // Must be on (or near) the field.
    const Vec3& t = robot.field_robot.t;
    double L = layout_->length_m, W = layout_->width_m;
    if (t.x < -2 || t.y < -2 || t.x > L + 2 || t.y > W + 2 || t.z < -2 || t.z > 4) {
      robot.valid = false;
      robot.reason = "pose outside field";
    }
  }
}

}  // namespace orion
