#include "pose/pose_solver.h"

#include <algorithm>
#include <cmath>

#include "pose/ippe.h"

namespace hyperion {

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

}  // namespace

// Levenberg-Marquardt on reprojection error (normalized image units), parameters = local
// rotation increment (so3) + translation. Analytic Jacobian of the pinhole projection.
bool PoseSolver::lm_refine(Pose3& P, const Vec3* obj, const double (*img)[2], int n, int iters) {
  double lambda = 1e-3;
  auto cost = [&](const Pose3& Q) {
    double s = 0;
    for (int i = 0; i < n; ++i) {
      Vec3 c = Q * obj[i];
      if (c.z <= 1e-6) return 1e30;
      s += sq(c.x / c.z - img[i][0]) + sq(c.y / c.z - img[i][1]);
    }
    return s;
  };
  double cur = cost(P);
  if (cur >= 1e29) return false;
  for (int it = 0; it < iters; ++it) {
    double JtJ[6][6] = {}, Jtr[6] = {};
    for (int i = 0; i < n; ++i) {
      Vec3 pr = P.R * obj[i];          // rotated point (before translation)
      Vec3 c = pr + P.t;
      double iz = 1.0 / c.z, iz2 = iz * iz;
      double rx = c.x * iz - img[i][0], ry = c.y * iz - img[i][1];
      // d(proj)/d(c): [[1/z, 0, -x/z^2], [0, 1/z, -y/z^2]]
      double du[3] = {iz, 0, -c.x * iz2}, dv[3] = {0, iz, -c.y * iz2};
      // dc/dw (perturbation R <- exp(w) R): -[pr]x ; dc/dt = I
      double Jw[3][3] = {{0, pr.z, -pr.y}, {-pr.z, 0, pr.x}, {pr.y, -pr.x, 0}};
      double ju[6], jv[6];
      for (int k = 0; k < 3; ++k) {
        ju[k] = du[0] * Jw[0][k] + du[1] * Jw[1][k] + du[2] * Jw[2][k];
        jv[k] = dv[0] * Jw[0][k] + dv[1] * Jw[1][k] + dv[2] * Jw[2][k];
        ju[3 + k] = du[k];
        jv[3 + k] = dv[k];
      }
      for (int a = 0; a < 6; ++a) {
        Jtr[a] += ju[a] * rx + jv[a] * ry;
        for (int b = 0; b < 6; ++b) JtJ[a][b] += ju[a] * ju[b] + jv[a] * jv[b];
      }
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
                       RobotPoseOut& robot) {
  robot = RobotPoseOut{};
  const int n = std::min(n_in, kMaxTags);
  if (!model_) {
    robot.reason = "no camera model";
    return;
  }
  const double f = model_->focal();
  const double h = opt_.tag_size_m / 2.0;
  const Vec3 corner_cv[4] = {{-h, h, 0}, {h, h, 0}, {h, -h, 0}, {-h, -h, 0}};
  const Pose3 tagcv_T_tagwpi{kCvToWpiTag.transposed(), {0, 0, 0}};
  const double img_area = double(std::max(1, model_->width)) * double(std::max(1, model_->height));

  // 1. Per-tag: undistort, IPPE both solutions, LM-refine both.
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
    Pose3 best, alt;
    double eb, ea;
    if (!ippe_square(norm_[size_t(k)], opt_.tag_size_m, best, eb, alt, ea)) continue;
    lm_refine(best, corner_cv, norm_[size_t(k)], 4, 10);
    lm_refine(alt, corner_cv, norm_[size_t(k)], 4, 10);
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
    // Keep the OpenCV-frame best/alt in scratch for the field solve below.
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
  // Build correspondences: field points <-> normalized image points.
  int np = 0;
  for (int u = 0; u < nu; ++u) {
    int k = used_idx[u];
    const FieldTag* ft = layout_->find(tags[k].id);
    for (int i = 0; i < 4; ++i) {
      Vec3 wpi_corner = kCvToWpiTag * corner_cv[i];
      obj_[size_t(np)] = ft->pose * wpi_corner;
      img_[size_t(np)][0] = norm_[size_t(k)][i][0];
      img_[size_t(np)][1] = norm_[size_t(k)][i][1];
      ++np;
    }
  }
  auto cam_T_field_from_tag = [&](int k, bool use_alt) {
    // TagOut stores WPILib cam->tag; convert back to OpenCV: P_cv = C^T P_wpi T
    const Pose3& w = use_alt ? out[k].alt : out[k].best;
    Pose3 cv{kCvToWpiCam.transposed() * w.R * kCvToWpiTag, kCvToWpiCam.transposed() * w.t};
    const FieldTag* ft = layout_->find(tags[k].id);
    return cv * tagcv_T_tagwpi * ft->pose.inverse();
  };

  Pose3 cam_T_field;
  double err = 0;
  bool multi = nu >= 2 && opt_.multi_tag;
  bool use_heading = heading_yaw.has_value() &&
                     (opt_.heading == PoseOptions::Heading::Always ||
                      (opt_.heading == PoseOptions::Heading::Auto && !multi));
  if (use_heading) {
    // Heading-constrained: robot roll = pitch = 0, yaw from the gyro => camera rotation known.
    // Camera centre from all corner rays by linear least squares.
    Mat3 R_field_cvcam = rot_z(*heading_yaw) * robot_to_camera_.R * kCvToWpiCam;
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
    Pose3 field_T_cvcam{R_field_cvcam, {C[0], C[1], C[2]}};
    cam_T_field = field_T_cvcam.inverse();
    err = reproj_rms(cam_T_field, obj_.data(), img_.data(), np);
    robot.heading_constrained = true;
    robot.multi_tag = nu >= 2;
  } else if (multi) {
    // Candidate initial poses from each tag's IPPE solutions; keep the best after LM.
    double best_err = 1e30;
    for (int u = 0; u < nu; ++u) {
      int k = used_idx[u];
      for (int s = 0; s < 2; ++s) {
        if (s == 1 && out[k].ambiguity < 0.05) continue;   // alt clearly wrong, skip
        Pose3 cand = cam_T_field_from_tag(k, s == 1);
        if (!finite_pose(cand)) continue;
        double e0 = reproj_rms(cand, obj_.data(), img_.data(), np);
        if (e0 > 1.0) continue;   // wildly wrong (normalized units)
        lm_refine(cand, obj_.data(), img_.data(), np, 30);
        double e = reproj_rms(cand, obj_.data(), img_.data(), np);
        if (e < best_err) {
          best_err = e;
          cam_T_field = cand;
        }
      }
    }
    if (best_err >= 1e29) {
      robot.reason = "multi-tag solve failed";
      return;
    }
    err = best_err;
    robot.multi_tag = true;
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
    nu = 1;
    used_idx[0] = k;
    dist_sum = out[k].distance_m;
    area_sum = out[k].area_px;
  }

  for (int u = 0; u < nu; ++u) out[used_idx[u]].used = true;
  if (robot.multi_tag && !robot.heading_constrained) {
    // all used
  }
  robot.field_camera = cv_camera_pose_to_wpi(cam_T_field.inverse());
  robot.field_robot = robot.field_camera * robot_to_camera_.inverse();
  robot.reproj_px = err * f;
  robot.tags_used = nu;
  robot.avg_distance_m = dist_sum / nu;
  robot.area_fraction = area_sum / img_area;

  // Suggested std devs: grow with distance^2, shrink with tag count, inflate with ambiguity.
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

}  // namespace hyperion
