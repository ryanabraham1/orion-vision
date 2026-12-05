// Per-frame pose estimation: undistort, single-tag IPPE (both solutions), multi-tag PnP over all
// corners against the field layout with LM refinement, optional heading-constrained solve,
// robot->camera transform, suggested std devs. Everything published is in WPILib conventions.
// Allocation-free after configure(): fixed-capacity arrays sized for kMaxTags.
#pragma once

#include <array>
#include <cstdint>
#include <optional>

#include "pose/camera_model.h"
#include "pose/field_layout.h"
#include "pose/geometry.h"

namespace orion {

constexpr int kMaxTags = 64;

struct TagIn {
  int id = -1;
  int hamming = 0;
  float decision_margin = 0;
  double corners[4][2] = {};   // raw (distorted) pixels, detector order
  /// Per-corner pixel covariance {xx, xy, yy} (px^2) from Detection::corner_cov. Anything that
  /// is not finite and positive definite (e.g. all zero) means "unknown": the solver substitutes
  /// the isotropic fallback kFallbackCornerSigmaPx (see sanitize_corner_cov()).
  double corner_cov[4][3] = {};
};

/// Corner uncertainty assumed when the detector gives none (or garbage), px (1 sigma).
constexpr double kFallbackCornerSigmaPx = 0.3;

/// Usable 2x2 pixel covariance {xx, xy, yy} from a detector value: finite, positive definite,
/// variances limited to [1e-6, 1e4] px^2. Returns false (and writes the isotropic fallback)
/// when the input is unusable.
bool sanitize_corner_cov(const double in[3], double out[3]);
/// sqrt of the larger eigenvalue of a (sanitized) corner covariance, px.
double corner_sd_px(const double cov[3]);

struct TagOut {
  bool solved = false;
  bool in_layout = false;
  bool used = false;
  Pose3 best, alt;              // camera -> tag, WPILib frames (pose of tag in camera frame)
  double err_best_px = 0, err_alt_px = 0;
  double ambiguity = 0;         // err_best / err_alt
  double distance_m = 0;
  double area_px = 0;
};

struct RobotPoseOut {
  bool valid = false;           // POSE_VALID
  bool multi_tag = false;
  bool heading_constrained = false;
  /// A heading was given (and allowed by the mode) but failed the consistency gate
  /// (PoseOptions::heading_gate_rad), so the frame was solved without it.
  bool heading_rejected = false;
  Pose3 field_robot;            // WPILib field -> robot
  Pose3 field_camera;           // WPILib field -> camera
  double reproj_px = 0;
  double ambiguity = 0;
  double avg_distance_m = 0;
  double area_fraction = 0;
  double std_x = 0, std_y = 0, std_theta = 0;
  /// COVARIANCE flag: std_* and corr_* below come from the propagated measurement covariance
  /// (else the distance heuristic, corr_* = 0).
  bool covariance_valid = false;
  /// Propagated covariance of (x, y, yaw) of field->robot (m, m, rad), chi^2-inflated, BEFORE the
  /// single-tag ambiguity inflation and the std clamps (heading-constrained: yaw row/col =
  /// 1e6 / 0, the heading came from the gyro). Valid only with covariance_valid.
  double cov[3][3] = {};
  /// Correlations as published (docs/NT_SCHEMA.md corr_*): cov(a,b) = corr_ab * std_a * std_b.
  double corr_xy = 0, corr_xt = 0, corr_yt = 0;
  double alt_x = NAN, alt_y = NAN, alt_yaw = NAN;
  int tags_used = 0;
  const char* reason = "";      // why invalid (debug)
};

struct PoseOptions {
  double tag_size_m = 0.1651;
  bool multi_tag = true;
  enum class Heading { Off, Auto, Always } heading = Heading::Auto;
  double max_ambiguity = 0.2;
  double max_tag_distance_m = 8.0;
  /// Model error added in quadrature to every corner's covariance (px, isotropic): calibration
  /// error, tag print / placement error — what the edge fit cannot see.
  double model_sigma_px = 0.25;
  /// Gyro heading uncertainty pushed into the heading-constrained xy covariance (rad, 1 sigma).
  double heading_sigma_rad = 0.5 * M_PI / 180.0;
  /// Timing uncertainty of the robot's heading stamp (s, 1 sigma). While the robot turns, the
  /// heading error it causes, |yaw rate| * this, is added in quadrature to heading_sigma_rad.
  double heading_time_sigma_s = 0.010;
  /// Consistency gate: the gyro heading is not used for a frame when it is further than this
  /// from both IPPE yaw solutions of every used tag (a wrong offset, an unseeded or 180°-flipped
  /// heading); the frame is then solved as if there were no heading. 0 disables the gate.
  /// Simulated single-tag frames to 7.5 m: a correct heading is within ~25° of the nearer
  /// solution (p95, 1 px corner noise); a 180° error stays more than ~37° from both.
  double heading_gate_rad = 30.0 * M_PI / 180.0;
  /// pose.weightedSolve. false: exactly the pre-0.3 solver (unit weights, no refinement of the
  /// heading-constrained centre, distance-heuristic std devs, covariance_valid false).
  bool weighted = true;
};

class PoseSolver {
 public:
  void configure(const CameraModel* model, const FieldLayout* layout, const Pose3& robot_to_camera,
                 const PoseOptions& opt);
  /// `heading_yaw` = robot yaw (rad, field frame) at capture time, if known and synced;
  /// `heading_rate` = its rate (rad/s), which widens the heading-constrained xy covariance.
  void solve(const TagIn* tags, int n, std::optional<double> heading_yaw, TagOut* out, RobotPoseOut& robot,
             double heading_rate = 0.0);

 private:
  /// Weighted LM on the reprojection error; W[i] = 2x2 information {a, b, c} of point i
  /// (normalized image units).
  bool lm_refine(Pose3& cam_T_obj, const Vec3* obj, const double (*img)[2], const double (*W)[3], int n, int iters);
  /// Information {a, b, c} (normalized units) of a corner at raw pixel `px` / undistorted `xn`.
  void corner_information(const double px[2], const double xn[2], const double cov_px[3], double W[3]) const;
  /// Covariance of the planar field->robot pose (x, y, yaw) for the solution cam_T_obj, with
  /// cam_T_field = cam_T_obj * obj_T_field. false if singular / not finite.
  bool planar_covariance(const Pose3& cam_T_obj, const Pose3& obj_T_field, const Vec3* obj, const double (*img)[2],
                         const double (*W)[3], int n, double cov[3][3]) const;
  /// Planar (x, y, yaw) of field->robot for a cv camera->field transform.
  void planar_robot(const Pose3& cam_T_field, double out[3]) const;

  const CameraModel* model_ = nullptr;
  const FieldLayout* layout_ = nullptr;
  Pose3 robot_to_camera_;
  PoseOptions opt_;
  // scratch (fixed capacity)
  std::array<double[4][2], kMaxTags> norm_{};
  std::array<double[4][3], kMaxTags> winfo_{};
  std::array<double[3], kMaxTags * 4> w_{};
  std::array<Vec3, kMaxTags * 4> obj_{};
  std::array<double[2], kMaxTags * 4> img_{};
};

/// Robot->camera Pose3 from the dashboard's Transform3d (WPILib convention, degrees).
Pose3 pose_from_transform_cfg(double x, double y, double z, double roll_deg, double pitch_deg, double yaw_deg);

}  // namespace orion
