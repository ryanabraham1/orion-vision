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

namespace hyperion {

constexpr int kMaxTags = 64;

struct TagIn {
  int id = -1;
  int hamming = 0;
  float decision_margin = 0;
  double corners[4][2] = {};   // raw (distorted) pixels, detector order
};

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
  Pose3 field_robot;            // WPILib field -> robot
  Pose3 field_camera;           // WPILib field -> camera
  double reproj_px = 0;
  double ambiguity = 0;
  double avg_distance_m = 0;
  double area_fraction = 0;
  double std_x = 0, std_y = 0, std_theta = 0;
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
};

class PoseSolver {
 public:
  void configure(const CameraModel* model, const FieldLayout* layout, const Pose3& robot_to_camera,
                 const PoseOptions& opt);
  /// `heading_yaw` = robot yaw (rad, field frame) at capture time, if known and synced.
  void solve(const TagIn* tags, int n, std::optional<double> heading_yaw, TagOut* out, RobotPoseOut& robot);

 private:
  bool lm_refine(Pose3& cam_T_obj, const Vec3* obj, const double (*img)[2], int n, int iters);

  const CameraModel* model_ = nullptr;
  const FieldLayout* layout_ = nullptr;
  Pose3 robot_to_camera_;
  PoseOptions opt_;
  // scratch (fixed capacity)
  std::array<double[4][2], kMaxTags> norm_{};
  std::array<Vec3, kMaxTags * 4> obj_{};
  std::array<double[2], kMaxTags * 4> img_{};
};

/// Robot->camera Pose3 from the dashboard's Transform3d (WPILib convention, degrees).
Pose3 pose_from_transform_cfg(double x, double y, double z, double roll_deg, double pitch_deg, double yaw_deg);

}  // namespace hyperion
