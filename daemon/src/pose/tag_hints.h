// Map-guided detection (docs/FUTURE_STRATEGIES.md strategy 1, daemon half): project the field
// layout through an estimate of the camera pose at capture time and emit orion::TagHint's (where
// each tag should appear in the image). Hints only steer where the detector looks; a wrong hint
// costs time, never correctness.
// Allocation-free per frame: configure() precomputes every tag's field-frame corners.
#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

#include "orion/tracking.h"
#include "pose/camera_model.h"
#include "pose/field_layout.h"
#include "pose/geometry.h"

namespace orion {

struct HintParams {
  /// The image grown by this fraction of its width on every side: tags whose projected bounding
  /// box intersects it are hinted (so tags about to enter the view are predicted).
  double margin_frac = 0.15;
  /// Projected shortest side below this (px) -> no hint (the detector could not find it anyway).
  double min_side_px = 6.0;
  /// Angle between the tag's face normal and the direction to the camera above this -> no hint.
  double max_incidence_deg = 85.0;   // the detector still finds 20 px tags at > 80 deg (synthetic scene)
  /// Corners closer than this to the camera plane (m, optical z) -> no hint.
  double min_depth_m = 0.05;
  /// 1-sigma error of the camera position (m) and of its yaw (rad) behind the pose estimate:
  /// uncertainty_px = f * sqrt((pos_sigma_m / distance)^2 + yaw_sigma_rad^2), clamped.
  double pos_sigma_m = 0.10;
  double yaw_sigma_rad = 0.026;
  float min_uncertainty_px = 4.0f, max_uncertainty_px = 200.0f;
};

struct HintStats {
  int considered = 0;              // tags in the layout (after the allowed-id filter)
  int behind = 0, facing_away = 0, outside = 0, too_small = 0, distortion = 0;
};

class TagHintProjector {
 public:
  /// Precompute per-tag field corners and the distortion validity radius. `model` / `layout`
  /// must outlive the projector's use (callers re-configure when either changes).
  void configure(const CameraModel* model, const FieldLayout* layout, double tag_size_m);
  bool configured() const { return model_ != nullptr && layout_ != nullptr; }
  const CameraModel* model() const { return model_; }
  const FieldLayout* layout() const { return layout_; }
  double tag_size() const { return tag_size_; }

  /// Hints for a camera at `field_T_camera` (WPILib camera frame). `allowed` (sorted or not,
  /// may be empty = all ids). Writes at most `cap` hints, returns the count.
  int project(const Pose3& field_T_camera, const HintParams& p, const int* allowed, size_t n_allowed, TagHint* out,
              int cap, HintStats* stats = nullptr) const;

  /// Normalized-radius limit inside which the distortion model is trusted (1.3 x the largest
  /// undistorted radius of the image corners).
  double max_radius() const { return max_r_; }

 private:
  struct TagGeom {
    int id;
    Vec3 corners[4];   // field frame, detector corner order
    Vec3 center, normal;
  };
  const CameraModel* model_ = nullptr;
  const FieldLayout* layout_ = nullptr;
  double tag_size_ = 0;
  double max_r_ = 0, img_r_ = 0;
  std::vector<TagGeom> tags_;
};

}  // namespace orion
