// Internal backend interface shared by the reference (upstream wrapper) and fast detectors.
#pragma once

#include <memory>
#include <vector>

#include "orion/detector.h"

namespace orion::detail {

class Backend {
 public:
  virtual ~Backend() = default;
  /// Apply a new configuration (called once at construction and on every set_config()).
  virtual void configure(const DetectorConfig& cfg) = 0;
  /// Detect in the full image, or only inside the ROIs if num_rois > 0. Appends raw detections
  /// (already in OpenCV pixel convention, already de-duplicated within one call) to `out`.
  /// Filtering (margin / ids / min side) and final sorting are done by the caller.
  virtual void detect(const ImageU8& img, const Roi* rois, size_t num_rois,
                      std::vector<Detection>& out, DetectorTimings& t) = 0;

  /// Factor applied to min_decision_margin for this backend's detections.
  virtual float margin_scale() const { return 1.0f; }

  /// Exact window mode (temporal tracking). True if supported for the current configuration
  /// (fast backend, no decimation, no blur).
  virtual bool exact_supported() const { return false; }
  /// Run inside each window (rounded outwards to the 4-px threshold tile grid, clamped to the
  /// image) in full-frame coordinates. Detections that are provably bit-identical to the
  /// full-frame result are appended to `out` (sub-pixel refined, not filtered / sorted); the
  /// others (whose clusters may differ from the full frame near the window border) go to
  /// `unprovable` without sub-pixel refinement, as hints only. Timings are summed over windows.
  virtual void detect_exact(const ImageU8& img, const Roi* rois, size_t num_rois, std::vector<Detection>& out,
                            std::vector<Detection>& unprovable, DetectorTimings& t) {
    (void)img, (void)rois, (void)num_rois, (void)out, (void)unprovable, (void)t;
  }
};

std::unique_ptr<Backend> make_reference_backend();
/// Create / reconfigure the backend for `cfg` (resolves Default and ORION_DETECTOR_BACKEND).
void apply_backend_config(const DetectorConfig& cfg, std::unique_ptr<Backend>& backend, DetectorBackend& kind);
std::unique_ptr<Backend> make_fast_backend();  // nullptr if not compiled in

// ---- helpers shared by backends (common.cpp) -------------------------------------------------

/// True if the two convex quads (corner arrays) overlap (same test as upstream g2d).
bool quads_overlap(const double a[4][2], const double b[4][2]);

/// Upstream's preference when two detections of the same id overlap: smaller hamming, then larger
/// decision margin, then lexicographically smaller corners. Returns true if `a` is preferred.
bool prefer_detection(const Detection& a, const Detection& b);

/// Remove overlapping duplicates of the same id in place (upstream reconcile semantics).
void dedup_detections(std::vector<Detection>& dets);

/// Apply config filters (min margin, hamming, allowed ids, min side) and sort (id, margin desc).
void filter_and_sort(const DetectorConfig& cfg, std::vector<Detection>& dets, float margin_scale = 1.0f);

/// Shortest side length of a quad.
double shortest_side(const double c[4][2]);

// ---- per-corner covariance (Detection::corner_cov; constants and calibration in common.cpp) ---

/// Calibration of the corner covariance model. The defaults are the measured calibration (see
/// common.cpp and DESIGN.md "Corner covariance"); the struct is mutable only so that the
/// evaluation tool can measure the uncalibrated model (orion-eval --cov-raw). The library itself
/// never changes it.
struct CornerCovModel {
  double fit_scale;     // k: fitted cov = m^2 * (k^2 * propagated + sigma0^2 * I),
  double fit_floor;     //   sigma0 = fit_floor + fit_floor_blur * (rms edge blur s of the two edges)
  double fit_floor_blur;  //          + fit_floor_sat * saturation
  double fit_floor_sat;   //          + fit_floor_inv_side / side + fit_floor_side * side
  double fit_floor_inv_side;  // saturation = clamp((max fitted white level of the two edges - 230) / 25, 0, 1)
  double fit_floor_side;      // side = shortest tag side (px)
  double fit_mixed;     // m: fit_mixed if another corner of the same tag fell back, else 1
  double fb_a, fb_b;    // fallback (isotropic) sigma = fb_a + fb_b * shortest side, px: plain
                        // refine_edges corners (reference backend, sub-pixel refinement off)
  // Corners the sub-pixel stage could not fit (refine_edges position kept): isotropic sigma
  // interpolated linearly in log(side) / log(sigma) over fb_side (clamped at the ends);
  // fb_whole: no corner of the tag was fitted, fb_mixed: some were.
  double fb_side[5], fb_whole[5], fb_mixed[5];
  double fb_unrefined;  // fallback sigma multiplier when refine_edges is off
  double min_sd, max_sd;  // eigenvalue clamp (1-sigma, px)
  // Pattern-fit corners: pat_scale^2 * propagated + pat_floor_blur^2 * (squared edge spread along
  // the tag axes) + pat_floor^2 * I. pat_small, pat_large: sigma factors for the
  // corners the pattern fit leaves to other stages (tags too small for it; outer-edge fit of very
  // large tags).
  double pat_scale, pat_floor, pat_floor_blur, pat_small, pat_large;
};
CornerCovModel& corner_cov_model();

/// Store a fitted corner covariance (propagated {xx, xy, yy}, px^2) for corner k: calibrated,
/// clamped to a positive definite matrix and flagged in corner_cov_fitted. A non-finite input
/// leaves the corner to the fallback.
/// `blur` = rms of the fitted blur widths s (px) of the corner's two edges; `side` = shortest tag
/// side (px); `mixed`: another corner of this tag keeps its refine_edges position.
void set_fitted_corner_cov(Detection& d, int k, const double cov[3], double blur, double saturation, double side,
                           bool mixed);
/// The same for a corner of the pattern fit; `blur` = squared edge spread along the tag axes as a
/// covariance (px^2).
void set_pattern_corner_cov(Detection& d, int k, const double cov[3], const double blur[3]);
/// Fill the isotropic fallback covariance for every corner whose fitted bit is clear.
/// `subpixel_tried`: the sub-pixel stage ran on this detection (its unfitted corners are the
/// harder ones it rejected).
void fill_fallback_corner_cov(Detection& d, bool refine_edges, bool subpixel_tried);

}  // namespace orion::detail
