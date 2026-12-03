// Internal backend interface shared by the reference (upstream wrapper) and fast detectors.
#pragma once

#include <vector>

#include "hyperion/detector.h"

namespace hyperion::detail {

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
};

std::unique_ptr<Backend> make_reference_backend();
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
void filter_and_sort(const DetectorConfig& cfg, std::vector<Detection>& dets);

/// Shortest side length of a quad.
double shortest_side(const double c[4][2]);

}  // namespace hyperion::detail
