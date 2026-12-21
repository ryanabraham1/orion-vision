// Orion Vision — AprilTag detector public API.
//
// THIS HEADER IS A CONTRACT between the detector library and the daemon. Additive changes
// (new config fields with defaults, new timing fields) are fine; anything that changes the
// meaning or layout of existing fields must be coordinated through docs/ARCHITECTURE.md.
#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>
#include <vector>

namespace orion {

/// Non-owning view of an 8-bit grayscale image. Rows are `stride` bytes apart.
/// The detector never writes to `data` and never retains the pointer after detect() returns.
/// The caller guarantees at least 64 readable bytes of padding after the last pixel so SIMD
/// kernels may over-read (never over-write).
struct ImageU8 {
  const uint8_t* data = nullptr;
  int width = 0;
  int height = 0;
  int stride = 0;
};

enum class TagFamily : uint8_t {
  Tag36h11 = 0,  // FRC 2024+
  Tag16h5 = 1,   // FRC 2023
  Tag25h9 = 2,
};

/// Which implementation runs detect(). `Default` = the build's default (CMake
/// ORION_DETECTOR_DEFAULT_BACKEND, normally Fast); the environment variable
/// ORION_DETECTOR_BACKEND=fast|reference overrides `Default` at runtime.
/// `Reference` wraps unmodified upstream AprilTag 3 and is kept as the accuracy oracle / fallback.
enum class DetectorBackend : uint8_t {
  Default = 0,
  Fast = 1,
  Reference = 2,
};

/// Axis-aligned region of interest in full-resolution pixels (half-open: [x0,x1) x [y0,y1)).
struct Roi {
  int x0 = 0, y0 = 0, x1 = 0, y1 = 0;
};

struct DetectorConfig {
  TagFamily family = TagFamily::Tag36h11;

  /// Worker threads the detector may use *inside* one detect() call (1 = fully synchronous on
  /// the calling thread). The detector owns its pool; threads are created once, not per frame.
  int threads = 1;
  /// Optional CPU ids to pin the pool to (empty = no pinning). On RK3588 the A76 cores are 4-7.
  std::vector<int> cpu_affinity;

  /// 1.0 = every pixel of the full-resolution image takes part in quad detection. This is the
  /// accuracy-preserving default and the mode all performance targets are stated for.
  /// Values > 1 (1.5, 2, 3, 4) trade range for speed exactly like upstream quad_decimate; corner
  /// refinement always runs on the full-resolution image.
  float quad_decimate = 1.0f;
  /// Gaussian blur sigma applied before quad detection (0 = off). Negative values sharpen.
  float quad_sigma = 0.0f;
  /// Snap quad edges to strong gradients in the full-resolution image (upstream refine_edges).
  bool refine_edges = true;
  /// Extra sub-pixel corner refinement beyond upstream. Must never make corners worse
  /// than refine_edges alone on the accuracy suite.
  bool subpixel_refine = true;
  /// Decode sharpening (upstream decode_sharpening).
  float decode_sharpening = 0.25f;

  /// Maximum number of corrected bits accepted (0..2 for 36h11).
  int max_hamming = 1;
  /// Detections below this decision margin are dropped.
  float min_decision_margin = 30.0f;
  /// Quads whose shortest side is below this many full-resolution pixels are discarded early.
  float min_tag_side_px = 6.0f;
  /// Upstream min_white_black_diff.
  int min_white_black_diff = 5;
  /// Upstream min_cluster_pixels.
  int min_cluster_pixels = 5;
  /// Upstream max_nmaxima / critical angle / max_line_fit_mse equivalents.
  int max_nmaxima = 10;
  float critical_angle_deg = 10.0f;
  float max_line_fit_mse = 10.0f;

  /// If non-empty, only these tag ids are reported (others are rejected after decode).
  std::vector<int> allowed_ids;

  /// Implementation to use (added after the initial contract; appended so existing designated
  /// initialisers keep compiling).
  DetectorBackend backend = DetectorBackend::Default;

  /// Fast backend only. Raise the effective min_white_black_diff to the lowest local contrast a
  /// tag can have and still reach min_decision_margin:
  ///   floor = 0.6 * min_decision_margin / (1 + 2 * decode_sharpening)   (12 for the defaults).
  /// Regions flatter than that can never yield a reportable tag, but with sensor noise they
  /// otherwise produce most of the segmentation work. Accuracy-neutral by construction (and
  /// verified by the accuracy gate); set false for exact upstream thresholding.
  bool contrast_floor_from_margin = true;

  /// Fast backend only. Clusters whose bounding box is more than this many times longer than wide
  /// are rejected before quad fitting (0 = off). Window blinds, cables and table edges give long
  /// thin clusters that otherwise cost a full angle sort and corner search each. The box is axis
  /// aligned, so only clusters running along x or y are caught. 20:1 is a square tag turned about
  /// 87 deg from the camera (an 80 deg tag is 5.8:1). 12:1 was tried first and lost two tags of
  /// the accuracy set (at 85.6 and 87.2 deg); at 20:1 the accuracy gate and the detections on every
  /// bench scene are identical to off.
  float max_cluster_aspect = 20.0f;

  /// Experimental fast backend. Reject unlikely open contours before fitting
  /// and share work across adjacent runs and edge samples. Can miss partial tags.
  bool fast_quads = false;

  /// Experimental fast backend, tag36h11 only. Group dark pixels into regions, fit each region's
  /// outline, and after decoding refit all black/white cell boundaries of the known tag. Finds more
  /// tags than the default path and gives more accurate corners. Notes:
  ///  - ignored (default path used) with another family, quad_decimate > 1 or quad_sigma != 0;
  ///  - replaces fast_quads, refine_edges and subpixel_refine;
  ///  - candidates come from tag-shaped outlines, so weaker decodes are still reliable:
  ///    min_decision_margin is scaled by 1/3 (the default 30 keeps margins >= 10).
  bool pattern_fit = false;
};

struct Detection {
  int id = -1;
  int hamming = 0;
  float decision_margin = 0.0f;

  /// Corners in full-resolution pixel coordinates, OpenCV convention: the CENTRE of the
  /// top-left pixel is (0.0, 0.0). Order matches upstream AprilTag: counter-clockwise when the
  /// tag is viewed upright — [0] bottom-left, [1] bottom-right, [2] top-right, [3] top-left.
  double corners[4][2] = {};
  double center[2] = {};
  /// Row-major 3x3 homography mapping tag coordinates (-1..1, y down as in upstream) to pixels.
  double homography[9] = {};

  /// Uncertainty of each corner position (same order as `corners`) as a 2x2 covariance in
  /// full-resolution px^2, stored {xx, xy, yy}. Always symmetric positive definite and finite.
  /// When the sub-pixel edge fit produced the corner (bit k of `corner_cov_fitted` set) this is
  /// the covariance of the intersection of the two fitted edges, propagated from the edge-fit
  /// parameter covariance and calibrated against ground truth on the synthetic set so that the
  /// squared Mahalanobis error of a corner averages about 2. Otherwise (corner kept at its
  /// refine_edges position, sub-pixel refinement off or failed, reference backend) it is an
  /// isotropic fallback from an empirical model. Appended after the initial contract; the corner
  /// positions and every other field are unchanged by its presence.
  double corner_cov[4][3] = {};
  /// Bit k set: corner_cov[k] comes from the sub-pixel edge fit (see above).
  uint8_t corner_cov_fitted = 0;
};

/// Per-stage wall-clock timings of the most recent detect() call, in microseconds.
struct DetectorTimings {
  uint32_t preprocess_us = 0;   // decimate / blur
  uint32_t threshold_us = 0;
  uint32_t segment_us = 0;      // connected components + boundary clustering
  uint32_t quads_us = 0;        // quad fitting
  uint32_t refine_us = 0;       // edge / sub-pixel refinement
  uint32_t decode_us = 0;
  uint32_t total_us = 0;
  uint32_t num_clusters = 0;
  uint32_t num_quads = 0;
  /// Boundary points generated (fast backend; 0 for reference).
  uint32_t num_points = 0;
  /// Non-zero if a work limit was hit on this frame (adversarial input: too many boundary
  /// points / quad candidates). Results are then possibly incomplete but detect() stayed within
  /// its time and memory bound. Bit 0: boundary-point cap, bit 1: quad cap.
  uint32_t capped = 0;
};

class Detector {
 public:
  explicit Detector(const DetectorConfig& config = {});
  ~Detector();
  Detector(const Detector&) = delete;
  Detector& operator=(const Detector&) = delete;

  /// Replace the configuration. Not thread-safe with a concurrent detect(). Cheap if only
  /// thresholds change; may reallocate if family / threads / decimation change.
  void set_config(const DetectorConfig& config);
  const DetectorConfig& config() const;

  /// Detect tags in `image`. `out` is cleared and filled (its capacity is reused — after
  /// warm-up a detect() call performs NO heap allocation). Returns the number of detections.
  /// Detections are sorted by id, then by decision margin descending.
  /// One Detector instance must only be used from one thread at a time; use one instance per
  /// camera.
  int detect(const ImageU8& image, std::vector<Detection>& out);

  /// As above, but only search inside the given ROIs (full-resolution pixels). Used for
  /// optional temporal tracking; results must be identical to the full-frame result for tags
  /// fully inside an ROI (with reasonable margin).
  int detect(const ImageU8& image, const Roi* rois, size_t num_rois, std::vector<Detection>& out);

  const DetectorTimings& last_timings() const;

  /// Human-readable description of the code path in use, e.g. "neon", "avx2", "scalar".
  static const char* simd_backend();

  /// Backend actually used by this instance after resolving Default / the environment.
  DetectorBackend backend() const;
  /// "fast" or "reference".
  const char* backend_name() const;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

}  // namespace orion
