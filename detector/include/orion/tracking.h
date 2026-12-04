// Orion Vision — temporal tag tracking (optional, per camera).
//
// THIS HEADER IS A CONTRACT between the detector library and the daemon (additive to
// detector.h). TrackingDetector wraps the detector: on most frames it runs the exact pipeline
// only inside windows predicted from the previous detections, plus (optionally) one rotating band
// of the rest of the frame; periodically and whenever anything is uncertain it runs the full
// frame.
//
// What is guaranteed (lossless), always:
//   * Every tag reported on a tracked frame is bit-identical (id, hamming, margin, corners,
//     centre, homography) to what Detector::detect() would report for the full frame. A window
//     result is only used when the library can prove it equals the full-frame result for that
//     tag; unprovable window results are never reported.
//   * Per-frame work bound: a tracked frame processes at most max_frame_work of the image's
//     pixels (windows + band + re-search); otherwise the frame is a plain full scan instead. With
//     the default policy no frame does windows AND a full frame, so the worst-case frame costs
//     about one full-frame detect (tail latency no worse than tracking off).
// A tracked tag that is not provably re-found in its window (moved further than predicted,
// occluded, left the view, or touching the window border):
//   * default (strict_rerun = false): an enlarged neighbourhood around it is re-searched in the
//     same frame (within the work bound). If it is found but unprovable there, or the re-search
//     did not fit the work bound, this frame is reported without it and the NEXT frame is a full
//     scan. If the neighbourhood was searched and the tag is not there, it is treated as gone
//     (occluded / left / not decodable): it keeps a coasting window for max_missed_frames and is
//     otherwise re-found by the band / a full scan like a new tag. So a tag the full-frame
//     detector would still find can only be missing if it moved further than the re-search
//     neighbourhood (lost_search_px beyond the prediction) in one frame, or for one frame when
//     unprovable; `orion-eval --sequence` counts these against full-frame detection.
//   * strict_rerun = true: the same frame is re-run in full (mode FallbackFull) - a tracked tag
//     is then never missing, at the price of windows + full frame on such frames (worse p99).
// What is NOT guaranteed:
//   * A tag that was not visible / not tracked before (new tag entering the view, coming out of
//     occlusion) is only found by the next full scan or by the rotating band that covers it, so it
//     can appear a few frames later than with full-frame detection. That delay is bounded by the
//     configuration (full_scan_interval, scan_bands) and reported by `orion-eval --sequence`.
//
// Same threading rules as Detector: one instance per camera, used from one thread at a time.
// After warm-up detect() performs no heap allocation.
#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>
#include <vector>

#include "orion/detector.h"

namespace orion {

/// Pixel-valued parameters (band_overlap_px, min_roi_px, lost_search_px) are specified for a
/// 1600 px wide image and scaled by (image width / 1600) at run time, so the same defaults behave
/// alike at 1280x720 or 640x480 (image motion and tag sizes in pixels scale with resolution).
struct TrackingConfig {
  /// false: every frame is a plain full-frame detect() (exactly Detector's behaviour and cost).
  /// Intended to be exposed as the dashboard toggle.
  bool enabled = true;

  /// Run a full-frame scan at least every N frames (counting from the last full scan), to find
  /// new tags. 0 = no periodic full scan (new tags then come only from scan_bands and from the
  /// fallback triggers). Fallback triggers (first frame, a tracked tag lost or not provable, time
  /// gap, size / config change, no tracked tags) always force a full scan regardless.
  int full_scan_interval = 0;

  /// Rotating coverage: on every tracked frame, also scan one of `scan_bands` horizontal bands of
  /// the frame (overlapping by band_overlap_px), cycling, so the whole image is covered every
  /// scan_bands frames with a bounded per-frame cost instead of a periodic full-frame spike.
  /// 0 = off.
  int scan_bands = 6;
  /// Overlap between adjacent bands in pixels. A new tag whose window (tag + exactness margin)
  /// fits in the overlap is always found by some band; larger new tags are found by the band that
  /// sees them partially (which seeds a window for the next frame) or by the next full scan.
  int band_overlap_px = 128;

  /// Window around each predicted tag (constant-velocity prediction of its corners): the
  /// predicted quad's bounding box (for a tag seen only once, predicted with the median image
  /// velocity of the other tags: the union with its last box), grown by
  ///   roi_margin * (tag side) + velocity_margin * (predicted motion, px)
  ///   + 4 * (displacement of the last observed acceleration over the interval)
  ///   + an exactness pad the library adds internally (40 px the detector needs around a tag to
  ///     prove identity with the full frame).
  /// A window too small only costs a same-frame full re-run (TagLost), never a lost tag.
  float roi_margin = 0.25f;
  float velocity_margin = 0.25f;
  /// Windows smaller than this (per side, px) are grown to it.
  float min_roi_px = 64.0f;
  /// More windows than this (after merging overlaps) => full scan.
  int max_rois = 32;
  /// If the windows (not counting the band) cover more than this fraction of the image, a full
  /// scan is used instead.
  float max_roi_area_fraction = 0.5f;
  /// Hard per-frame work bound: windows + band + lost-tag re-search may process at most this
  /// fraction of the image's pixels. If windows + band alone exceed it, the frame is a plain full
  /// scan (RoiAreaTooLarge); re-search windows that do not fit are skipped (next frame full).
  float max_frame_work = 0.85f;

  /// Lost-tag policy (see the header comment). false: bounded same-frame re-search of an enlarged
  /// neighbourhood, then a full scan on the next frame if still not found. true: same-frame full
  /// re-run (never drops a tracked tag; costs windows + full frame on such frames).
  bool strict_rerun = false;
  /// Re-search neighbourhood: the tag's last + predicted bounding box grown by
  /// max(lost_search_px, tag side, predicted motion) (+ the exactness pad), clamped to the image.
  float lost_search_px = 256.0f;

  /// Timestamp gap (current - previous) above which predictions are not trusted and a full scan
  /// runs. Timestamps going backwards also force a full scan.
  int64_t max_frame_gap_us = 100000;
  /// A track that a full-frame scan did not find (the tag really is gone: occluded, out of view)
  /// keeps its window for this many more frames, so a briefly occluded tag is re-found as soon as
  /// it reappears instead of waiting for a band / full scan. Missing such a "coasting" track never
  /// triggers a fallback. 0 = drop immediately.
  int max_missed_frames = 3;
};

/// How a frame was processed.
enum class TrackingMode : uint8_t {
  Full = 0,          // full-frame detect (tracking disabled, first frame, periodic, ...)
  Tracked = 1,       // windows (+ band) only
  FallbackFull = 2,  // windows were tried, then the frame was re-run in full (see reason)
};

/// Why a frame was (re-)run in full. None for Tracked frames.
enum class TrackingFallback : uint8_t {
  None = 0,
  Disabled = 1,          // TrackingConfig::enabled == false
  Unsupported = 2,       // config the window path cannot make exact (reference backend,
                         // quad_decimate != 1, quad_sigma != 0)
  FirstFrame = 3,        // first frame, after reset(), or after set_config(); also the frame after
                         // that while no tracked tag has a known velocity yet
  SizeChanged = 4,       // image width / height changed
  TimeGap = 5,           // timestamp gap > max_frame_gap_us
  TimeBackwards = 6,     // timestamp <= previous timestamp
  NoTracks = 7,          // nothing tracked
  Interval = 8,          // full_scan_interval reached
  TooManyRois = 9,       // windows > max_rois
  RoiAreaTooLarge = 10,  // windows cover > max_roi_area_fraction of the image
  TagLost = 11,          // a tracked tag was not found in its window: default policy = full scan
                         // on the next frame (mode Full); strict_rerun = same-frame re-run
                         // (mode FallbackFull)
  NotProvable = 12,      // a tracked tag was found but not provably identical to full frame
                         // (e.g. touching its window border); handled like TagLost
};

/// Metadata of the most recent TrackingDetector::detect() call.
struct TrackingFrameInfo {
  TrackingMode mode = TrackingMode::Full;
  TrackingFallback reason = TrackingFallback::None;
  /// Windows searched on this frame, == last_rois().size() (the band is not counted; see
  /// `band`). 0 on Full frames; on FallbackFull frames, those tried.
  uint32_t num_rois = 0;
  /// Index of the rotating band scanned on this frame, or -1.
  int32_t band = -1;
  /// Pixels processed by the detector / image pixels (1.0 for Full; > 1 possible on
  /// FallbackFull frames, which processed the windows and then the full frame).
  float pixel_fraction = 1.0f;
  /// Tags tracked after this frame.
  uint32_t num_tracks = 0;
  /// Tags in the result that were not tracked before this frame.
  uint32_t new_tags = 0;
  /// Frames since the last full-frame scan (0 on a full / fallback frame).
  uint32_t frames_since_full = 0;
  /// Tracked tags (active on the previous frame, predicted in view) not re-found on this frame
  /// (default policy: reported without them, next frame full). 0 on full / fallback frames.
  uint32_t lost_tags = 0;
  /// Enlarged re-search windows run on this frame for lost tags (also in last_rois()).
  uint32_t research_rois = 0;
  /// Wall-clock time of the whole call (windows + band + any re-run), microseconds.
  uint32_t total_us = 0;
};

class TrackingDetector {
 public:
  explicit TrackingDetector(const DetectorConfig& config = {}, const TrackingConfig& tracking = {});
  ~TrackingDetector();
  TrackingDetector(const TrackingDetector&) = delete;
  TrackingDetector& operator=(const TrackingDetector&) = delete;

  /// Replace the detector / tracking configuration. Not thread-safe with a concurrent detect().
  /// Either resets tracking (the next frame is a full scan).
  void set_config(const DetectorConfig& config);
  void set_tracking_config(const TrackingConfig& tracking);
  const DetectorConfig& config() const;
  const TrackingConfig& tracking_config() const;

  /// Detect tags in `image` captured at `timestamp_us` (monotonic, microseconds; e.g. the
  /// sensor timestamp). Same output contract as Detector::detect(): `out` is cleared and filled,
  /// sorted by id then decision margin descending; no heap allocation after warm-up.
  int detect(const ImageU8& image, int64_t timestamp_us, std::vector<Detection>& out);

  /// Forget all tracks; the next frame is a full scan.
  void reset();

  /// Detector timings of the most recent call, summed over everything it ran.
  const DetectorTimings& last_timings() const;
  const TrackingFrameInfo& last_frame_info() const;

  /// Search geometry of the most recent call, for display (e.g. drawn on the dashboard preview):
  /// the windows actually searched (after merging and clamping; full-resolution pixels, half-open
  /// [x0,x1) x [y0,y1), before the internal outward rounding to the 4-px tile grid), excluding the
  /// scan band; the last TrackingFrameInfo::research_rois entries are lost-tag re-search windows. Empty on Full frames; on FallbackFull frames, the windows that were tried before
  /// the full re-run. Valid until the next detect() / set_*() / reset(); no allocation.
  const std::vector<Roi>& last_rois() const;
  /// The rotating scan band searched on the most recent call (full image width); false if none
  /// (Full frames, scan_bands == 0, or a fallback decided before any window ran).
  bool last_band(Roi& band) const;

  DetectorBackend backend() const;
  const char* backend_name() const;

 private:
  struct Impl;
  std::unique_ptr<Impl> impl_;
};

/// Short stable names for logging / the API ("full", "tracked", "fallback_full"; "none",
/// "disabled", "unsupported", "first_frame", "size_changed", "time_gap", "time_backwards",
/// "no_tracks", "interval", "too_many_rois", "roi_area", "tag_lost", "not_provable").
const char* tracking_mode_name(TrackingMode mode);
const char* tracking_fallback_name(TrackingFallback reason);

}  // namespace orion
