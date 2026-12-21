// Parse "key=value" overrides into a DetectorConfig (shared by eval / bench / tests).
#pragma once

#include <algorithm>
#include <cstdlib>
#include <cstring>
#include <string>

#include "orion/detector.h"
#include "orion/tracking.h"

namespace orion::tools {

inline bool apply_one_opt(DetectorConfig& c, const std::string& kv) {
  const auto eq = kv.find('=');
  if (eq == std::string::npos) return false;
  const std::string k = kv.substr(0, eq), v = kv.substr(eq + 1);
  const double d = std::atof(v.c_str());
  if (k == "backend") c.backend = v == "reference" ? DetectorBackend::Reference : v == "fast" ? DetectorBackend::Fast : DetectorBackend::Default;
  else if (k == "threads") c.threads = static_cast<int>(d);
  else if (k == "decimate") c.quad_decimate = static_cast<float>(d);
  else if (k == "sigma") c.quad_sigma = static_cast<float>(d);
  else if (k == "refine") c.refine_edges = d != 0;
  else if (k == "fast_quads") c.fast_quads = d != 0;
  else if (k == "pattern_fit") c.pattern_fit = d != 0;
  else if (k == "subpixel") c.subpixel_refine = d != 0;
  else if (k == "sharpening") c.decode_sharpening = static_cast<float>(d);
  else if (k == "max_hamming") c.max_hamming = static_cast<int>(d);
  else if (k == "min_margin") c.min_decision_margin = static_cast<float>(d);
  else if (k == "min_side") c.min_tag_side_px = static_cast<float>(d);
  else if (k == "min_wb_diff") c.min_white_black_diff = static_cast<int>(d);
  else if (k == "min_cluster") c.min_cluster_pixels = static_cast<int>(d);
  else if (k == "max_nmaxima") c.max_nmaxima = static_cast<int>(d);
  else if (k == "critical_angle") c.critical_angle_deg = static_cast<float>(d);
  else if (k == "max_mse") c.max_line_fit_mse = static_cast<float>(d);
  else if (k == "contrast_floor") c.contrast_floor_from_margin = d != 0;
  else if (k == "max_aspect") c.max_cluster_aspect = static_cast<float>(d);
  else if (k == "family") c.family = v == "16h5" ? TagFamily::Tag16h5 : v == "25h9" ? TagFamily::Tag25h9 : TagFamily::Tag36h11;
  else return false;
  return true;
}

/// One or more comma-separated key=value pairs.
inline bool apply_opt(DetectorConfig& c, const std::string& list) {
  size_t pos = 0;
  while (pos <= list.size()) {
    const size_t comma = std::min(list.find(',', pos), list.size());
    if (!apply_one_opt(c, list.substr(pos, comma - pos))) return false;
    pos = comma + 1;
  }
  return true;
}

/// Tracking options: enabled interval bands overlap roi_margin vel_margin min_roi max_rois
/// max_area max_work strict lost_search max_gap_us max_missed (comma-separated key=value).
inline bool apply_tracking_opt(TrackingConfig& c, const std::string& list) {
  size_t pos = 0;
  while (pos <= list.size()) {
    const size_t comma = std::min(list.find(',', pos), list.size());
    const std::string kv = list.substr(pos, comma - pos);
    const auto eq = kv.find('=');
    if (eq == std::string::npos) return false;
    const std::string k = kv.substr(0, eq);
    const double d = std::atof(kv.c_str() + eq + 1);
    if (k == "enabled") c.enabled = d != 0;
    else if (k == "interval") c.full_scan_interval = static_cast<int>(d);
    else if (k == "bands") c.scan_bands = static_cast<int>(d);
    else if (k == "overlap") c.band_overlap_px = static_cast<int>(d);
    else if (k == "roi_margin") c.roi_margin = static_cast<float>(d);
    else if (k == "vel_margin") c.velocity_margin = static_cast<float>(d);
    else if (k == "min_roi") c.min_roi_px = static_cast<float>(d);
    else if (k == "max_rois") c.max_rois = static_cast<int>(d);
    else if (k == "max_area") c.max_roi_area_fraction = static_cast<float>(d);
    else if (k == "max_work") c.max_frame_work = static_cast<float>(d);
    else if (k == "strict") c.strict_rerun = d != 0;
    else if (k == "lost_search") c.lost_search_px = static_cast<float>(d);
    else if (k == "max_gap_us") c.max_frame_gap_us = static_cast<int64_t>(d);
    else if (k == "max_missed") c.max_missed_frames = static_cast<int>(d);
    else if (k == "use_hints") c.use_hints = d != 0;
    else if (k == "hint_motion_margin") c.hint_motion_margin = static_cast<float>(d);
    else if (k == "max_hint_work") c.max_hint_work = static_cast<float>(d);
    else if (k == "hinted_bands") c.hinted_scan_bands = static_cast<int>(d);
    else if (k == "hint_suspend") c.hint_suspend_frames = static_cast<int>(d);
    else if (k == "trust_hints") c.trust_hints = d != 0;
    else if (k == "trust_interval") c.trusted_full_scan_interval = static_cast<int>(d);
    else if (k == "trust_suspend") c.trust_suspend_frames = static_cast<int>(d);
    else return false;
    pos = comma + 1;
  }
  return true;
}

}  // namespace orion::tools
