// Parse "key=value" overrides into a DetectorConfig (shared by eval / bench / tests).
#pragma once

#include <algorithm>
#include <cstdlib>
#include <cstring>
#include <string>

#include "hyperion/detector.h"

namespace hyperion::tools {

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

}  // namespace hyperion::tools
