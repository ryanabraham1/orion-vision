// Detection-vs-ground-truth matching and per-bucket metrics.
#pragma once

#include <map>
#include <string>
#include <vector>

#include "dataset.h"

namespace hyperion::synth {

struct FrameResult {
  // Per GT tag: index of the matching detection or -1; corner errors (px) when matched.
  std::vector<int> gt_match;
  std::vector<std::array<double, 4>> gt_err;
  int false_pos = 0;   // detections not on any GT tag (or duplicates)
  int wrong_id = 0;    // detections on a GT tag with a different id
  double detect_us = 0;
};

/// Match detections to GT: a detection belongs to the GT tag whose quad contains its centre.
FrameResult match_frame(const Frame& f, const std::vector<Detection>& dets);

std::string size_bucket(double side_px);
std::string tilt_bucket(double tilt_deg);

struct BucketStats {
  int gt = 0, found = 0, false_pos = 0, wrong_id = 0;
  std::vector<double> err;         // all matched corner errors (own set)
  std::vector<double> err_common;  // corner errors on tags found by both backends being compared
  double recall() const { return gt ? static_cast<double>(found) / gt : 1.0; }
};

struct DatasetStats {
  std::map<std::string, BucketStats> buckets;  // "all", "scenario/x", "lens/x", "size/x", "tilt/x"
  double total_us = 0;
  int frames = 0;
};

/// Accumulate one frame into stats. `other` (optional) is the result of the other backend on the
/// same frame; used to fill err_common.
void accumulate(DatasetStats& s, const Frame& f, const FrameResult& r, const FrameResult* other);

double rmse(const std::vector<double>& e);
double percentile(std::vector<double> e, double p);

}  // namespace hyperion::synth
