// Temporal tracking vs per-frame full detection on one synthetic sequence (orion-eval --sequence
// and tests/test_tracking.cpp). The full-frame result of the same detector config is the ground
// truth for every frame.
#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include "orion/detector.h"
#include "orion/tracking.h"
#include "sequence.h"

namespace orion::synth {

struct SeqStats {
  int frames = 0;
  int mode_count[3] = {};       // TrackingMode
  int reason_count[13] = {};    // TrackingFallback
  // (a) a tag reported on the previous frame (tracked) and found by the full frame now, but
  //     missing from the tracked result. Must be 0.
  int tracked_lost = 0;
  // (b) a tracked-result detection that is not bit-identical to a full-frame detection. Must be 0.
  int not_identical = 0;
  int full_tags = 0;      // sum over frames of full-frame detections
  int both_tags = 0;      // ... also in the tracked result (identical)
  // New-tag episodes (a tag appearing in the full-frame result): frames until the tracked result
  // has it; episodes that ended before it was found.
  std::vector<int> delays;
  int never_found = 0;
  std::vector<int> never_found_len;
  // TagLost / NotProvable re-runs where a previously reported tag is indeed absent from the
  // full-frame result (genuine disappearance) vs where all were present (window too small).
  int lost_genuine = 0, lost_window = 0;
  // ... of lost_window: some previously reported tag's full-frame quad (+40 px exactness pad) is not
  // inside any searched window / band (prediction too short), vs all inside (provability).
  int lost_outside = 0, lost_inside = 0;
  double pixel_fraction_sum = 0;
  double rois_sum = 0;
  std::vector<double> full_us, track_us;  // per frame (informational; eval runs jobs in parallel)
  std::vector<uint8_t> modes;             // per frame
  std::vector<std::string> notes;         // first violations, human readable
  std::vector<std::string> diag;          // first lost_outside cases (diagnostic only)
  void add(const SeqStats& o);
};

/// Render the sequence and run Detector (full frame) and TrackingDetector side by side.
void eval_sequence(const SequenceSpec& spec, const DetectorConfig& cfg, const TrackingConfig& tc, SeqStats& st);

/// Bit-identical detections (all fields).
bool same_detection(const Detection& a, const Detection& b);

}  // namespace orion::synth
