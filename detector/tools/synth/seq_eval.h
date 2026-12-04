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
  // Map-guided hints (HintSpec mode != none): sums over frames of the TrackingFrameInfo fields.
  double hints_sum = 0, hinted_tracks_sum = 0, hint_rois_sum = 0, hint_residual_sum = 0;
  int hint_residual_n = 0;
  int hint_new_tags = 0, confirmed_frames = 0, suspended_frames = 0;
  // Map-trusted mode: frames run trusted, frames on which trust was broken (by TrustBreak), and
  // full-frame tags missing from a trusted frame's result, split by whether the tag had a hint.
  int trusted_frames = 0, trust_breaks[4] = {};
  int trusted_missed_hinted = 0, trusted_missed_unhinted = 0;
  int unhinted_unseen_max = 0;  // longest run of frames an unhinted tag stayed unreported
  void add(const SeqStats& o);
};

/// Render the sequence and run Detector (full frame) and TrackingDetector side by side.
void eval_sequence(const SequenceSpec& spec, const DetectorConfig& cfg, const TrackingConfig& tc, SeqStats& st,
                   const HintSpec& hints = {});

/// Bit-identical detections (all fields).
bool same_detection(const Detection& a, const Detection& b);

}  // namespace orion::synth
