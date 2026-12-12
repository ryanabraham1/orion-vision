// Image-space track ids: boxes are matched from one result to the next per class, by overlap with
// where the track is predicted to be, so an object keeps its id while the camera keeps seeing it.
// (The field-frame object map across cameras is OrionObjectTracker in the robot libraries.)
#pragma once

#include <cstdint>
#include <vector>

#include "objdet/yolo.h"

namespace orion::objdet {

struct TrackAssignment {
  uint32_t track_id = 0;    // never 0
  uint16_t age_frames = 0;  // results the track has been seen in, saturating
};

class BoxTracker {
 public:
  /// Match `dets` (one result, any order) against the live tracks; out[i] belongs to dets[i].
  void update(const std::vector<Detection>& dets, int64_t t_us, std::vector<TrackAssignment>& out);
  void reset();
  size_t size() const { return tracks_.size(); }

  /// A track that was not matched is kept this long, so a detection that flickers for a few
  /// frames gets its id back.
  int64_t max_coast_us = 400'000;

 private:
  struct Track {
    uint32_t id = 0;
    int cls = 0;
    float x1 = 0, y1 = 0, x2 = 0, y2 = 0;
    float vx = 0, vy = 0;   // centre velocity, px/s
    int64_t t = 0;          // last matched
    uint32_t age = 0;
    bool matched = false;
  };
  struct Pair {
    float score;
    int track, det;
  };
  std::vector<Track> tracks_;
  std::vector<Pair> pairs_;
  std::vector<uint8_t> det_used_;
  uint32_t next_id_ = 1;
};

}  // namespace orion::objdet
