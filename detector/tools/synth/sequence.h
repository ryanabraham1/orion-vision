// Synthetic camera-motion sequences for temporal tracking evaluation (orion-eval --sequence,
// orion-bench --tracking). Deterministic and portable: frame i of a sequence is a pure function of
// (spec, i), rendered with the portable renderer (prng.h, detmath).
//
// World: tags on a ring around the start position (2-8 m, facing the robot +-50 deg, pitched
// +-15 deg), static FRC-like background on a 360 deg panorama at 8 m (pans with yaw, parallax
// with sideways translation). The camera (pinhole, 70 deg hfov, 60 fps) follows a motion profile:
//   drive  : sideways / forward driving up to 4 m/s, gentle yaw (<= 60 deg/s)
//   spin   : yaw rate up to 720 deg/s (out and back), slow translation
//   mixed  : 3 m/s driving + 450 deg/s yaw with different phases + vertical bumps (2 frames)
//   static : no motion
// Motion blur from the camera motion during a 1 ms exposure (14 px at 720 deg/s), sensor noise,
// and (in about half the sequences) an occluder (robot / pole) sweeping across the image.
#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include "synth.h"

namespace orion::synth {

struct SequenceSpec {
  std::string scene = "typical";  // typical (light clutter) | clutter (heavy clutter, more tags)
  std::string motion = "mixed";   // drive | spin | mixed | static
  uint64_t seed = 1;
  int frames = 120;
  double fps = 60.0;
  int width = 1600, height = 1200;
  double exposure_s = 0.001;
};

class SequenceRenderer {
 public:
  explicit SequenceRenderer(const SequenceSpec& spec);
  int frames() const { return spec_.frames; }
  const SequenceSpec& spec() const { return spec_; }
  /// Capture timestamp of frame i (microseconds, starting at 1 s).
  int64_t timestamp_us(int i) const;
  /// Render frame i (any order). `gt` (optional) receives the rendered tags.
  void render(int i, Gray8& out, std::vector<TagGT>* gt = nullptr) const;

 private:
  struct CamState {
    double x = 0, z = 0, yaw = 0;  // position (m), yaw (rad)
    double yaw_rate = 0, vx = 0;   // for motion blur
    double jitter = 0;             // vertical image shift (px)
  };
  SequenceSpec spec_;
  Camera cam_;
  ImageF pano_;
  int pano_margin_ = 48;
  std::vector<TagSpec> tags_;  // poses in WORLD coordinates
  std::vector<CamState> traj_;
  bool occluder_ = false;
  double occ_x0_ = 0, occ_v_ = 0, occ_w_ = 0;
  float occ_val_ = 0.1f;
  double gain_ = 1, gamma_ = 1.3;
};

}  // namespace orion::synth
