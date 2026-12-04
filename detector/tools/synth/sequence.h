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

#include "orion/tracking.h"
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

/// Map-guided hints (TagHint) for a sequence, as the daemon would derive them from the robot's
/// pose estimate and the field layout:
///   none : no hints
///   pose : the true camera pose of frame i, perturbed by a constant position bias (pos_bias_m,
///          random direction), a constant yaw bias (+-yaw_bias_deg) and a per-frame timing error
///          (uniform +-time_jitter_s: the pose is evaluated at a slightly wrong time)
///   gyro : the perturbed pose of the reference frame (the last frame with a detection: vision
///          is the only position source), rotated by the TRUE yaw change since then (gyro)
///   garbage: random junk (off-image, unknown / duplicate ids, non-finite values), per frame
/// Each hint's uncertainty_px is derived from the CLAIMED errors (claim_pos_m, claim_yaw_deg), so
/// an adversarial run (large bias, wrong ids) lies about its accuracy like a bad pose would.
/// Tags just outside the view (within one image width / height) are included.
struct HintSpec {
  std::string mode = "none";  // none | pose | gyro | garbage
  double pos_bias_m = 0.05, yaw_bias_deg = 1.0, time_jitter_s = 0.001;
  double claim_pos_m = 0.05, claim_yaw_deg = 1.0;
  bool wrong_ids = false;  // adversarial: every hint carries another tag's id
  /// > 0: tags whose id is a multiple of this get no hint (a tag that is not in the field layout;
  /// exercises map-trusted mode).
  int unmapped_every = 0;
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
  /// Hints for frame i (see HintSpec). `ref_frame` = frame of the last pose fix (gyro mode; pose
  /// mode ignores it). Deterministic in (spec, hs, i, ref_frame).
  void hints(int i, const HintSpec& hs, int ref_frame, std::vector<TagHint>& out) const;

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
