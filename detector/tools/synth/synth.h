// Hyperion synthetic renderer: supersampled, ground-truth-exact AprilTag scenes.
//
// Pixel convention: OpenCV — pixel (i, j) covers [i-0.5, i+0.5] x [j-0.5, j+0.5], its centre is
// (i, j). Ground-truth corners are exact projections (pinhole + Brown-Conrady distortion) of the
// tag's outer black-border corners. Pixel values are the box-filter (area) average of the
// continuous scene, estimated with up to SxS stratified samples per pixel, so edge positions are
// unbiased; GT error is far below 0.01 px for S >= 8.
#pragma once

#include <array>
#include <cstdint>
#include <random>
#include <vector>

#include "hyperion/detector.h"

namespace hyperion::synth {

struct Camera {
  int width = 1600, height = 1200;
  double fx = 1200, fy = 1200, cx = 799.5, cy = 599.5;
  double k1 = 0, k2 = 0, p1 = 0, p2 = 0, k3 = 0;
  /// Pinhole camera with the given horizontal field of view (degrees), principal point at centre.
  static Camera from_hfov(int w, int h, double hfov_deg);
  bool has_distortion() const { return k1 != 0 || k2 != 0 || p1 != 0 || p2 != 0 || k3 != 0; }
  /// Normalised ideal (x, y) -> distorted pixel.
  void project_normalized(double x, double y, double& u, double& v) const;
  /// Distorted pixel -> normalised ideal (x, y). Newton iteration; returns false if diverged.
  bool unproject(double u, double v, double& x, double& y) const;
};

/// Float image, values nominally in [0, 1] (linear radiance before exposure/gamma).
struct ImageF {
  int width = 0, height = 0;
  std::vector<float> px;
  ImageF() = default;
  ImageF(int w, int h, float v = 0.f) : width(w), height(h), px(static_cast<size_t>(w) * h, v) {}
  float& at(int x, int y) { return px[static_cast<size_t>(y) * width + x]; }
  float at(int x, int y) const { return px[static_cast<size_t>(y) * width + x]; }
};

/// 8-bit image with 64 bytes of tail padding (ImageU8 contract).
struct Gray8 {
  int width = 0, height = 0, stride = 0;
  std::vector<uint8_t> buf;
  Gray8() = default;
  Gray8(int w, int h, int stride_ = 0);
  uint8_t* row(int y) { return buf.data() + static_cast<size_t>(y) * stride; }
  const uint8_t* row(int y) const { return buf.data() + static_cast<size_t>(y) * stride; }
  ImageU8 view() const { return ImageU8{buf.data(), width, height, stride}; }
};

/// Rigid pose of the tag in the camera frame: X_cam = R * X_tag + t. Tag frame: x right, y down,
/// z into the tag (so the camera looks at the tag's front when z_cam of the normal is negative).
struct Pose {
  std::array<double, 9> R{1, 0, 0, 0, 1, 0, 0, 0, 1};
  std::array<double, 3> t{0, 0, 1};
  /// Build from roll/pitch/yaw-ish parameters: tilt about an axis in the tag plane at angle
  /// `tilt_axis_deg`, by `tilt_deg`, then in-plane roll `roll_deg`; tag centre at (X, Y, Z).
  static Pose make(double X, double Y, double Z, double tilt_deg, double tilt_axis_deg, double roll_deg);
};

struct TagSpec {
  TagFamily family = TagFamily::Tag36h11;
  int id = 0;
  double size = 0.1651;     // black-border outer side length in metres (FRC 6.5 in)
  double quiet_cells = 1.0; // white quiet-zone width in cells (FRC prints exactly 1 cell)
  float black = 0.08f, white = 0.85f;  // linear reflectance
  Pose pose;
};

struct TagGT {
  TagFamily family = TagFamily::Tag36h11;
  int id = 0;
  double corners[4][2] = {};  // detector order: [0] BL, [1] BR, [2] TR, [3] TL (OpenCV px)
  double side_px = 0;         // shortest projected side
  double tilt_deg = 0;
  bool fully_visible = true;  // all corners and quiet zone inside the image
  bool occluded = false;      // an occluder covers part of the tag
};

/// Render one tag (with its quiet zone) onto `img` with exact area coverage. Returns false if the
/// tag is entirely outside the image or behind the camera. `ss` = max supersampling per axis.
bool render_tag(ImageF& img, const Camera& cam, const TagSpec& tag, TagGT& gt, int ss = 16);

/// Generic planar textured patch renderer: `shade(u, v, value)` returns true and sets value for
/// points inside the patch (tag-plane coordinates in metres), false outside.
template <class Shade>
void render_plane(ImageF& img, const Camera& cam, const Pose& pose, double half_extent, Shade&& shade, int ss);

// ---- 2-D clutter primitives (image space, anti-aliased by supersampling) ---------------------
void fill_polygon(ImageF& img, const std::vector<std::array<double, 2>>& poly, float value, int ss = 4);
void fill_ellipse(ImageF& img, double cx, double cy, double rx, double ry, double angle, float value, int ss = 4);
void add_gaussian_spot(ImageF& img, double cx, double cy, double sigma, float amplitude);

// ---- degradations ---------------------------------------------------------------------------
void gaussian_blur(ImageF& img, double sigma);
void motion_blur(ImageF& img, double length_px, double angle_deg);
/// Convert linear radiance to 8-bit: v = clamp(gain * x)^ (1/gamma) * 255 + noise, rounded.
void to_gray8(const ImageF& img, Gray8& out, double gain, double gamma, double read_noise,
              double shot_noise, std::mt19937_64& rng);
/// JPEG round-trip (libjpeg-turbo) at the given quality, 4:2:0 irrelevant for gray. Returns false
/// if JPEG support is not compiled in.
bool jpeg_roundtrip(Gray8& img, int quality);

bool write_pgm(const char* path, const Gray8& img);
bool read_pgm(const char* path, Gray8& img);

}  // namespace hyperion::synth

#include "synth_impl.h"
