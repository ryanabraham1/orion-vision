// Deterministic, seeded synthetic dataset: frame i is a pure function of (seed, i).
#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include "synth.h"

namespace orion::synth {

enum class Scenario : int {
  Clean = 0,
  Noise,
  Defocus,
  Motion,
  LowExposure,
  HighExposure,
  Lighting,     // gradients + specular hot spots
  Clutter,      // heavy FRC-like clutter
  Jpeg,         // MJPEG-like compression
  Occlusion,    // occluders and tags clipped by the image border
  LowContrast,  // dim / washed-out tags (contrast near the detectability limit) + noise
  Count
};
const char* scenario_name(Scenario s);

enum class Lens : int { Pinhole70 = 0, Lens55, Wide100, Count };
const char* lens_name(Lens l);

struct FrameMeta {
  Scenario scenario = Scenario::Clean;
  Lens lens = Lens::Pinhole70;
  int width = 1600, height = 1200;
  int jpeg_quality = 0;
};

struct Frame {
  FrameMeta meta;
  Gray8 img;
  std::vector<TagGT> gt;
};

/// Accuracy dataset frame `index` (scenario cycles through all values, lens/size random).
void generate_dataset_frame(uint64_t seed, int index, Frame& out);
/// Same frame recipe rendered at width x height instead of 1600 x 1200/1304 (lower-resolution
/// calibration sets); tag size classes are capped at 0.45 x the shorter image side.
void generate_dataset_frame(uint64_t seed, int index, Frame& out, int width, int height);

/// Benchmark scenes: "typical" (3-5 mid-size tags, light clutter), "clutter" (heavy clutter,
/// 6-8 tags), "far" (8 small tags), "empty" (FRC-like background, no tags), "noisy" (3-5 tags,
/// dark, grainy, MJPEG-compressed: like a real UVC camera in a dim room).
bool generate_bench_frame(const std::string& scene, uint64_t seed, int index, int width, int height, Frame& out);

/// FRC-like background with clutter on an image of any size (used for sequence panoramas):
/// the bench scenes' background; clutter density per 1600x1200 area: light (15-30 shapes) or
/// heavy (120-200 shapes, as the "clutter" bench scene).
void render_background(ImageF& img, const Camera& cam, std::mt19937_64& r, bool heavy);

/// Text GT file I/O (one header line + one line per tag).
bool write_gt(const char* path, const Frame& f);
bool read_gt(const char* path, Frame& f);

}  // namespace orion::synth
