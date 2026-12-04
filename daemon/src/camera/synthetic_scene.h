// Synthetic scene: renders FRC tags from a field layout through a distorted pinhole camera
// mounted on a robot that follows a known path. Used by the synthetic: source and by tests.
#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include "orion/detector.h"
#include "pose/camera_model.h"
#include "pose/field_layout.h"
#include "pose/geometry.h"

namespace orion {

struct SceneParams {
  std::string scene = "field";    // field | static | far | empty | sweep | clutter
  int width = 1600, height = 1200;
  int frames = 120;               // loop length (frames)
  double noise_sigma = 2.0;
  double tag_size_m = 0.1651;
  TagFamily family = TagFamily::Tag36h11;
  int supersample = 4;            // per axis
  uint32_t seed = 1;
};

/// Ground-truth camera intrinsics used by the synthetic camera for a given resolution.
CameraModel synthetic_camera_model(int width, int height);

/// Ground-truth robot pose (WPILib field frame) at loop index k (0 <= k < frames).
Pose3 synthetic_robot_pose(const SceneParams& p, int k);

/// Render one 8-bit gray frame (stride = width) of the scene seen by a camera at
/// `field_T_camera` (WPILib camera frame).
void render_scene(const SceneParams& p, const CameraModel& cam, const FieldLayout& layout,
                  const Pose3& field_T_camera, int frame_index, std::vector<uint8_t>& out,
                  const std::vector<uint8_t>& background);

std::vector<uint8_t> make_background(int width, int height, uint32_t seed);
/// Background for a scene: make_background(), plus dense distractors for "clutter".
std::vector<uint8_t> make_scene_background(const SceneParams& p);

/// Render a single tag in front of the camera (for unit tests): tag at `cam_T_tag` (WPILib).
void render_single_tag(int id, double tag_size, const CameraModel& cam, const Pose3& cam_T_tag,
                       std::vector<uint8_t>& out, int supersample = 4);

}  // namespace orion
