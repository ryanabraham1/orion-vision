// `orion.obs.v1` observation packet (docs/NT_SCHEMA.md), little-endian, fixed layout:
// 40-byte header + 100-byte robot pose block + 112 bytes per tag.
#pragma once

#include <cstddef>
#include <cstdint>
#include <vector>

#include "pose/pose_solver.h"

namespace orion {

constexpr size_t kObsHeaderBytes = 40;
constexpr size_t kObsPoseBytes = 100;
constexpr size_t kObsTagBytes = 112;

enum ObsFlags : uint8_t {
  kObsTimeSynced = 1 << 0,
  kObsPoseValid = 1 << 1,
  kObsMultiTag = 1 << 2,
  kObsHeadingConstrained = 1 << 3,
  kObsCalibrated = 1 << 4,
  kObsCovariance = 1 << 5,   // std_* / corr_* from the propagated covariance (RobotPoseOut::covariance_valid)
};

struct ObsHeader {
  uint8_t flags = 0;
  uint32_t frame_seq = 0;
  int64_t capture_time_us = 0;   // server time base
  uint32_t latency_us = 0;
  uint32_t exposure_us = 0;
  uint16_t width = 0, height = 0;
  float fps = 0;
};

/// Serialise into `out` (resized; capacity reused). Tags are written in the given order — the
/// caller passes them sorted by id. NaN/inf are never written for pose fields: if the robot pose
/// is not valid its block is zeroed (alt fields NaN as specified).
void build_obs_packet(const ObsHeader& h, const RobotPoseOut& robot, const TagIn* tags, const TagOut* tag_out,
                      int n, std::vector<uint8_t>& out);

/// WPILib struct:Pose3d encoding (7 little-endian doubles: x y z qw qx qy qz).
void append_pose3d_struct(std::vector<uint8_t>& out, const Pose3& p);

}  // namespace orion
