// 3D position of a detected object from its bounding box (docs/OBJECT_DETECTION.md "3D position")
// and the `orion.objects.v1` packet (docs/NT_SCHEMA.md). orionlib (C++) and the Java library
// implement the same solve; docs/testdata/objects_v1_golden.json holds the three to each other.
#pragma once

#include <cstddef>
#include <cstdint>
#include <optional>
#include <string>
#include <vector>

#include "pose/geometry.h"

namespace orion::objdet {

enum ObjFlags : uint8_t {
  kObjBearingValid = 1 << 0,
  kObjPositionValid = 1 << 1,
  kObjClipped = 1 << 2,
  kObjGround = 1 << 3,
  kObjSize = 1 << 4,
  kObjFloorContact = 1 << 5,
};
enum ObjHeaderFlags : uint8_t { kObjsTimeSynced = 1 << 0, kObjsCalibrated = 1 << 1 };

/// Real-world size of a class (Model.classes[i]); all optional.
struct ClassGeometry {
  std::optional<double> width_m, height_m, center_height_m;
  bool operator==(const ClassGeometry&) const = default;
};

enum class SolveMode { Auto, Ground, Size, Off };
SolveMode parse_solve_mode(const std::string& s);   // unknown -> Auto

/// Undistorted normalized coordinates of a box (OpenCV optical frame): centre, x of the left /
/// right edge midpoints, y of the top / bottom edge midpoints.
struct BoxNorm {
  double ncx = 0, ncy = 0, nx1 = 0, ny1 = 0, nx2 = 0, ny2 = 0;
};

struct LocateResult {
  uint8_t flags = 0;
  double yaw = 0, elevation = 0;   // radians, valid with kObjBearingValid
  Vec3 robot;                      // robot -> object, valid with kObjPositionValid
  double range_std = 0;            // 1-sigma of the camera -> object distance
};

/// `box`: x1, y1, x2, y2 in image pixels (for the border test). `focal_px` <= 0 = not calibrated
/// (only CLIPPED is set). `r2c`: robot -> camera (WPILib frames).
LocateResult locate(const double box[4], const BoxNorm& n, const ClassGeometry& geom, SolveMode mode, double focal_px,
                    const Pose3& r2c, int image_w, int image_h);

// ---- orion.objects.v1 -------------------------------------------------------------------------

constexpr size_t kObjsHeaderBytes = 72;
constexpr size_t kObjsObjectBytes = 72;
constexpr int kObjsMaxObjects = 64;

struct ObjsHeader {
  uint8_t flags = 0;
  uint32_t frame_seq = 0;
  int64_t capture_time_us = 0;   // server time base
  uint32_t latency_us = 0;
  uint32_t inference_us = 0;
  uint16_t width = 0, height = 0;
  float fps = 0;
  float focal_px = 0;
  float r2c[7] = {0, 0, 0, 1, 0, 0, 0};   // x y z qw qx qy qz
  uint32_t model_hash = 0;
};

struct ObjsObject {
  uint16_t class_id = 0;
  uint8_t flags = 0;
  uint32_t track_id = 0;
  float confidence = 0;
  float x1 = 0, y1 = 0, x2 = 0, y2 = 0;
  float ncx = 0, ncy = 0, nx1 = 0, ny1 = 0, nx2 = 0, ny2 = 0;   // written as NaN without BEARING_VALID
  float rx = 0, ry = 0, rz = 0, range_std = 0;                  // written as NaN without POSITION_VALID
  uint16_t age_frames = 0;
};

/// Serialise (little-endian) into `out` (resized; capacity reused). At most 64 objects.
void build_objects_packet(const ObjsHeader& h, const ObjsObject* objs, int n, std::vector<uint8_t>& out);
/// Strict parse: false for any other length or version.
bool parse_objects_packet(const uint8_t* p, size_t n, ObjsHeader& h, std::vector<ObjsObject>& objs);
/// FNV-1a (32 bit).
uint32_t fnv1a32(const std::string& s);

}  // namespace orion::objdet
