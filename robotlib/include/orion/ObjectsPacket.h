// Orion Vision robot library — decoder for the `orion.objects.v1` packet (docs/NT_SCHEMA.md).
// Standard C++ only (no WPILib), so it can be unit tested anywhere.
#pragma once

#include <cstddef>
#include <cstdint>
#include <cstring>
#include <optional>
#include <span>
#include <vector>

namespace orion {

/// One object as it appears on the wire. Fields that are not valid are NaN (n* without
/// kObjectFlagBearingValid; r* and rangeStdM without kObjectFlagPositionValid).
struct PacketObject {
  int classId = 0;
  uint8_t flags = 0;
  uint32_t trackId = 0;
  float confidence = 0;
  float x1 = 0, y1 = 0, x2 = 0, y2 = 0;  // bounding box, raw image pixels
  float ncx = 0, ncy = 0;  // box centre, undistorted normalized image coordinates
  float nx1 = 0, ny1 = 0;  // x of the left-edge midpoint, y of the top-edge midpoint
  float nx2 = 0, ny2 = 0;  // x of the right-edge midpoint, y of the bottom-edge midpoint
  float rx = 0, ry = 0, rz = 0;  // robot → object, metres
  float rangeStdM = 0;
  int ageFrames = 0;
};

struct ObjectsPacket {
  static constexpr int kVersion = 1;
  static constexpr size_t kHeaderBytes = 72;
  static constexpr size_t kObjectBytes = 72;

  static constexpr uint8_t kFlagTimeSynced = 1;
  static constexpr uint8_t kFlagCalibrated = 1 << 1;

  static constexpr uint8_t kObjectFlagBearingValid = 1;
  static constexpr uint8_t kObjectFlagPositionValid = 1 << 1;
  static constexpr uint8_t kObjectFlagClipped = 1 << 2;
  static constexpr uint8_t kObjectFlagGround = 1 << 3;
  static constexpr uint8_t kObjectFlagSize = 1 << 4;
  static constexpr uint8_t kObjectFlagFloorContact = 1 << 5;

  uint8_t flags = 0;
  uint32_t frameSeq = 0;
  int64_t captureTimeUs = 0;
  uint32_t latencyUs = 0;
  uint32_t inferenceUs = 0;
  int imageWidth = 0;
  int imageHeight = 0;
  float fps = 0;
  float focalPx = 0;  // (fx + fy) / 2; 0 when not calibrated
  float robotToCamera[7] = {};  // x y z qw qx qy qz
  uint32_t modelHash = 0;

  std::vector<PacketObject> objects;  // sorted by confidence, highest first

  bool TimeSynced() const { return flags & kFlagTimeSynced; }
  bool Calibrated() const { return flags & kFlagCalibrated; }

  /// Decodes a packet; returns nullopt if it is malformed or of an unknown version.
  static std::optional<ObjectsPacket> Decode(std::span<const uint8_t> data) {
    if (data.size() < kHeaderBytes || data[0] != kVersion) {
      return std::nullopt;
    }
    Reader r{data.data()};
    r.Skip(1);
    ObjectsPacket p;
    p.flags = r.Get<uint8_t>();
    size_t numObjects = r.Get<uint16_t>();
    if (data.size() != kHeaderBytes + kObjectBytes * numObjects) {
      return std::nullopt;
    }
    p.frameSeq = r.Get<uint32_t>();
    p.captureTimeUs = r.Get<int64_t>();
    p.latencyUs = r.Get<uint32_t>();
    p.inferenceUs = r.Get<uint32_t>();
    p.imageWidth = r.Get<uint16_t>();
    p.imageHeight = r.Get<uint16_t>();
    p.fps = r.Get<float>();
    p.focalPx = r.Get<float>();
    for (float& v : p.robotToCamera) v = r.Get<float>();
    p.modelHash = r.Get<uint32_t>();
    r.Skip(4);

    p.objects.resize(numObjects);
    for (PacketObject& o : p.objects) {
      o.classId = r.Get<uint16_t>();
      o.flags = r.Get<uint8_t>();
      r.Skip(1);
      o.trackId = r.Get<uint32_t>();
      o.confidence = r.Get<float>();
      o.x1 = r.Get<float>();
      o.y1 = r.Get<float>();
      o.x2 = r.Get<float>();
      o.y2 = r.Get<float>();
      o.ncx = r.Get<float>();
      o.ncy = r.Get<float>();
      o.nx1 = r.Get<float>();
      o.ny1 = r.Get<float>();
      o.nx2 = r.Get<float>();
      o.ny2 = r.Get<float>();
      o.rx = r.Get<float>();
      o.ry = r.Get<float>();
      o.rz = r.Get<float>();
      o.rangeStdM = r.Get<float>();
      o.ageFrames = r.Get<uint16_t>();
      r.Skip(2);
    }
    return p;
  }

 private:
  // The wire format is little-endian; so are the roboRIO, SystemCore and every desktop target.
  struct Reader {
    const uint8_t* p;
    template <typename T>
    T Get() {
      T v;
      std::memcpy(&v, p, sizeof(T));
      p += sizeof(T);
      return v;
    }
    void Skip(size_t n) { p += n; }
  };
};

}  // namespace orion
