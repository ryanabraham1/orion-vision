// Orion Vision robot library — decoder for the `orion.obs.v1` packet (docs/NT_SCHEMA.md).
// Standard C++ only (no WPILib), so it can be unit tested anywhere.
#pragma once

#include <cstddef>
#include <cstdint>
#include <cstring>
#include <optional>
#include <span>
#include <vector>

namespace orion {

struct PacketTag {
  int id = -1;
  int hamming = 0;
  uint8_t flags = 0;
  float decisionMargin = 0;
  float corners[8] = {};  // x0,y0 … x3,y3, raw image pixels
  float areaPx = 0;
  float ambiguity = 0;
  float best[7] = {};  // camera → tag: x y z qw qx qy qz
  float bestReprojErrorPx = 0;
  float alt[7] = {};
  float altReprojErrorPx = 0;
};

struct ObservationPacket {
  static constexpr int kVersion = 1;
  static constexpr size_t kHeaderBytes = 40;
  static constexpr size_t kPoseBytes = 100;
  static constexpr size_t kTagBytes = 112;

  static constexpr uint8_t kFlagTimeSynced = 1;
  static constexpr uint8_t kFlagPoseValid = 1 << 1;
  static constexpr uint8_t kFlagMultiTag = 1 << 2;
  static constexpr uint8_t kFlagHeadingConstrained = 1 << 3;
  static constexpr uint8_t kFlagCalibrated = 1 << 4;
  /// std_x / std_y / std_theta and the corr_* fields are the measurement covariance propagated
  /// from the per-corner uncertainty (clear: distance heuristic, correlations 0).
  static constexpr uint8_t kFlagCovariance = 1 << 5;
  static constexpr uint8_t kTagFlagUsed = 1;
  static constexpr uint8_t kTagFlagInLayout = 1 << 1;

  uint8_t flags = 0;
  uint32_t frameSeq = 0;
  int64_t captureTimeUs = 0;
  uint32_t latencyUs = 0;
  uint32_t exposureUs = 0;
  int imageWidth = 0;
  int imageHeight = 0;
  float fps = 0;
  /// Correlations of the robot pose errors x 32767 (x-y, x-theta, y-theta); 0 unless
  /// Covariance(). Bytes that were reserved (= 0) before 0.3, so old packets decode as 0.
  int16_t corrXY = 0, corrXTheta = 0, corrYTheta = 0;

  double robotPose[7] = {};  // field → robot: x y z qw qx qy qz
  float reprojErrorPx = 0;
  float ambiguity = 0;
  float avgTagDistanceM = 0;
  float tagAreaFraction = 0;
  float stdX = 0, stdY = 0, stdTheta = 0;
  float altX = 0, altY = 0, altYaw = 0;
  int numTagsUsed = 0;

  std::vector<PacketTag> tags;

  bool TimeSynced() const { return flags & kFlagTimeSynced; }
  bool PoseValid() const { return flags & kFlagPoseValid; }
  bool MultiTag() const { return flags & kFlagMultiTag; }
  bool HeadingConstrained() const { return flags & kFlagHeadingConstrained; }
  bool Calibrated() const { return flags & kFlagCalibrated; }
  bool Covariance() const { return flags & kFlagCovariance; }

  /// Decodes a packet; returns nullopt if it is malformed or of an unknown version.
  static std::optional<ObservationPacket> Decode(std::span<const uint8_t> data) {
    if (data.size() < kHeaderBytes + kPoseBytes || data[0] != kVersion) {
      return std::nullopt;
    }
    Reader r{data.data()};
    r.Skip(1);
    ObservationPacket p;
    p.flags = r.Get<uint8_t>();
    size_t numTags = r.Get<uint16_t>();
    if (data.size() != kHeaderBytes + kPoseBytes + kTagBytes * numTags) {
      return std::nullopt;
    }
    p.frameSeq = r.Get<uint32_t>();
    p.captureTimeUs = r.Get<int64_t>();
    p.latencyUs = r.Get<uint32_t>();
    p.exposureUs = r.Get<uint32_t>();
    p.imageWidth = r.Get<uint16_t>();
    p.imageHeight = r.Get<uint16_t>();
    p.fps = r.Get<float>();
    p.corrXY = r.Get<int16_t>();
    p.corrXTheta = r.Get<int16_t>();
    p.corrYTheta = r.Get<int16_t>();
    r.Skip(2);

    for (double& v : p.robotPose) v = r.Get<double>();
    p.reprojErrorPx = r.Get<float>();
    p.ambiguity = r.Get<float>();
    p.avgTagDistanceM = r.Get<float>();
    p.tagAreaFraction = r.Get<float>();
    p.stdX = r.Get<float>();
    p.stdY = r.Get<float>();
    p.stdTheta = r.Get<float>();
    p.altX = r.Get<float>();
    p.altY = r.Get<float>();
    p.altYaw = r.Get<float>();
    p.numTagsUsed = r.Get<uint16_t>();
    r.Skip(2);

    p.tags.resize(numTags);
    for (PacketTag& t : p.tags) {
      t.id = r.Get<int16_t>();
      t.hamming = r.Get<uint8_t>();
      t.flags = r.Get<uint8_t>();
      t.decisionMargin = r.Get<float>();
      for (float& v : t.corners) v = r.Get<float>();
      t.areaPx = r.Get<float>();
      t.ambiguity = r.Get<float>();
      for (float& v : t.best) v = r.Get<float>();
      t.bestReprojErrorPx = r.Get<float>();
      for (float& v : t.alt) v = r.Get<float>();
      t.altReprojErrorPx = r.Get<float>();
    }
    return p;
  }

  /// Encodes the packet exactly as oriond puts it on the wire (the inverse of Decode). Used by
  /// the simulator (OrionSim.h).
  std::vector<uint8_t> Encode() const {
    std::vector<uint8_t> b;
    b.reserve(kHeaderBytes + kPoseBytes + kTagBytes * tags.size());
    Writer w{b};
    w.Put<uint8_t>(kVersion);
    w.Put<uint8_t>(flags);
    w.Put<uint16_t>(static_cast<uint16_t>(tags.size()));
    w.Put<uint32_t>(frameSeq);
    w.Put<int64_t>(captureTimeUs);
    w.Put<uint32_t>(latencyUs);
    w.Put<uint32_t>(exposureUs);
    w.Put<uint16_t>(static_cast<uint16_t>(imageWidth));
    w.Put<uint16_t>(static_cast<uint16_t>(imageHeight));
    w.Put<float>(fps);
    w.Put<int16_t>(corrXY);
    w.Put<int16_t>(corrXTheta);
    w.Put<int16_t>(corrYTheta);
    w.Put<uint16_t>(0);
    for (double v : robotPose) w.Put<double>(v);
    w.Put<float>(reprojErrorPx);
    w.Put<float>(ambiguity);
    w.Put<float>(avgTagDistanceM);
    w.Put<float>(tagAreaFraction);
    w.Put<float>(stdX);
    w.Put<float>(stdY);
    w.Put<float>(stdTheta);
    w.Put<float>(altX);
    w.Put<float>(altY);
    w.Put<float>(altYaw);
    w.Put<uint16_t>(static_cast<uint16_t>(numTagsUsed));
    w.Put<uint16_t>(0);
    for (const PacketTag& t : tags) {
      w.Put<int16_t>(static_cast<int16_t>(t.id));
      w.Put<uint8_t>(static_cast<uint8_t>(t.hamming));
      w.Put<uint8_t>(t.flags);
      w.Put<float>(t.decisionMargin);
      for (float v : t.corners) w.Put<float>(v);
      w.Put<float>(t.areaPx);
      w.Put<float>(t.ambiguity);
      for (float v : t.best) w.Put<float>(v);
      w.Put<float>(t.bestReprojErrorPx);
      for (float v : t.alt) w.Put<float>(v);
      w.Put<float>(t.altReprojErrorPx);
    }
    return b;
  }

 private:
  struct Writer {
    std::vector<uint8_t>& b;
    template <typename T>
    void Put(T v) {
      uint8_t t[sizeof(T)];
      std::memcpy(t, &v, sizeof(T));
      b.insert(b.end(), t, t + sizeof(T));
    }
  };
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
