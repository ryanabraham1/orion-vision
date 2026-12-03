// Hyperion Vision robot library — robot-side handle for one Hyperion camera.
//
//   hyperion::HyperionCamera front{"front"};
//
//   // in Periodic():
//   for (const auto& obs : front.ReadObservations()) {
//     poseEstimator.AddVisionMeasurement(obs.RobotPose2d(), obs.timestamp, obs.StdDevs());
//   }
//
// ReadObservations() returns every frame since the last call (nothing is lost between robot
// loops, even at 60 fps) and by default only frames that carry a valid, time-synchronised pose
// from a calibrated camera. Timestamps are capture times (middle of the exposure) in the FPGA
// time base, ready for AddVisionMeasurement.
#pragma once

#include <cmath>
#include <cstdint>
#include <functional>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

#include <frc/geometry/Pose2d.h>
#include <frc/geometry/Pose3d.h>
#include <frc/geometry/Quaternion.h>
#include <frc/geometry/Rotation3d.h>
#include <frc/geometry/Transform3d.h>
#include <frc/geometry/Translation2d.h>
#include <frc/geometry/Translation3d.h>
#include <networktables/BooleanTopic.h>
#include <networktables/DoubleArrayTopic.h>
#include <networktables/DoubleTopic.h>
#include <networktables/NetworkTable.h>
#include <networktables/NetworkTableInstance.h>
#include <networktables/RawTopic.h>
#include <units/angle.h>
#include <units/length.h>
#include <units/time.h>
#include <wpi/array.h>

#include "hyperion/ObservationPacket.h"

namespace hyperion {

/// One AprilTag seen in a frame.
struct HyperionTag {
  int id = -1;
  int hamming = 0;
  double decisionMargin = 0;
  wpi::array<frc::Translation2d, 4> corners{wpi::empty_array};  ///< raw image pixels
  double areaPx = 0;
  double ambiguity = 0;
  bool usedInPose = false;
  bool inFieldLayout = false;
  std::optional<frc::Transform3d> cameraToTag;
  double reprojErrorPx = 0;
  std::optional<frc::Transform3d> altCameraToTag;
  double altReprojErrorPx = 0;

  /// Straight-line camera-to-tag distance, or NaN if unknown.
  units::meter_t Distance() const {
    return cameraToTag ? cameraToTag->Translation().Norm() : units::meter_t{std::nan("")};
  }
};

/// Everything Hyperion measured from one camera frame.
struct HyperionObservation {
  std::string camera;
  /// Capture time (middle of the exposure) in the robot's FPGA time base.
  units::second_t timestamp{0};
  uint32_t frameSeq = 0;  ///< gaps mean dropped frames
  units::second_t latency{0};  ///< capture-to-publish latency on the coprocessor
  bool timeSynced = false;
  bool poseValid = false;
  bool multiTag = false;
  bool headingConstrained = false;
  bool calibrated = false;
  /// Field-relative robot pose (WPILib blue-origin field frame); meaningful only if poseValid.
  frc::Pose3d robotPose;
  /// The other single-tag solution projected to the floor, if there is one.
  std::optional<frc::Pose2d> altRobotPose2d;
  double reprojErrorPx = 0;
  double ambiguity = 0;  ///< 0 certain … 1 two equally good solutions; 0 for multi-tag
  units::meter_t avgTagDistance{0};
  double tagAreaFraction = 0;
  double stdX = 0, stdY = 0, stdTheta = 0;  ///< suggested std devs: m, m, rad
  int tagsUsed = 0;
  double fps = 0;
  std::vector<HyperionTag> tags;

  frc::Pose2d RobotPose2d() const { return robotPose.ToPose2d(); }
  /// Suggested measurement standard deviations for AddVisionMeasurement (x m, y m, heading rad).
  wpi::array<double, 3> StdDevs() const { return {stdX, stdY, stdTheta}; }
  bool HasTags() const { return !tags.empty(); }

  static HyperionObservation From(std::string_view camera, const ObservationPacket& p,
                                  int64_t ntTimestampUs) {
    HyperionObservation o;
    o.camera = camera;
    int64_t us = p.captureTimeUs != 0 ? p.captureTimeUs : ntTimestampUs;
    o.timestamp = units::microsecond_t{static_cast<double>(us)};
    o.frameSeq = p.frameSeq;
    o.latency = units::microsecond_t{static_cast<double>(p.latencyUs)};
    o.timeSynced = p.TimeSynced();
    o.poseValid = p.PoseValid();
    o.multiTag = p.MultiTag();
    o.headingConstrained = p.HeadingConstrained();
    o.calibrated = p.Calibrated();
    if (o.poseValid) {
      const double* r = p.robotPose;
      o.robotPose = frc::Pose3d{
          frc::Translation3d{units::meter_t{r[0]}, units::meter_t{r[1]}, units::meter_t{r[2]}},
          frc::Rotation3d{frc::Quaternion{r[3], r[4], r[5], r[6]}}};
      if (!std::isnan(p.altX) && !std::isnan(p.altYaw)) {
        o.altRobotPose2d = frc::Pose2d{units::meter_t{p.altX}, units::meter_t{p.altY},
                                       frc::Rotation2d{units::radian_t{p.altYaw}}};
      }
    }
    o.reprojErrorPx = p.reprojErrorPx;
    o.ambiguity = p.ambiguity;
    o.avgTagDistance = units::meter_t{p.avgTagDistanceM};
    o.tagAreaFraction = p.tagAreaFraction;
    o.stdX = p.stdX;
    o.stdY = p.stdY;
    o.stdTheta = p.stdTheta;
    o.tagsUsed = p.numTagsUsed;
    o.fps = p.fps;
    o.tags.reserve(p.tags.size());
    for (const PacketTag& t : p.tags) {
      HyperionTag tag;
      tag.id = t.id;
      tag.hamming = t.hamming;
      tag.decisionMargin = t.decisionMargin;
      for (int i = 0; i < 4; ++i) {
        tag.corners[i] = frc::Translation2d{units::meter_t{t.corners[2 * i]},
                                            units::meter_t{t.corners[2 * i + 1]}};
      }
      tag.areaPx = t.areaPx;
      tag.ambiguity = t.ambiguity;
      tag.usedInPose = t.flags & ObservationPacket::kTagFlagUsed;
      tag.inFieldLayout = t.flags & ObservationPacket::kTagFlagInLayout;
      tag.cameraToTag = ToTransform(t.best);
      tag.reprojErrorPx = t.bestReprojErrorPx;
      tag.altCameraToTag = ToTransform(t.alt);
      tag.altReprojErrorPx = t.altReprojErrorPx;
      o.tags.push_back(std::move(tag));
    }
    return o;
  }

 private:
  static std::optional<frc::Transform3d> ToTransform(const float* v) {
    if (std::isnan(v[0]) || std::isnan(v[3])) return std::nullopt;
    return frc::Transform3d{
        frc::Translation3d{units::meter_t{v[0]}, units::meter_t{v[1]}, units::meter_t{v[2]}},
        frc::Rotation3d{frc::Quaternion{v[3], v[4], v[5], v[6]}}};
  }
};

class HyperionCamera {
 public:
  using Filter = std::function<bool(const HyperionObservation&)>;

  /// Default acceptance test: valid pose, synchronised clock, calibrated camera.
  static bool DefaultFilter(const HyperionObservation& o) {
    return o.poseValid && o.timeSynced && o.calibrated;
  }

  explicit HyperionCamera(std::string_view name)
      : HyperionCamera{nt::NetworkTableInstance::GetDefault(), name} {}

  HyperionCamera(nt::NetworkTableInstance inst, std::string_view name) : m_name{name} {
    auto table = inst.GetTable("hyperion")->GetSubTable(name);
    m_observationSub = table->GetRawTopic("observation")
                           .Subscribe("hyperion.obs.v1", {},
                                      {.pollStorage = 40,
                                       .periodic = 0.005,
                                       .sendAll = true,
                                       .keepDuplicates = true});
    m_connectedSub = table->GetBooleanTopic("connected").Subscribe(false);
    m_fpsSub = table->GetDoubleTopic("fps").Subscribe(0.0);
    m_latencySub = table->GetDoubleTopic("latency_ms").Subscribe(0.0);
    m_robotToCameraPub = table->GetDoubleArrayTopic("robot_to_camera").Publish();
  }

  const std::string& GetName() const { return m_name; }

  /// Makes robot code the source of truth for where the camera is mounted (overrides the value
  /// entered in the dashboard). Call once at start-up, or again if the camera is on a mechanism.
  void SetRobotToCamera(const frc::Transform3d& robotToCamera) {
    const auto& q = robotToCamera.Rotation().GetQuaternion();
    double v[7] = {robotToCamera.X().value(), robotToCamera.Y().value(),
                   robotToCamera.Z().value(), q.W(), q.X(), q.Y(), q.Z()};
    m_robotToCameraPub.Set(v);
  }

  /// Replaces the acceptance filter used by ReadObservations().
  void SetFilter(Filter filter) { m_filter = std::move(filter); }

  /// Every accepted observation received since the previous call, oldest first. Call exactly
  /// once per robot loop.
  std::vector<HyperionObservation> ReadObservations() {
    std::vector<HyperionObservation> all = ReadAll();
    std::vector<HyperionObservation> out;
    out.reserve(all.size());
    for (auto& o : all) {
      if (m_filter(o)) out.push_back(std::move(o));
    }
    return out;
  }

  /// Every frame received since the previous call, including frames with no tags or no valid
  /// pose. Use either this or ReadObservations(), not both — they share a queue.
  std::vector<HyperionObservation> ReadAll() {
    std::vector<HyperionObservation> out;
    for (const auto& raw : m_observationSub.ReadQueue()) {
      auto packet = ObservationPacket::Decode(raw.value);
      if (!packet) {
        ++m_malformedPackets;
        continue;
      }
      if (m_haveSeq && packet->frameSeq > m_lastFrameSeq + 1) {
        m_droppedFrames += packet->frameSeq - m_lastFrameSeq - 1;
      }
      m_lastFrameSeq = packet->frameSeq;
      m_haveSeq = true;
      out.push_back(HyperionObservation::From(m_name, *packet, raw.time));
    }
    if (!out.empty()) m_latest = out.back();
    return out;
  }

  /// The most recent frame seen by a read call (may have no pose).
  const std::optional<HyperionObservation>& GetLatest() const { return m_latest; }

  /// True while the coprocessor reports that the camera is delivering frames.
  bool IsConnected() const { return m_connectedSub.Get(); }
  /// Frames per second the coprocessor is processing.
  double GetFps() const { return m_fpsSub.Get(); }
  /// Capture-to-publish latency reported by the coprocessor.
  units::millisecond_t GetLatency() const { return units::millisecond_t{m_latencySub.Get()}; }
  /// Frames that were captured but never reached robot code.
  uint64_t GetDroppedFrames() const { return m_droppedFrames; }
  /// Packets that failed to decode (non-zero means a library/daemon version mismatch).
  uint64_t GetMalformedPackets() const { return m_malformedPackets; }

 private:
  std::string m_name;
  nt::RawSubscriber m_observationSub;
  nt::BooleanSubscriber m_connectedSub;
  nt::DoubleSubscriber m_fpsSub;
  nt::DoubleSubscriber m_latencySub;
  nt::DoubleArrayPublisher m_robotToCameraPub;
  Filter m_filter = DefaultFilter;
  std::optional<HyperionObservation> m_latest;
  uint32_t m_lastFrameSeq = 0;
  bool m_haveSeq = false;
  uint64_t m_droppedFrames = 0;
  uint64_t m_malformedPackets = 0;
};

}  // namespace hyperion
