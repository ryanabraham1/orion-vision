// Orion Vision robot library — robot-side handle for one Orion camera.
//
//   orion::OrionCamera front{"front"};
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
//
// Object detections (docs/OBJECT_DETECTION.md) come through the same handle:
//
//   for (const auto& frame : front.ReadObjectFrames()) { ... frame.objects ... }
#pragma once

#include <algorithm>
#include <cmath>
#include <cstdint>
#include <functional>
#include <memory>
#include <optional>
#include <string>
#include <string_view>
#include <utility>
#include <vector>


#include "orion/ObjectsPacket.h"
#include "orion/ObservationPacket.h"
#include "orion/OrionObject.h"
#include "orion/WpilibCompat.h"

namespace orion {

/// One AprilTag seen in a frame.
struct OrionTag {
  int id = -1;
  int hamming = 0;
  double decisionMargin = 0;
  Array<geo::Translation2d, 4> corners{kEmptyArray};  ///< raw image pixels
  double areaPx = 0;
  double ambiguity = 0;
  bool usedInPose = false;
  bool inFieldLayout = false;
  std::optional<geo::Transform3d> cameraToTag;  ///< none when it could not be solved (camera not calibrated)
  double reprojErrorPx = 0;
  std::optional<geo::Transform3d> altCameraToTag;
  double altReprojErrorPx = 0;

  /// Straight-line camera-to-tag distance, or NaN if unknown.
  un::meter_t Distance() const {
    return cameraToTag ? cameraToTag->Translation().Norm() : un::meter_t{std::nan("")};
  }
};

/// Everything Orion measured from one camera frame.
struct OrionObservation {
  std::string camera;
  /// Capture time (middle of the exposure) in the robot's FPGA time base.
  un::second_t timestamp{0};
  uint32_t frameSeq = 0;  ///< gaps mean dropped frames
  un::second_t latency{0};  ///< capture-to-publish latency on the coprocessor
  bool timeSynced = false;
  bool poseValid = false;
  bool multiTag = false;
  bool headingConstrained = false;
  bool calibrated = false;
  /// Field-relative robot pose (frame of the selected field layout); meaningful only if poseValid.
  geo::Pose3d robotPose;
  /// The other single-tag solution projected to the floor, if there is one.
  std::optional<geo::Pose2d> altRobotPose2d;
  double reprojErrorPx = 0;
  double ambiguity = 0;  ///< 0 certain … 1 two equally good solutions; 0 for multi-tag
  un::meter_t avgTagDistance{0};
  double tagAreaFraction = 0;
  double stdX = 0, stdY = 0, stdTheta = 0;  ///< suggested std devs: m, m, rad
  /// The std devs and the correlations below are a covariance propagated from the per-corner
  /// uncertainty of the detections (field frame), not the distance heuristic.
  bool covarianceValid = false;
  /// Correlation coefficients (-1..1) of the field-frame pose errors; 0 unless covarianceValid.
  double corrXY = 0, corrXTheta = 0, corrYTheta = 0;
  int tagsUsed = 0;
  double fps = 0;
  std::vector<OrionTag> tags;

  geo::Pose2d RobotPose2d() const { return robotPose.ToPose2d(); }
  /// Suggested measurement standard deviations for AddVisionMeasurement (x m, y m, heading rad).
  Array<double, 3> StdDevs() const { return {stdX, stdY, stdTheta}; }
  /// 3x3 covariance of the planar pose (x m, y m, heading rad) in the field frame, built from the
  /// std devs and correlations: cov(a, b) = corr_ab * std_a * std_b. Diagonal (std devs squared)
  /// when !covarianceValid.
  Matrixd<3, 3> Covariance() const {
    const double s[3] = {stdX, stdY, stdTheta};
    const double c01 = covarianceValid ? corrXY : 0.0, c02 = covarianceValid ? corrXTheta : 0.0,
                 c12 = covarianceValid ? corrYTheta : 0.0;
    const double r[3][3] = {{1, c01, c02}, {c01, 1, c12}, {c02, c12, 1}};
    Matrixd<3, 3> m;
    for (int i = 0; i < 3; ++i)
      for (int j = i; j < 3; ++j) m(i, j) = m(j, i) = r[i][j] * s[i] * s[j];
    return m;
  }
  bool HasTags() const { return !tags.empty(); }

  static OrionObservation From(std::string_view camera, const ObservationPacket& p,
                                  int64_t ntTimestampUs) {
    OrionObservation o;
    o.camera = camera;
    int64_t us = p.captureTimeUs != 0 ? p.captureTimeUs : ntTimestampUs;
    o.timestamp = un::microsecond_t{static_cast<double>(us)};
    o.frameSeq = p.frameSeq;
    o.latency = un::microsecond_t{static_cast<double>(p.latencyUs)};
    o.timeSynced = p.TimeSynced();
    o.poseValid = p.PoseValid();
    o.multiTag = p.MultiTag();
    o.headingConstrained = p.HeadingConstrained();
    o.calibrated = p.Calibrated();
    if (o.poseValid) {
      const double* r = p.robotPose;
      o.robotPose = geo::Pose3d{
          geo::Translation3d{un::meter_t{r[0]}, un::meter_t{r[1]}, un::meter_t{r[2]}},
          geo::Rotation3d{geo::Quaternion{r[3], r[4], r[5], r[6]}}};
      if (!std::isnan(p.altX) && !std::isnan(p.altYaw)) {
        o.altRobotPose2d = geo::Pose2d{un::meter_t{p.altX}, un::meter_t{p.altY},
                                       geo::Rotation2d{un::radian_t{p.altYaw}}};
      }
    }
    o.reprojErrorPx = p.reprojErrorPx;
    o.ambiguity = p.ambiguity;
    o.avgTagDistance = un::meter_t{p.avgTagDistanceM};
    o.tagAreaFraction = p.tagAreaFraction;
    o.stdX = p.stdX;
    o.stdY = p.stdY;
    o.stdTheta = p.stdTheta;
    o.covarianceValid = p.Covariance();
    if (o.covarianceValid) {
      o.corrXY = Corr(p.corrXY);
      o.corrXTheta = Corr(p.corrXTheta);
      o.corrYTheta = Corr(p.corrYTheta);
    }
    o.tagsUsed = p.numTagsUsed;
    o.fps = p.fps;
    o.tags.reserve(p.tags.size());
    for (const PacketTag& t : p.tags) {
      OrionTag tag;
      tag.id = t.id;
      tag.hamming = t.hamming;
      tag.decisionMargin = t.decisionMargin;
      for (int i = 0; i < 4; ++i) {
        tag.corners[i] = geo::Translation2d{un::meter_t{t.corners[2 * i]},
                                            un::meter_t{t.corners[2 * i + 1]}};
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
  static double Corr(int16_t v) { return std::clamp(v / 32767.0, -1.0, 1.0); }
  static std::optional<geo::Transform3d> ToTransform(const float* v) {
    if (std::isnan(v[0]) || std::isnan(v[3])) return std::nullopt;
    // oriond sends a tag it could not solve (e.g. no calibration) with a zero translation.
    if (v[0] == 0 && v[1] == 0 && v[2] == 0) return std::nullopt;
    return geo::Transform3d{
        geo::Translation3d{un::meter_t{v[0]}, un::meter_t{v[1]}, un::meter_t{v[2]}},
        geo::Rotation3d{geo::Quaternion{v[3], v[4], v[5], v[6]}}};
  }
};

class OrionCamera {
 public:
  using Filter = std::function<bool(const OrionObservation&)>;

  /// Default acceptance test: valid pose, synchronised clock, calibrated camera.
  static bool DefaultFilter(const OrionObservation& o) {
    return o.poseValid && o.timeSynced && o.calibrated;
  }

  explicit OrionCamera(std::string_view name)
      : OrionCamera{ntc::NetworkTableInstance::GetDefault(), name} {}

  OrionCamera(ntc::NetworkTableInstance inst, std::string_view name) : m_name{name} {
    auto table = inst.GetTable("orion")->GetSubTable(name);
    m_table = table;
    m_observationSub = table->GetRawTopic("observation")
                           .Subscribe("orion.obs.v1", {},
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
  void SetRobotToCamera(const geo::Transform3d& robotToCamera) {
    const auto& q = robotToCamera.Rotation().GetQuaternion();
    double v[7] = {robotToCamera.X().value(), robotToCamera.Y().value(),
                   robotToCamera.Z().value(), q.W(), q.X(), q.Y(), q.Z()};
    m_robotToCameraPub.Set(v);
  }

  /// Limits how many frames per second the coprocessor processes for this camera, e.g. to give
  /// the other cameras more of its CPU; 0 = no limit. Limits below 1 fps count as 1.
  void SetFpsLimit(double fps) {
    if (!std::isfinite(fps) || fps < 0) fps = 0;
    if (fps == m_fpsLimit) return;
    // Published only once robot code uses it: a camera nobody limits needs no topic.
    if (!m_fpsLimitPub) m_fpsLimitPub = m_table->GetDoubleTopic("fps_limit").Publish();
    m_fpsLimit = fps;
    m_rateChangeUs = NowMicros();
    m_fpsLimitPub.Set(fps);
  }
  double GetFpsLimit() const { return m_fpsLimit; }

  /// Pauses (false) or resumes (true) processing on the coprocessor. The camera itself keeps
  /// running, so frames are back within a few frame times. Every camera starts enabled, also
  /// after a restart of the robot code.
  void SetEnabled(bool enabled) {
    if (enabled == m_enabled) return;
    if (!m_enabledPub) m_enabledPub = m_table->GetBooleanTopic("enabled").Publish();
    m_enabled = enabled;
    m_rateChangeUs = NowMicros();
    m_enabledPub.Set(enabled);
  }
  bool IsEnabled() const { return m_enabled; }

  /// Replaces the acceptance filter used by ReadObservations().
  void SetFilter(Filter filter) { m_filter = std::move(filter); }

  /// Every accepted observation received since the previous call, oldest first. Call exactly
  /// once per robot loop.
  std::vector<OrionObservation> ReadObservations() {
    std::vector<OrionObservation> all = ReadAll();
    std::vector<OrionObservation> out;
    out.reserve(all.size());
    for (auto& o : all) {
      if (m_filter(o)) out.push_back(std::move(o));
    }
    return out;
  }

  /// Every frame received since the previous call, including frames with no tags or no valid
  /// pose. Use either this or ReadObservations(), not both — they share a queue.
  std::vector<OrionObservation> ReadAll() {
    std::vector<OrionObservation> out;
    for (const auto& raw : m_observationSub.ReadQueue()) {
      auto packet = ObservationPacket::Decode(raw.value);
      if (!packet) {
        ++m_malformedPackets;
        continue;
      }
      // Frames skipped on request are not lost ones.
      const bool full = m_enabled && m_fpsLimit == 0 && (m_rateChangeUs == 0 || NowMicros() - m_rateChangeUs > 500'000);
      if (m_haveSeq && full && packet->frameSeq > m_lastFrameSeq + 1) {
        m_droppedFrames += packet->frameSeq - m_lastFrameSeq - 1;
      }
      m_lastFrameSeq = packet->frameSeq;
      m_haveSeq = true;
      out.push_back(OrionObservation::From(m_name, *packet, MicrosFromNt(raw.time)));
    }
    if (!out.empty()) m_latest = out.back();
    return out;
  }

  /// The most recent frame seen by a read call (may have no pose).
  const std::optional<OrionObservation>& GetLatest() const { return m_latest; }

  /// Every object-detection frame received since the previous call, oldest first, including
  /// frames in which nothing was detected (so robot code can tell "nothing there" from "no
  /// data"). Call once per robot loop. Frames are not filtered: check `timeSynced` before using
  /// a timestamp and `PositionValid()` before using a position.
  ///
  /// The first call subscribes to the object topics (see EnsureObjectSubscriptions), so it
  /// returns nothing; frames arrive from the next loop on.
  std::vector<OrionObjectFrame> ReadObjectFrames() {
    EnsureObjectSubscriptions();
    std::vector<OrionObjectFrame> out;
    auto queue = m_objectsSub.ReadQueue();
    if (queue.empty()) return out;
    RefreshObjectClasses();
    out.reserve(queue.size());
    for (const auto& raw : queue) {
      auto packet = ObjectsPacket::Decode(raw.value);
      if (!packet) {
        ++m_malformedObjectPackets;
        continue;
      }
      out.push_back(OrionObjectFrame::From(m_name, *packet, MicrosFromNt(raw.time), m_objectClasses));
    }
    if (!out.empty()) m_latestObjects = out.back();
    return out;
  }

  /// The most recent frame returned by ReadObjectFrames() (may hold no objects).
  const std::optional<OrionObjectFrame>& GetLatestObjectFrame() const { return m_latestObjects; }

  /// Labels of the object-detection model running on this camera, index = class id. Empty until
  /// the coprocessor has published them (or while object detection is off).
  const std::vector<std::string>& GetObjectClasses() {
    EnsureObjectSubscriptions();
    RefreshObjectClasses();
    return m_objectClasses;
  }

  /// Object packets that failed to decode (non-zero means a library/daemon version mismatch).
  uint64_t GetMalformedObjectPackets() const { return m_malformedObjectPackets; }

  /// True while frames arrive: the coprocessor reports the camera as working and the newest frame
  /// is at most 0.5 s old (three frame times when SetFpsLimit is lower than that). So it also turns
  /// false when the coprocessor loses power or its network cable, which NetworkTables does not
  /// report. False while paused with SetEnabled(false).
  bool IsConnected() const { return m_enabled && m_connectedSub.Get() && Fresh(); }

  /// True when the newest frame carries a time synchronised with the robot. False: the
  /// coprocessor cannot reach the time server yet, and ReadObservations() returns nothing.
  bool IsTimeSynced() const {
    const auto newest = m_observationSub.GetAtomic();
    return newest.value.size() >= 2 && (newest.value[1] & ObservationPacket::kFlagTimeSynced);
  }
  /// Frames per second the coprocessor is processing.
  double GetFps() const { return m_fpsSub.Get(); }
  /// Capture-to-publish latency reported by the coprocessor.
  un::millisecond_t GetLatency() const { return un::millisecond_t{m_latencySub.Get()}; }
  /// Frames that were captured but never reached robot code.
  uint64_t GetDroppedFrames() const { return m_droppedFrames; }
  /// Packets that failed to decode (non-zero means a library/daemon version mismatch).
  uint64_t GetMalformedPackets() const { return m_malformedPackets; }

 private:
  bool Fresh() const {
    const auto newest = m_observationSub.GetAtomic();
    if (newest.value.size() < 2) return false;
    const int64_t now = NowMicros();
    const int64_t timeout = m_fpsLimit > 0 ? std::max<int64_t>(500'000, int64_t(3e6 / std::max(1.0, m_fpsLimit))) : 500'000;
    if (newest.time != m_newestTime) {
      m_newestTime = newest.time;
      m_newestSeenUs = now;
    }
    // Stamped in robot time: the age is known. Otherwise only that it changed since the last call.
    if (newest.value[1] & ObservationPacket::kFlagTimeSynced) return now - MicrosFromNt(newest.time) <= timeout;
    return now - m_newestSeenUs <= timeout;
  }

  // The object topics are subscribed on first use, not in the constructor. A subscription with
  // sendAll and a 40-value poll queue makes ntcore copy and keep every published packet (up to
  // 4.7 kB each at 64 objects) until somebody reads the queue; a team that runs object detection
  // for the dashboard only, or not at all, should not pay for that on the robot. The price of
  // being lazy is that the first ReadObjectFrames() call returns nothing.
  void EnsureObjectSubscriptions() {
    if (m_objectsSubscribed) return;
    m_objectsSubscribed = true;
    m_objectsSub = m_table->GetRawTopic("objects")
                       .Subscribe("orion.objects.v1", {},
                                  {.pollStorage = 40,
                                   .periodic = 0.005,
                                   .sendAll = true,
                                   .keepDuplicates = true});
    m_objectClassesSub = m_table->GetStringArrayTopic("object_classes").Subscribe({});
  }

  // The labels change only when another model is selected: re-read them only then.
  void RefreshObjectClasses() {
    const int64_t change = m_objectClassesSub.GetLastChange();
    if (change == m_objectClassesChange) return;
    m_objectClassesChange = change;
    m_objectClasses = m_objectClassesSub.Get();
  }

  std::string m_name;
  std::shared_ptr<ntc::NetworkTable> m_table;
  ntc::RawSubscriber m_observationSub;
  ntc::RawSubscriber m_objectsSub;
  ntc::StringArraySubscriber m_objectClassesSub;
  bool m_objectsSubscribed = false;
  int64_t m_objectClassesChange = 0;
  std::vector<std::string> m_objectClasses;
  std::optional<OrionObjectFrame> m_latestObjects;
  uint64_t m_malformedObjectPackets = 0;
  ntc::BooleanSubscriber m_connectedSub;
  ntc::DoubleSubscriber m_fpsSub;
  ntc::DoubleSubscriber m_latencySub;
  ntc::DoubleArrayPublisher m_robotToCameraPub;
  ntc::DoublePublisher m_fpsLimitPub;
  ntc::BooleanPublisher m_enabledPub;
  double m_fpsLimit = 0;
  bool m_enabled = true;
  int64_t m_rateChangeUs = 0;            // last SetFpsLimit / SetEnabled
  mutable int64_t m_newestTime = 0;      // timestamp of the newest packet IsConnected() saw ...
  mutable int64_t m_newestSeenUs = 0;    // ... and when it first saw it
  Filter m_filter = DefaultFilter;
  std::optional<OrionObservation> m_latest;
  uint32_t m_lastFrameSeq = 0;
  bool m_haveSeq = false;
  uint64_t m_droppedFrames = 0;
  uint64_t m_malformedPackets = 0;
};

}  // namespace orion
