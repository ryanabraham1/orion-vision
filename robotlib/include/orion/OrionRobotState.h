// Orion Vision robot library — publishes the robot state Orion uses: gyro heading (for
// heading-constrained pose solving), the fused robot pose (to predict where tags appear in the
// image), enabled state and match name (for automatic, log-synced recording). Also starts the
// UDP time server the coprocessor synchronises against.
//
//   orion::OrionRobotState orion;
//
//   // every loop (ideally right where the gyro is sampled). Field-relative heading, not the
//   // raw gyro, and only once it is known (see robotlib/README.md "Heading"):
//   if (headingKnown) orion.SetHeading(estimator.GetEstimatedPosition().Rotation(), yawRate);
//   orion.SetPose(poseEstimator.GetEstimatedPosition(), fieldRelativeSpeeds);
//   orion.SetEnabled(geo::DriverStation::IsEnabled());
//   orion.SetFmsAttached(geo::DriverStation::IsFMSAttached());
#pragma once

#include <cstdint>
#include <memory>
#include <span>
#include <string_view>


#include "orion/OrionTimeServer.h"
#include "orion/WpilibCompat.h"

namespace orion {

class OrionRobotState {
 public:
  OrionRobotState() : OrionRobotState{ntc::NetworkTableInstance::GetDefault()} {}

  /// @param timeServerPort UDP port for the time server; -1 disables it (tests).
  explicit OrionRobotState(ntc::NetworkTableInstance inst,
                              int timeServerPort = OrionTimeServer::kPort)
      : m_inst{inst} {
    auto robot = inst.GetTable("orion")->GetSubTable("robot");
    auto control = inst.GetTable("orion")->GetSubTable("control");
    m_headingPub = robot->GetDoubleArrayTopic("heading").Publish(
        {.periodic = 0.005, .sendAll = true, .keepDuplicates = true});
    m_posePub = robot->GetDoubleArrayTopic("pose").Publish(
        {.periodic = 0.005, .sendAll = true, .keepDuplicates = true});
    m_enabledPub = robot->GetBooleanTopic("enabled").Publish();
    m_matchPub = robot->GetStringTopic("match").Publish();
    m_alliancePub = robot->GetStringTopic("alliance").Publish();
    m_recordPub = control->GetBooleanTopic("record").Publish();
    m_fmsPub = robot->GetBooleanTopic("fms_attached").Publish();
    m_fmsPub.Set(false);
    m_allowedIdsPub = control->GetIntegerArrayTopic("allowed_tag_ids").Publish();
    m_enabledPub.Set(false);
    m_matchPub.Set("");
    m_alliancePub.Set("");
    m_recordPub.Set(false);
    if (timeServerPort >= 0) {
      m_timeServer = std::make_unique<OrionTimeServer>([] { return ntc::Now(); }, timeServerPort);
    }
  }

  /// Publishes the field-relative heading (WPILib blue-origin field frame, as your pose
  /// estimator; not a raw gyro zeroed at boot), timestamped now. Call as close as possible to
  /// the moment the gyro was read, and only once the heading is known: until then Orion uses the
  /// plain single-tag solve.
  void SetHeading(const geo::Rotation2d& yaw, un::radians_per_second_t yawRate) {
    SetHeading(yaw, yawRate, ntc::Now());
  }

  /// Publishes a heading sample taken at a known FPGA time (microseconds). Prefer this when the
  /// gyro reports its sample time: while spinning, stamp error becomes heading error.
  void SetHeading(const geo::Rotation2d& yaw, un::radians_per_second_t yawRate,
                  int64_t timestampMicros) {
    double v[2] = {yaw.Radians().value(), yawRate.value()};
    m_headingPub.Set(v, timestampMicros);
    // ntcore only forwards server-side values every 100 ms unless flushed; a late heading
    // makes the coprocessor drop the heading constraint for that frame.
    m_inst.Flush();
  }

  /// Publishes the robot's fused pose estimate (WPILib blue-origin field frame) and its
  /// FIELD-relative velocity, timestamped now. Orion only uses it to predict where tags will
  /// appear in the next frames (map-guided detection); it never enters the pose solve, so a wrong
  /// pose costs detection time, not accuracy. Publish it every loop next to SetHeading().
  void SetPose(const geo::Pose2d& pose, const ChassisSpeeds& fieldRelativeSpeeds) {
    SetPose(pose, fieldRelativeSpeeds, ntc::Now());
  }

  /// As above, for a robot that is not moving (or whose velocity is unknown): zero velocity.
  void SetPose(const geo::Pose2d& pose) { SetPose(pose, ChassisSpeeds{}, ntc::Now()); }

  /// Publishes a pose estimate valid at a known FPGA time (microseconds), e.g. the timestamp of
  /// the odometry update that produced it. Timestamps must not go backwards: NetworkTables drops
  /// a value older than the topic's current one.
  void SetPose(const geo::Pose2d& pose, const ChassisSpeeds& fieldRelativeSpeeds,
               int64_t timestampMicros) {
    double v[6] = {pose.X().value(),
                   pose.Y().value(),
                   pose.Rotation().Radians().value(),
                   fieldRelativeSpeeds.vx.value(),
                   fieldRelativeSpeeds.vy.value(),
                   fieldRelativeSpeeds.omega.value()};
    m_posePub.Set(v, timestampMicros);
    // Same reason as SetHeading: a late pose makes the prediction extrapolate further.
    m_inst.Flush();
  }

  /// As above with zero velocity, at a known FPGA time (microseconds).
  void SetPose(const geo::Pose2d& pose, int64_t timestampMicros) {
    SetPose(pose, ChassisSpeeds{}, timestampMicros);
  }

  /// Publishes whether the robot is enabled (drives automatic recording).
  void SetEnabled(bool enabled) { m_enabledPub.Set(enabled); }
  /// Publishes a match label such as "2027casj_qm42"; used to name recordings.
  void SetMatch(std::string_view match) { m_matchPub.Set(match); }
  /// Publishes the alliance: "red", "blue" or "".
  void SetAlliance(std::string_view alliance) { m_alliancePub.Set(alliance); }
  /// Requests (or stops requesting) a recording from robot code.
  void SetRecording(bool record) { m_recordPub.Set(record); }
  /// Publishes whether the robot is connected to a field (DriverStation::IsFMSAttached()).
  /// While true, the coprocessor limits its dashboard traffic to the competition bandwidth budget.
  void SetFmsAttached(bool attached) { m_fmsPub.Set(attached); }
  /// Restricts detection to these tag ids on every camera; empty allows all tags.
  void SetAllowedTagIds(std::span<const int64_t> ids) { m_allowedIdsPub.Set(ids); }

  /// The time server, or nullptr if disabled.
  const OrionTimeServer* GetTimeServer() const { return m_timeServer.get(); }

 private:
  ntc::NetworkTableInstance m_inst;
  ntc::DoubleArrayPublisher m_headingPub;
  ntc::DoubleArrayPublisher m_posePub;
  ntc::BooleanPublisher m_enabledPub;
  ntc::StringPublisher m_matchPub;
  ntc::StringPublisher m_alliancePub;
  ntc::BooleanPublisher m_recordPub;
  ntc::BooleanPublisher m_fmsPub;
  ntc::IntegerArrayPublisher m_allowedIdsPub;
  std::unique_ptr<OrionTimeServer> m_timeServer;
};

}  // namespace orion
