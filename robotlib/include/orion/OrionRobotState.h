// Orion Vision robot library — publishes the robot state Orion uses: gyro heading (for
// heading-constrained pose solving), the fused robot pose (to predict where tags appear in the
// image), enabled state and match name (for automatic, log-synced recording). Also starts the
// UDP time server the coprocessor synchronises against.
//
//   orion::OrionRobotState orion;
//
//   // every loop (ideally right where the gyro is sampled):
//   orion.SetHeading(gyro.GetRotation2d(), yawRate);
//   orion.SetPose(poseEstimator.GetEstimatedPosition(), fieldRelativeSpeeds);
//   orion.UpdateFromDriverStation();  // enabled, FMS attached, alliance, match label
//
//   orion.SetFieldLayout(layout);   // once: the coprocessors warn when theirs is another one
#pragma once

#include <cctype>
#include <chrono>
#include <cstdint>
#include <memory>
#include <span>
#include <string>
#include <string_view>
#include <utility>
#include <vector>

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
      m_timeServer = std::make_unique<OrionTimeServer>([] { return NowMicros(); }, timeServerPort);
    }
  }

  /// Publishes the field-relative gyro heading, timestamped now. Call as close as possible to
  /// the moment the gyro was read.
  void SetHeading(const geo::Rotation2d& yaw, un::radians_per_second_t yawRate) {
    SetHeading(yaw, yawRate, NowMicros());
  }

  /// Publishes a heading sample taken at a known FPGA time (microseconds).
  void SetHeading(const geo::Rotation2d& yaw, un::radians_per_second_t yawRate,
                  int64_t timestampMicros) {
    double v[2] = {yaw.Radians().value(), yawRate.value()};
    m_headingPub.Set(v, NtFromMicros(timestampMicros));
    // ntcore only forwards server-side values every 100 ms unless flushed; a late heading
    // makes the coprocessor drop the heading constraint for that frame.
    m_inst.Flush();
  }

  /// Publishes the robot's fused pose estimate (in the frame of the field layout selected on the
  /// dashboard) and its
  /// FIELD-relative velocity, timestamped now. Orion only uses it to predict where tags will
  /// appear in the next frames (map-guided detection); it never enters the pose solve, so a wrong
  /// pose costs detection time, not accuracy. Publish it every loop next to SetHeading().
  void SetPose(const geo::Pose2d& pose, const ChassisSpeeds& fieldRelativeSpeeds) {
    SetPose(pose, fieldRelativeSpeeds, NowMicros());
  }

  /// As above, for a robot that is not moving (or whose velocity is unknown): zero velocity.
  void SetPose(const geo::Pose2d& pose) { SetPose(pose, ChassisSpeeds{}, NowMicros()); }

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
    m_posePub.Set(v, NtFromMicros(timestampMicros));
    // Same reason as SetHeading: a late pose makes the prediction extrapolate further.
    m_inst.Flush();
  }

  /// As above with zero velocity, at a known FPGA time (microseconds).
  void SetPose(const geo::Pose2d& pose, int64_t timestampMicros) {
    SetPose(pose, ChassisSpeeds{}, timestampMicros);
  }

  /// Publishes everything Orion reads from the DriverStation: enabled, FMS attached, alliance
  /// ("red" / "blue" / "") and the match label (MatchLabel(), "" outside a match). Call once per
  /// robot loop. The strings are only republished when they change.
  void UpdateFromDriverStation() {
    m_enabledPub.Set(ds::IsEnabled());
    m_fmsPub.Set(ds::IsFMSAttached());
    const std::string_view alliance = ds::AllianceName();
    if (alliance != m_alliance) SetAlliance(alliance);
    const ds::MatchType type = ds::GetMatchType();
    const int number = ds::GetMatchNumber();
    std::string event = ds::GetEventName();
    // The year is part of the key: the Driver Station may set the clock after the match arrives.
    const int year = CurrentYear();
    if (year != m_dsYear || type != m_dsType || number != m_dsNumber || event != m_dsEvent) {
      m_dsLabel = MatchLabel(year, event, type, number);
      m_dsYear = year;
      m_dsType = type;
      m_dsNumber = number;
      m_dsEvent = std::move(event);
    }
    if (m_dsLabel != m_match) SetMatch(m_dsLabel);
  }

  /// The match label published on /orion/robot/match: "<year><event>_<type><number>" with the
  /// event code lower-cased, e.g. "2027casj_qm42" (the event part is The Blue Alliance event key).
  /// Type codes: practice "p", qualification "qm" (as on The Blue Alliance), elimination "e"
  /// (WPILib reports one elimination type for the whole playoff bracket and finals, so the TBA
  /// "sf" / "f" levels cannot be told apart). "" when there is no match (type none or match
  /// number 0). The year is left out when unknown (<= 0), the event part when there is no event
  /// name.
  static std::string MatchLabel(int year, std::string_view eventName, ds::MatchType type,
                                int matchNumber) {
    const char* code = type == ds::MatchType::kPractice        ? "p"
                       : type == ds::MatchType::kQualification ? "qm"
                       : type == ds::MatchType::kElimination   ? "e"
                                                               : nullptr;
    if (!code || matchNumber <= 0) return "";
    std::string event;
    for (char c : eventName) {
      if (std::isalnum(static_cast<unsigned char>(c))) {
        event.push_back(static_cast<char>(std::tolower(static_cast<unsigned char>(c))));
      }
    }
    std::string label;
    if (!event.empty()) label = (year > 0 ? std::to_string(year) : "") + event + "_";
    return label + code + std::to_string(matchNumber);
  }

  /// Publishes whether the robot is enabled (drives automatic recording).
  void SetEnabled(bool enabled) { m_enabledPub.Set(enabled); }
  /// Publishes a match label such as "2027casj_qm42"; used to name recordings.
  void SetMatch(std::string_view match) {
    m_match = match;
    m_matchPub.Set(match);
  }
  /// Publishes the alliance: "red", "blue" or "".
  void SetAlliance(std::string_view alliance) {
    m_alliance = alliance;
    m_alliancePub.Set(alliance);
  }
  /// Requests (or stops requesting) a recording from robot code.
  void SetRecording(bool record) { m_recordPub.Set(record); }
  /// Publishes whether the robot is connected to a field (DriverStation::IsFMSAttached()).
  /// While true, the coprocessor limits its dashboard traffic to the competition bandwidth budget.
  void SetFmsAttached(bool attached) { m_fmsPub.Set(attached); }
  /// Restricts detection to these tag ids on every camera; empty allows all tags.
  void SetAllowedTagIds(std::span<const int64_t> ids) { m_allowedIdsPub.Set(ids); }

  /// Publishes the AprilTag layout robot code uses, so that the coprocessors can warn when another
  /// one is selected on their dashboard. Any type with GetTags() → {ID, pose} and
  /// GetFieldLength() / GetFieldWidth(), such as AprilTagFieldLayout, or a WPILib 2027
  /// wpi::fields::Field (after SetOrigin, if robot code calls it). Call once at start-up. It is only
  /// compared: poses are computed with the layout selected on the dashboard.
  template <typename Layout>
  void SetFieldLayout(const Layout& layout) {
    const FieldExtent extent = ExtentOf(layout);
    std::vector<double> v = {extent.lengthM, extent.widthM};
    for (const auto& tag : layout.GetTags()) {
      const geo::Pose3d pose = TagPoseIn(layout, tag);
      const auto& q = pose.Rotation().GetQuaternion();
      v.insert(v.end(), {static_cast<double>(tag.ID), pose.X().value(), pose.Y().value(), pose.Z().value(),
                         q.W(), q.X(), q.Y(), q.Z()});
    }
    if (!m_layoutPub) m_layoutPub = m_inst.GetDoubleArrayTopic("/orion/robot/field_layout").Publish();
    m_layoutPub.Set(v);
  }

  /// The time server, or nullptr if disabled.
  const OrionTimeServer* GetTimeServer() const { return m_timeServer.get(); }

 private:
  /// The calendar year (UTC) from the system clock, which the Driver Station sets on the robot;
  /// 0 if the clock is clearly unset.
  static int CurrentYear() {
    using namespace std::chrono;
    const int y = int(year_month_day{floor<days>(system_clock::now())}.year());
    return y >= 2020 ? y : 0;
  }

  ntc::NetworkTableInstance m_inst;
  ntc::DoubleArrayPublisher m_headingPub;
  ntc::DoubleArrayPublisher m_posePub;
  ntc::BooleanPublisher m_enabledPub;
  ntc::StringPublisher m_matchPub;
  ntc::StringPublisher m_alliancePub;
  ntc::BooleanPublisher m_recordPub;
  ntc::BooleanPublisher m_fmsPub;
  ntc::IntegerArrayPublisher m_allowedIdsPub;
  ntc::DoubleArrayPublisher m_layoutPub;
  std::unique_ptr<OrionTimeServer> m_timeServer;
  // Last published strings, and the DriverStation inputs of the last computed match label.
  std::string m_match;
  std::string m_alliance;
  ds::MatchType m_dsType = ds::MatchType::kNone;
  int m_dsNumber = 0;
  int m_dsYear = 0;
  std::string m_dsEvent;
  std::string m_dsLabel;
};

}  // namespace orion
