// Hyperion Vision robot library — publishes the robot state Hyperion uses: gyro heading (for
// heading-constrained pose solving), enabled state and match name (for automatic, log-synced
// recording). Also starts the UDP time server the coprocessor synchronises against.
//
//   hyperion::HyperionRobotState hyperion;
//
//   // every loop (ideally right where the gyro is sampled):
//   hyperion.SetHeading(gyro.GetRotation2d(), yawRate);
//   hyperion.SetEnabled(frc::DriverStation::IsEnabled());
#pragma once

#include <cstdint>
#include <memory>
#include <span>
#include <string_view>

#include <frc/geometry/Rotation2d.h>
#include <networktables/BooleanTopic.h>
#include <networktables/DoubleArrayTopic.h>
#include <networktables/IntegerArrayTopic.h>
#include <networktables/NetworkTable.h>
#include <networktables/NetworkTableInstance.h>
#include <networktables/StringTopic.h>
#include <ntcore_cpp.h>
#include <units/angular_velocity.h>

#include "hyperion/HyperionTimeServer.h"

namespace hyperion {

class HyperionRobotState {
 public:
  HyperionRobotState() : HyperionRobotState{nt::NetworkTableInstance::GetDefault()} {}

  /// @param timeServerPort UDP port for the time server; -1 disables it (tests).
  explicit HyperionRobotState(nt::NetworkTableInstance inst,
                              int timeServerPort = HyperionTimeServer::kPort) {
    auto robot = inst.GetTable("hyperion")->GetSubTable("robot");
    auto control = inst.GetTable("hyperion")->GetSubTable("control");
    m_headingPub = robot->GetDoubleArrayTopic("heading").Publish(
        {.periodic = 0.005, .sendAll = true, .keepDuplicates = true});
    m_enabledPub = robot->GetBooleanTopic("enabled").Publish();
    m_matchPub = robot->GetStringTopic("match").Publish();
    m_alliancePub = robot->GetStringTopic("alliance").Publish();
    m_recordPub = control->GetBooleanTopic("record").Publish();
    m_allowedIdsPub = control->GetIntegerArrayTopic("allowed_tag_ids").Publish();
    m_enabledPub.Set(false);
    m_matchPub.Set("");
    m_alliancePub.Set("");
    m_recordPub.Set(false);
    if (timeServerPort >= 0) {
      m_timeServer = std::make_unique<HyperionTimeServer>([] { return nt::Now(); }, timeServerPort);
    }
  }

  /// Publishes the field-relative gyro heading, timestamped now. Call as close as possible to
  /// the moment the gyro was read.
  void SetHeading(const frc::Rotation2d& yaw, units::radians_per_second_t yawRate) {
    SetHeading(yaw, yawRate, nt::Now());
  }

  /// Publishes a heading sample taken at a known FPGA time (microseconds).
  void SetHeading(const frc::Rotation2d& yaw, units::radians_per_second_t yawRate,
                  int64_t timestampMicros) {
    double v[2] = {yaw.Radians().value(), yawRate.value()};
    m_headingPub.Set(v, timestampMicros);
  }

  /// Publishes whether the robot is enabled (drives automatic recording).
  void SetEnabled(bool enabled) { m_enabledPub.Set(enabled); }
  /// Publishes a match label such as "2027casj_qm42"; used to name recordings.
  void SetMatch(std::string_view match) { m_matchPub.Set(match); }
  /// Publishes the alliance: "red", "blue" or "".
  void SetAlliance(std::string_view alliance) { m_alliancePub.Set(alliance); }
  /// Requests (or stops requesting) a recording from robot code.
  void SetRecording(bool record) { m_recordPub.Set(record); }
  /// Restricts detection to these tag ids on every camera; empty allows all tags.
  void SetAllowedTagIds(std::span<const int64_t> ids) { m_allowedIdsPub.Set(ids); }

  /// The time server, or nullptr if disabled.
  const HyperionTimeServer* GetTimeServer() const { return m_timeServer.get(); }

 private:
  nt::DoubleArrayPublisher m_headingPub;
  nt::BooleanPublisher m_enabledPub;
  nt::StringPublisher m_matchPub;
  nt::StringPublisher m_alliancePub;
  nt::BooleanPublisher m_recordPub;
  nt::IntegerArrayPublisher m_allowedIdsPub;
  std::unique_ptr<HyperionTimeServer> m_timeServer;
};

}  // namespace hyperion
