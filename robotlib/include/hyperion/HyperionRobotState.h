// Hyperion Vision robot library — publishes the robot state Hyperion uses: gyro heading (for
// heading-constrained pose solving), enabled state and match name (for automatic, log-synced
// recording). Also starts the UDP time server the coprocessor synchronises against.
//
//   hyperion::HyperionRobotState hyperion;
//
//   // every loop (ideally right where the gyro is sampled):
//   hyperion.SetHeading(gyro.GetRotation2d(), yawRate);
//   hyperion.SetEnabled(geo::DriverStation::IsEnabled());
#pragma once

#include <cstdint>
#include <memory>
#include <span>
#include <string_view>


#include "hyperion/HyperionTimeServer.h"
#include "hyperion/WpilibCompat.h"

namespace hyperion {

class HyperionRobotState {
 public:
  HyperionRobotState() : HyperionRobotState{ntc::NetworkTableInstance::GetDefault()} {}

  /// @param timeServerPort UDP port for the time server; -1 disables it (tests).
  explicit HyperionRobotState(ntc::NetworkTableInstance inst,
                              int timeServerPort = HyperionTimeServer::kPort)
      : m_inst{inst} {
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
      m_timeServer = std::make_unique<HyperionTimeServer>([] { return ntc::Now(); }, timeServerPort);
    }
  }

  /// Publishes the field-relative gyro heading, timestamped now. Call as close as possible to
  /// the moment the gyro was read.
  void SetHeading(const geo::Rotation2d& yaw, un::radians_per_second_t yawRate) {
    SetHeading(yaw, yawRate, ntc::Now());
  }

  /// Publishes a heading sample taken at a known FPGA time (microseconds).
  void SetHeading(const geo::Rotation2d& yaw, un::radians_per_second_t yawRate,
                  int64_t timestampMicros) {
    double v[2] = {yaw.Radians().value(), yawRate.value()};
    m_headingPub.Set(v, timestampMicros);
    // ntcore only forwards server-side values every 100 ms unless flushed; a late heading
    // makes the coprocessor drop the heading constraint for that frame.
    m_inst.Flush();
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
  ntc::NetworkTableInstance m_inst;
  ntc::DoubleArrayPublisher m_headingPub;
  ntc::BooleanPublisher m_enabledPub;
  ntc::StringPublisher m_matchPub;
  ntc::StringPublisher m_alliancePub;
  ntc::BooleanPublisher m_recordPub;
  ntc::IntegerArrayPublisher m_allowedIdsPub;
  std::unique_ptr<HyperionTimeServer> m_timeServer;
};

}  // namespace hyperion
