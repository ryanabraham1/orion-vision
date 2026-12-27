// Orion Vision robot library — WPILib version shim.
//
// WPILib 2027 (SystemCore) moved every header and namespace (frc:: → wpi::math::, nt:: →
// wpi::nt::, units:: → wpi::units::, wpi::array → wpi::util::array) and split
// frc::DriverStation into wpi::RobotState and wpi::MatchState. The library is written against
// the aliases below (and the orion::ds functions) so the same source builds on WPILib 2026
// (roboRIO) and 2027+.
#pragma once

#include <cstdint>
#include <optional>
#include <string>

namespace orion::ds {
/// The DriverStation match type, the same on every WPILib version.
enum class MatchType { kNone, kPractice, kQualification, kElimination };
}  // namespace orion::ds

#if __has_include(<wpi/nt/NetworkTableInstance.hpp>)
// ---- WPILib 2027+ (SystemCore) ----
#define ORION_WPILIB_2027 1
#include <wpi/math/geometry/Pose2d.hpp>
#include <wpi/math/geometry/Pose3d.hpp>
#include <wpi/math/geometry/Quaternion.hpp>
#include <wpi/math/geometry/Rotation2d.hpp>
#include <wpi/math/geometry/Rotation3d.hpp>
#include <wpi/math/geometry/Transform3d.hpp>
#include <wpi/math/geometry/Translation2d.hpp>
#include <wpi/math/geometry/Translation3d.hpp>
#include <wpi/math/kinematics/ChassisVelocities.hpp>
#include <wpi/math/linalg/EigenCore.hpp>
#include <wpi/nt/BooleanTopic.hpp>
#include <wpi/nt/DoubleArrayTopic.hpp>
#include <wpi/nt/DoubleTopic.hpp>
#include <wpi/nt/IntegerArrayTopic.hpp>
#include <wpi/nt/IntegerTopic.hpp>
#include <wpi/nt/MultiSubscriber.hpp>
#include <wpi/nt/NetworkTable.hpp>
#include <wpi/nt/NetworkTableInstance.hpp>
#include <wpi/nt/RawTopic.hpp>
#include <wpi/nt/StringArrayTopic.hpp>
#include <wpi/nt/StringTopic.hpp>
#include <wpi/nt/StructTopic.hpp>
#include <wpi/nt/ntcore_cpp.hpp>
#include <wpi/units/angle.hpp>
#include <wpi/units/angular_velocity.hpp>
#include <wpi/units/length.hpp>
#include <wpi/units/time.hpp>
#include <wpi/units/velocity.hpp>
#include <wpi/util/array.hpp>
#include <wpi/driverstation/MatchState.hpp>
#include <wpi/driverstation/RobotState.hpp>

namespace orion {
namespace geo = ::wpi::math;
namespace ntc = ::wpi::nt;
namespace un = ::wpi::units;
template <typename T, size_t N>
using Array = ::wpi::util::array<T, N>;
inline constexpr auto kEmptyArray = ::wpi::util::empty_array;
/// Field- or robot-relative chassis velocity (2027 renamed ChassisSpeeds to ChassisVelocities).
using ChassisSpeeds = ::wpi::math::ChassisVelocities;
template <int Rows, int Cols>
using Matrixd = ::wpi::math::Matrixd<Rows, Cols>;

/// DriverStation state (2027: wpi::RobotState and wpi::MatchState).
namespace ds {
inline bool IsEnabled() { return ::wpi::RobotState::IsEnabled(); }
inline bool IsFMSAttached() { return ::wpi::RobotState::IsFMSAttached(); }
/// "red", "blue", or "" when the alliance is unknown.
inline const char* AllianceName() {
  const auto a = ::wpi::MatchState::GetAlliance();
  return !a ? "" : *a == ::wpi::Alliance::RED ? "red" : "blue";
}
inline MatchType GetMatchType() {
  switch (::wpi::MatchState::GetMatchType()) {
    case ::wpi::MatchType::PRACTICE: return MatchType::kPractice;
    case ::wpi::MatchType::QUALIFICATION: return MatchType::kQualification;
    case ::wpi::MatchType::ELIMINATION: return MatchType::kElimination;
    default: return MatchType::kNone;
  }
}
inline int GetMatchNumber() { return ::wpi::MatchState::GetMatchNumber(); }
inline std::string GetEventName() { return ::wpi::MatchState::GetEventName(); }
}  // namespace ds
}  // namespace orion

#else
// ---- WPILib 2025 / 2026 (roboRIO) ----
#define ORION_WPILIB_2027 0
#include <frc/geometry/Pose2d.h>
#include <frc/geometry/Pose3d.h>
#include <frc/geometry/Quaternion.h>
#include <frc/geometry/Rotation2d.h>
#include <frc/geometry/Rotation3d.h>
#include <frc/geometry/Transform3d.h>
#include <frc/geometry/Translation2d.h>
#include <frc/geometry/Translation3d.h>
#include <frc/EigenCore.h>
#include <frc/kinematics/ChassisSpeeds.h>
#include <networktables/BooleanTopic.h>
#include <networktables/DoubleArrayTopic.h>
#include <networktables/DoubleTopic.h>
#include <networktables/IntegerArrayTopic.h>
#include <networktables/IntegerTopic.h>
#include <networktables/MultiSubscriber.h>
#include <networktables/NetworkTable.h>
#include <networktables/NetworkTableInstance.h>
#include <networktables/RawTopic.h>
#include <networktables/StringArrayTopic.h>
#include <networktables/StringTopic.h>
#include <networktables/StructTopic.h>
#include <ntcore_cpp.h>
#include <units/angle.h>
#include <units/angular_velocity.h>
#include <units/length.h>
#include <units/time.h>
#include <units/velocity.h>
#include <wpi/array.h>
#include <frc/DriverStation.h>

namespace orion {
namespace geo = ::frc;
namespace ntc = ::nt;
namespace un = ::units;
template <typename T, size_t N>
using Array = ::wpi::array<T, N>;
inline constexpr auto kEmptyArray = ::wpi::empty_array;
/// Field- or robot-relative chassis velocity (2027 renamed ChassisSpeeds to ChassisVelocities).
using ChassisSpeeds = ::frc::ChassisSpeeds;
template <int Rows, int Cols>
using Matrixd = ::frc::Matrixd<Rows, Cols>;

/// DriverStation state (2026: frc::DriverStation).
namespace ds {
inline bool IsEnabled() { return ::frc::DriverStation::IsEnabled(); }
inline bool IsFMSAttached() { return ::frc::DriverStation::IsFMSAttached(); }
/// "red", "blue", or "" when the alliance is unknown.
inline const char* AllianceName() {
  const auto a = ::frc::DriverStation::GetAlliance();
  return !a ? "" : *a == ::frc::DriverStation::kRed ? "red" : "blue";
}
inline MatchType GetMatchType() {
  switch (::frc::DriverStation::GetMatchType()) {
    case ::frc::DriverStation::kPractice: return MatchType::kPractice;
    case ::frc::DriverStation::kQualification: return MatchType::kQualification;
    case ::frc::DriverStation::kElimination: return MatchType::kElimination;
    default: return MatchType::kNone;
  }
}
inline int GetMatchNumber() { return ::frc::DriverStation::GetMatchNumber(); }
inline std::string GetEventName() { return ::frc::DriverStation::GetEventName(); }
}  // namespace ds
}  // namespace orion

#endif

namespace orion {
/// Units of ntcore's clock and of every value's timestamp per microsecond: WPILib 2027 counts
/// nanoseconds, 2026 microseconds. The library, the packets and the coprocessors count microseconds,
/// so every timestamp that goes into or comes out of ntcore passes through these functions.
inline constexpr int64_t kNtTimePerMicro = ORION_WPILIB_2027 ? 1000 : 1;
inline constexpr int64_t MicrosFromNt(int64_t ntTime) { return ntTime / kNtTimePerMicro; }
inline constexpr int64_t NtFromMicros(int64_t micros) { return micros * kNtTimePerMicro; }
/// The robot's clock (the one observation timestamps use), in microseconds.
inline int64_t NowMicros() { return MicrosFromNt(ntc::Now()); }

/// Size of a field layout and whether its origin is the field centre (the default in WPILib 2027)
/// rather than a field corner. Takes frc::AprilTagFieldLayout, wpi::fields::Field and similar types.
struct FieldExtent {
  double lengthM = 0, widthM = 0;
  bool centered = false;
};
template <typename Layout>
FieldExtent ExtentOf(const Layout& layout) {
  FieldExtent e;
  if constexpr (requires { layout.GetFieldLength(); }) {
    e.lengthM = un::meter_t{layout.GetFieldLength()}.value();
    e.widthM = un::meter_t{layout.GetFieldWidth()}.value();
  } else {
    e.lengthM = un::meter_t{layout.GetLength()}.value();
    e.widthM = un::meter_t{layout.GetWidth()}.value();
    // Field's poses are relative to the centre until SetOrigin() moves the origin to a corner.
    e.centered = layout.GetOrigin().Translation().Norm().value() < 0.01;
  }
  return e;
}
/// A tag's pose in the layout's frame. WPILib's GetTags() ignores SetOrigin(); GetTagPose() applies it.
template <typename Layout, typename Tag>
geo::Pose3d TagPoseIn(const Layout& layout, const Tag& tag) {
  if constexpr (requires { layout.GetTagPose(tag.ID); }) {
    return layout.GetTagPose(tag.ID).value_or(tag.pose);
  } else {
    return tag.pose;
  }
}
}  // namespace orion
