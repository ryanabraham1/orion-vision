// Orion Vision robot library — WPILib version shim.
//
// WPILib 2027 (SystemCore) moved every header and namespace (frc:: → wpi::math::, nt:: →
// wpi::nt::, units:: → wpi::units::, wpi::array → wpi::util::array). The library is written
// against the aliases below so the same source builds on WPILib 2026 (roboRIO) and 2027+.
#pragma once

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
}  // namespace orion

#endif
