# orionlib (C++) — robot-side library

Header-only. Builds unchanged on **WPILib 2026 (roboRIO)** and **WPILib 2027 (SystemCore)** — a small
shim (`WpilibCompat.h`) absorbs the 2027 header/namespace move; inside the `orion` namespace use
`geo::` (geometry), `un::` (units) and `ntc::` (NetworkTables) if you want code that also builds on
both. Copy `robotlib/include/orion/` into your robot project's
`src/main/include/` and `#include "orion/Orion.h"`.

```cpp
#include "orion/Orion.h"

class Vision {
 public:
  Vision() {
    m_front.SetRobotToCamera({{0.30_m, 0.10_m, 0.50_m}, {0_deg, -20_deg, 0_deg}});
  }

  // Call once per robot loop.
  // `headingKnown`: true once the estimator's heading is field-relative, i.e. after the pose was
  // seeded (auto start pose, or a known starting spot) or after a multi-tag vision fix.
  void Periodic(frc::SwerveDrivePoseEstimator<4>& estimator, units::radians_per_second_t yawRate,
                const frc::ChassisSpeeds& robotSpeeds, bool headingKnown) {
    const frc::Pose2d pose = estimator.GetEstimatedPosition();
    // Field-relative heading (WPILib blue origin), NOT the raw gyro. See "Heading" below.
    if (headingKnown) m_state.SetHeading(pose.Rotation(), yawRate);
    // Field-relative velocity: rotate the robot-relative speeds by the heading.
    m_state.SetPose(pose, frc::ChassisSpeeds::FromRobotRelativeSpeeds(robotSpeeds, pose.Rotation()));
    m_state.SetEnabled(frc::DriverStation::IsEnabled());
    for (auto* cam : {&m_front, &m_rear}) {
      for (const auto& obs : cam->ReadObservations()) {
        estimator.AddVisionMeasurement(obs.RobotPose2d(), obs.timestamp, obs.StdDevs());
      }
    }
  }

 private:
  orion::OrionRobotState m_state;   // also starts the UDP time server (port 5809)
  orion::OrionCamera m_front{"front"};
  orion::OrionCamera m_rear{"rear"};
};
```

* `ReadObservations()` returns every frame since the last call that has a valid pose, a
  synchronised clock and a calibrated camera. `ReadAll()` returns everything; `SetFilter()`
  replaces the acceptance test (e.g. to add an ambiguity or distance cut-off).
* `obs.timestamp` is the capture time (middle of the exposure) in FPGA time — pass it straight
  to `AddVisionMeasurement`. Do not subtract latency yourself.
* `OrionRobotState` publishes the gyro heading (enables heading-constrained solving),
  enabled state and match name (automatic, log-synced recording), and runs the time server the
  coprocessor synchronises against.
* `SetPose(pose, fieldRelativeSpeeds)` publishes the robot's fused pose and **field-relative**
  velocity (`/orion/robot/pose`). Publish it every loop next to `SetHeading`. Orion uses it only
  to predict where tags will appear in the image (map-guided detection: smaller search windows,
  tags entering the view found on their first frame); it never enters the pose solve, so a wrong
  pose costs detection time, not accuracy. Without it Orion falls back to its own last vision
  pose advanced by the gyro heading. Overloads without speeds (zero velocity) and with an explicit
  FPGA timestamp exist; explicit timestamps must not go backwards (NetworkTables drops an older
  value).

## Measurement covariance

When the coprocessor propagates the per-corner uncertainty of the detections through the pose
solve, observations carry `covarianceValid = true`. Then `stdX/stdY/stdTheta` (and `StdDevs()`)
are the square roots of the diagonal of that covariance, and `corrXY / corrXTheta / corrYTheta`
are the correlations of the errors. `Covariance()` returns the full 3x3 matrix
(x m, y m, heading rad), `cov(a, b) = corr_ab * std_a * std_b`. It is in the **field frame**
(WPILib blue-origin), the same frame as `RobotPose2d()`. With an older daemon, or when no
covariance was computed, `covarianceValid` is false, the correlations are 0 and `Covariance()`
is diagonal. `AddVisionMeasurement` takes only the std devs, so `StdDevs()` remains the thing to
pass there; the full matrix is for estimators that accept correlated measurements.

Tests: `robotlib/tests/run.sh` downloads the WPILib 2026.2.2 and 2027.0.0-alpha-6 desktop libraries
and runs the suite against a real in-process NetworkTables server and client on each.

A Java port with the same API lives in `java/`.

## Heading

`SetHeading` turns on the heading-constrained solve (`pose.headingConstrained`, default `auto`):
when a camera sees a single tag, Orion takes the robot's yaw from your heading instead of from
the tag, which is far more accurate at distance and removes the single-tag "flip". It is only as
good as the heading you publish, so:

- **Publish the field-relative heading** (WPILib blue-origin field frame, the same frame as your
  pose estimator), e.g. `estimator.GetEstimatedPosition().Rotation()`. A raw gyro that is zeroed
  at boot, or zeroed facing away from your own driver station, is wrong on the red alliance (by
  180°) and before the pose is seeded. Feeding the estimator's own heading back is fine: heading-
  constrained observations carry a huge heading std dev, so they never pull the heading.
- **Do not publish a heading until it is known.** Without a recent heading (none within 50 ms)
  Orion uses the plain single-tag solve, so simply not calling `SetHeading` until the pose has been
  seeded (auto start pose, `ResetPose`) or corrected by a multi-tag vision fix is the safe start of
  a match. Orion also rejects the heading for a frame when it disagrees grossly with what the tag
  itself shows (a wrong offset, a 180° flip), but a few degrees of error cannot be detected there.
- **Timestamp it.** `SetHeading(yaw, rate)` stamps the sample with the time of the call. If your
  gyro reports when it was sampled, pass that FPGA time (µs) with the three-argument overload:
  while spinning, every 10 ms of stamp error is `rate × 10 ms` of heading error. Orion widens the
  reported x/y std devs with the yaw rate to cover this, but a correct stamp is better.
- Leave `pose.headingConstrained` on `auto`. `always` also constrains multi-tag frames, which
  are already accurate in heading, and then vision can never correct gyro drift.

## NetworkTables notes

- `SetHeading` and `SetPose` flush NetworkTables after publishing. ntcore otherwise forwards robot-side
  values only every 100 ms, and a heading that arrives late makes the coprocessor drop the
  heading constraint for that frame. Call it once per loop, right after reading the gyro.
- Do not close robot-side NT publishers under `/orion` while the robot is running. After a
  server-side publisher is closed, ntcore ignores topics that clients publish later, so a camera
  plugged in afterwards never appears on the robot.

## Competition bandwidth

Call `SetFmsAttached(DriverStation::IsFMSAttached())` every loop. While it is true, the
coprocessor limits what its dashboard and previews send to the competition bandwidth budget
(4 Mbit/s by default, set in the dashboard). At home, with no field attached, previews are not
limited. Without this call the automatic switch never engages; field mode can still be forced on
in the dashboard.
