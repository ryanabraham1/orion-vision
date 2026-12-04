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
  void Periodic(frc::SwerveDrivePoseEstimator<4>& estimator, frc::Rotation2d gyroYaw,
                units::radians_per_second_t yawRate) {
    m_state.SetHeading(gyroYaw, yawRate);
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

Tests: `robotlib/tests/run.sh` downloads the WPILib 2026.2.2 and 2027.0.0-alpha-6 desktop libraries
and runs the suite against a real in-process NetworkTables server and client on each.

A Java port with the same API lives in `java/`.

## NetworkTables notes

- `SetHeading` flushes NetworkTables after publishing. ntcore otherwise forwards robot-side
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
