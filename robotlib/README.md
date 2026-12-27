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
                units::radians_per_second_t yawRate, const frc::ChassisSpeeds& robotSpeeds) {
    m_state.SetHeading(gyroYaw, yawRate);
    // Field-relative velocity: rotate the robot-relative speeds by the heading.
    m_state.SetPose(estimator.GetEstimatedPosition(),
                    frc::ChassisSpeeds::FromRobotRelativeSpeeds(robotSpeeds, gyroYaw));
    m_state.UpdateFromDriverStation();  // enabled, FMS attached, alliance, match label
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
* `UpdateFromDriverStation()` publishes, once per loop, everything Orion reads from the
  DriverStation: enabled, FMS attached, alliance (`red` / `blue` / ``) and the match label
  `<year><event>_<type><number>`, e.g. `2027casj_qm42` (`""` outside a match). Type codes:
  practice `p`, qualification `qm` (as on The Blue Alliance), elimination `e` (WPILib has one
  elimination type for the whole playoff bracket and finals). The year comes from the robot's
  clock, which the Driver Station sets. Strings are only republished when they change. The
  individual setters (`SetEnabled`, `SetFmsAttached`, `SetAlliance`, `SetMatch`) remain for robots
  that want their own values; the next `UpdateFromDriverStation()` overwrites them.
* `SetPose(pose, fieldRelativeSpeeds)` publishes the robot's fused pose and **field-relative**
  velocity (`/orion/robot/pose`). Publish it every loop next to `SetHeading`. Orion uses it only
  to predict where tags will appear in the image (map-guided detection: smaller search windows,
  tags entering the view found on their first frame); it never enters the pose solve, so a wrong
  pose costs detection time, not accuracy. Without it Orion falls back to its own last vision
  pose advanced by the gyro heading. Overloads without speeds (zero velocity) and with an explicit
  timestamp in microseconds exist. WPILib 2027's own clocks count nanoseconds: pass
  `orion::NowMicros()` or `orion::MicrosFromNt(wpi::nt::Now())`. Explicit timestamps must not go backwards (NetworkTables drops an older
  value).

* `cam.IsConnected()` is true only while frames arrive: it also turns false when the coprocessor loses
  power or its network cable, which NetworkTables does not report.
* `cam.SetFpsLimit(20)` and `cam.SetEnabled(false)` let robot code slow down or pause a camera, for example to
  give the camera that matters right now more of the coprocessor. Frames skipped this way do not count
  as dropped. Every camera is enabled and unlimited until robot code says otherwise.
* `m_state.SetFieldLayout(layout)`, once at start-up, publishes the `AprilTagFieldLayout` (WPILib 2027:
  `wpi::fields::Field`) robot code uses. A coprocessor with another layout selected warns about it. The layout is only compared, never used.

## Alerts for the drivers

```cpp
orion::OrionAlerts m_alerts{{&m_front, &m_rear}};   // the cameras must outlive it

void Robot::RobotPeriodic() { m_alerts.Update(); }
```

Publishes `/SmartDashboard/Orion` in the format of WPILib's Alerts, which dashboards with an "Alerts"
widget show. Errors: no coprocessor connected, a camera without frames, a camera name no coprocessor has (with the
names that exist), a coprocessor that does not match this library. Warnings: no time sync, and everything the
coprocessors themselves warn about, such as a missing calibration, two coprocessors with the same camera name or
another field layout. A problem has to last a second before it shows. A camera paused with `SetEnabled(false)`
is not an error. `GetErrors()`, `GetWarnings()` and `GetDevices()` give the same to robot code.

## Simulation

`orion::OrionVisionSim` simulates the coprocessors in robot simulation, like PhotonVision's
`VisionSystemSim`. It publishes `orion.obs.v1` packets with realistic frame timing, latency,
dropped frames, corner noise, motion blur, ambiguity and covariance, so `OrionCamera` code runs
unchanged. It also publishes each camera's pose and intrinsics for a dashboard camera view.

```cpp
void Robot::SimulationInit() {
  m_visionSim.AddAprilTags(frc::AprilTagFieldLayout::LoadField(frc::AprilTagField::kDefaultField));
  m_visionSim.AddCamera("front", kRobotToFront, orion::SimCameraProperties::ThriftyCam());
}
void Robot::SimulationPeriodic() { m_visionSim.Update(m_driveSim.GetPose()); }  // TRUE pose
```

See `docs/SIMULATION.md`.

## WPILib 2027

- The field's origin moved from the blue-side corner to the field centre, with +x toward the blue wall.
  Orion's poses are in the frame of the layout selected on the coprocessor's dashboard, so select one that
  ends in `-centered` or upload WPILib's 2027 field file. To keep the old frame instead, call
  `field.SetOrigin(wpi::fields::Field::OriginPosition::BLUE_ALLIANCE_WALL_RIGHT_SIDE)` in robot code and
  select the layout without `-centered`. `SetFieldLayout(field)` makes the coprocessor warn when the two
  sides disagree.
- NetworkTables timestamps count nanoseconds. Orion's API still counts microseconds, and `obs.timestamp`
  is in seconds on the robot's clock (`wpi::Timer::GetMonotonicTimestamp()`), as pose estimators expect.

## Measurement covariance

When the coprocessor propagates the per-corner uncertainty of the detections through the pose
solve, observations carry `covarianceValid = true`. Then `stdX/stdY/stdTheta` (and `StdDevs()`)
are the square roots of the diagonal of that covariance, and `corrXY / corrXTheta / corrYTheta`
are the correlations of the errors. `Covariance()` returns the full 3x3 matrix
(x m, y m, heading rad), `cov(a, b) = corr_ab * std_a * std_b`. It is in the **field frame**
(that of the layout selected on the dashboard), the same frame as `RobotPose2d()`. With an older daemon, or when no
covariance was computed, `covarianceValid` is false, the correlations are 0 and `Covariance()`
is diagonal. `AddVisionMeasurement` takes only the std devs, so `StdDevs()` remains the thing to
pass there; the full matrix is for estimators that accept correlated measurements.

## Object detection

When object detection is enabled on a camera (`docs/OBJECT_DETECTION.md`), the same `OrionCamera`
delivers the detections.

```cpp
orion::OrionCamera m_intake{"intake"};
orion::OrionObjectTracker m_tracker;

void Periodic(frc::SwerveDrivePoseEstimator<4>& estimator) {
  for (const auto& frame : m_intake.ReadObjectFrames()) {
    for (const auto& obj : frame.objects) {          // highest confidence first
      if (!obj.PositionValid()) continue;
      frc::Translation3d robotRelative = obj.robotToObject;
    }
    // Field positions need the robot pose at the capture time, not the current one.
    m_tracker.Update(frame, [&](units::second_t t) { return estimator.SampleAt(t); });
  }
  m_tracker.Prune(frc::Timer::GetFPGATimestamp());
  if (auto fuel = m_tracker.Nearest(estimator.GetEstimatedPosition(), "fuel")) {
    frc::Translation3d onField = fuel->position;
  }
}
```

**Frames.** `ReadObjectFrames()` returns every `OrionObjectFrame` since the last call, oldest
first, also the frames in which nothing was detected. Frames are not filtered: check
`frame.timeSynced` before trusting `frame.timestamp` (capture time, FPGA time base, as for
observations). The object topics are subscribed on the first call, so that call returns nothing
and a robot that never calls it pays nothing. `GetLatestObjectFrame()` is the last frame read;
`GetObjectClasses()` the model's labels. A frame also carries the camera it was made with:
`imageWidth`, `imageHeight`, `focalPx`, `robotToCamera`, `modelHash`, and `latency`,
`inferenceTime`, `fps`. `frame.Best()`, `frame.Best("fuel")` and `frame.ObjectsOfClass("fuel")`
pick objects.

**One object.** `classId`, `label` (`"class N"` until the labels are known), `confidence`, the box
`x1, y1, x2, y2` in pixels, `trackId` (stable per camera) and `ageFrames`.

| | Valid when | |
|---|---|---|
| `Yaw()`, `Elevation()` | `BearingValid()` (camera calibrated) | direction of the box centre in the camera frame; yaw positive = left, elevation positive = up |
| `AngularWidth()`, `AngularHeight()` | `BearingValid()` | angle the box spans |
| `robotToObject` | `PositionValid()` | object centre in the robot frame (x forward, y left, z up from the floor) |
| `Distance()`, `rangeStd` | `PositionValid()` | camera → object distance and its 1-sigma uncertainty |

Values that are not valid are NaN. `Clipped()` says the box touches the image border.
`UsedGroundPlane()` / `UsedSize()` say which measurement gave the position, and `FloorContact()`
that no size is known for the class, so the position is the floor point under the box and not the
object's centre.

**Field position.** `obj.FieldPosition(robotPoseAtCapture)` (a `Pose2d` or `Pose3d`), or
`frame.FieldPositions(poseLookup)` for all objects with a position. The pose must be the one at
`frame.timestamp`: `poseEstimator.SampleAt(frame.timestamp)`.

**Solving again with your own geometry.** The coprocessor solves positions from the class sizes
stored with the model. Robot code can redo the solve, for example when the size is not set there,
when the object is known to be off the floor, or when the camera is on a moving mechanism:

```cpp
using orion::ObjectGeometry, orion::SolveMode;
if (auto s = obj.Solve(ObjectGeometry::Sphere(0.15_m))) {            // a ball on the floor
  frc::Translation3d p = s->robotToObject;                           // s->rangeStd, s->distance
}
obj.Solve(ObjectGeometry::Sphere(0.15_m), SolveMode::kSize);          // in the air: size only
obj.Solve(ObjectGeometry::AtHeight(0.10_m), SolveMode::kGround);      // centre 0.10 m up, size unknown
obj.Solve(ObjectGeometry::None());                                    // floor point under the box
obj.Solve(geometry, SolveMode::kAuto, robotToCameraNow);              // another camera mounting
```

`ObjectGeometry` is an optional `width`, `height` and `centerHeight` (default `height / 2`).
`SolveMode` is `kAuto` (ground plane and known size, weighted by their variances), `kGround`,
`kSize` or `kOff`. The result is empty when no position can be solved: no calibration, a ray
flatter than 2° for the ground plane, a box on the image border for the size on that axis, or a
distance over 20 m. The method, constants and limits are those of `docs/OBJECT_DETECTION.md`
("3D position"); `OrionObjectSolver` is the same arithmetic oriond runs, and the tests check both
libraries against `docs/testdata/objects_v1_golden.json`.

**Tracker.** `OrionObjectTracker` keeps a map of objects in the field frame across frames and
cameras. Feed it every frame of every camera, from the robot loop (it is not thread-safe).

* A detection joins the nearest track of the same label within `gate + gateStdFactor · rangeStd`
  (0.3 m + 2 · rangeStd) of field XY distance; otherwise it starts a track. Positions are averaged
  with weights 1 / std², `std = max(rangeStd, minStd)`.
* A track not detected for `maxAge` (1 s) is dropped. `Update()` checks this with the frame's
  capture time; call `Prune(now)` every loop so tracks also expire when frames stop.
* A track that should be in a frame's view (inside the image by `viewMargin`, nearer than
  `maxMissRange` = 4 m) but has no detection in that frame gets a miss; `maxMisses` (3) misses in
  a row drop it. Only frames from the model that last detected the track count. The projection
  assumes the principal point at the image centre and no lens distortion, which is why the margin
  exists. An object hidden behind another one is treated as gone.
* Frames without time sync and objects without a valid position are ignored
  (`requireTimeSync = false` accepts the former).
* `Tracks()`, `Tracks("fuel")`, `Nearest(robotPose, "fuel")`. A `Track` has `id`, `classId`,
  `label`, `position` (field frame), `positionStd`, `firstSeen`, `lastSeen`, `hits`, `misses`.

The tracker's `positionStd` covers the detection's range uncertainty only, not the error of the
robot pose used to place it on the field.

Tests: `robotlib/tests/run.sh` downloads the WPILib 2026.2.2 and 2027.1-1.0-beta desktop libraries
and runs the suite against a real in-process NetworkTables server and client on each.

## NetworkTables notes

- `SetHeading` and `SetPose` flush NetworkTables after publishing. ntcore otherwise forwards robot-side
  values only every 100 ms, and a heading that arrives late makes the coprocessor drop the
  heading constraint for that frame. Call it once per loop, right after reading the gyro.
- Do not close robot-side NT publishers under `/orion` while the robot is running. After a
  server-side publisher is closed, ntcore ignores topics that clients publish later, so a camera
  plugged in afterwards never appears on the robot.

## Competition bandwidth

Call `UpdateFromDriverStation()` (or `SetFmsAttached(DriverStation::IsFMSAttached())`) every
loop. While FMS is attached, the
coprocessor limits what its dashboard and previews send to the competition bandwidth budget
(4 Mbit/s by default, set in the dashboard). At home, with no field attached, previews are not
limited. Without this call the automatic switch never engages; field mode can still be forced on
in the dashboard.
