# Simulating Orion in robot simulation

`orion::OrionVisionSim` (`robotlib/include/orion/OrionSim.h`, included by `orion/Orion.h`) stands in
for Orion coprocessors while robot code runs in WPILib simulation. It plays the same role as
PhotonVision's `VisionSystemSim`. You give it the field's AprilTags, your cameras (each with its
robot → camera transform, e.g. from CAD) and, every loop, the robot's **true** pose. It publishes
what oriond would publish on NetworkTables, frame by frame, with realistic timing. Your
`OrionCamera` code doesn't change: in simulation it reads the simulator's packets, on the robot it
reads the coprocessor's.

```cpp
#include "orion/Orion.h"
#include <frc/apriltag/AprilTagFieldLayout.h>

// Robot.h
orion::OrionVisionSim m_visionSim;   // construct only in simulation (see "Only in simulation")

// Robot.cpp
void Robot::SimulationInit() {
  m_visionSim.AddAprilTags(frc::AprilTagFieldLayout::LoadField(frc::AprilTagField::kDefaultField));
  // Same transforms as in robot code (OrionCamera::SetRobotToCamera), e.g. straight from CAD.
  m_visionSim.AddCamera("front", kRobotToFront, orion::SimCameraProperties::ThriftyCam());
  m_visionSim.AddCamera("rear", kRobotToRear, orion::SimCameraProperties::ThriftyCam());
}

void Robot::SimulationPeriodic() {
  m_visionSim.Update(m_driveSim.GetPose());   // the simulated TRUE pose, NOT the estimate
}
```

The rest of robot code is unchanged:

```cpp
for (const auto& obs : m_front.ReadObservations())
  m_estimator.AddVisionMeasurement(obs.RobotPose2d(), obs.timestamp, obs.StdDevs());
```

**Pass the true pose.** Feeding the estimator's own output back in hides every vision error, so
the estimator never gets tested. Use the drivetrain simulation's pose (physics, or odometry from
perfect simulated encoders).

**Alerts work too.** The simulator describes itself as a coprocessor, so `orion::OrionAlerts` finds a misspelt
camera name or an unplugged simulated camera (`SetEnabled(false)`) at your desk.

**Only in simulation.** The constructor publishes `/orion/sim/active` and the camera topics, so
create the simulator only when `frc::RobotBase::IsSimulation()` is true, for example as a
`std::optional<orion::OrionVisionSim>` that `SimulationInit()` fills. On a real robot those topics
would clash with the coprocessor's.

## What is simulated

Everything oriond does between the sensor and NetworkTables, so robot code faces the problems it
will face on the robot:

| | |
|---|---|
| **Frame timing** | Frames are captured at the camera's frame rate, independent of the 20 ms robot loop. Each frame uses the robot pose interpolated at its own capture instant (mid-exposure), not the pose at the time of the loop. |
| **Latency** | Per frame: exposure/2 + sensor readout and USB transfer, then decode, detect (more with more tags) and pose, each drawn with jitter. `latency_us` in the packet is capture → publish, as oriond reports it. The network delay to the robot comes on top, and a value appears in robot code only once its arrival time has passed. |
| **No queueing** | When processing is slower than the frame rate, frames wait in a one-frame slot and are replaced by newer ones (`frame_seq` gaps, `OrionCamera::GetDroppedFrames()`), like oriond's latest-value hand-off. Latency never grows. Random frame drops (USB hiccups) are optional. |
| **Timestamps** | The packet's capture time is the true capture time plus a small time-sync error (default 0.1 ms, 1 sigma). It is in the robot time base, so it goes straight into `AddVisionMeasurement`. `SetTimeSynced(false)` simulates a coprocessor that has not synchronised yet: the TIME_SYNCED flag is clear, the clock is in another time base, and `OrionCamera`'s default filter drops the frames. |
| **Detection** | A tag is found when all four corners are in the image (with a margin), it faces the camera within the maximum viewing angle (75°), and its quad covers at least the minimum area (150 px²). Corners get Gaussian pixel noise. Motion blur from robot motion during the exposure adds noise, and loses the tag when a corner moves more than 12 px. Random misses are optional. Tags are not occluded by the robot, other robots or field elements. |
| **Pose solve** | As `daemon/src/pose/pose_solver.cpp`: per tag, the best and the mirrored ("other IPPE") solution with their reprojection errors and the ambiguity ratio, so far head-on single tags really are ambiguous and the pose sometimes flips. Multi-tag: Levenberg-Marquardt on all corners. Single tag with no heading: the best solution, and the second one as `altRobotPose2d`. Heading-constrained: used when robot code publishes its gyro heading (`OrionRobotState::SetHeading`), with the same `auto` / `always` / `off` rule and the same 50 ms extrapolation limit. |
| **Uncertainty** | The covariance is propagated from the corner noise: σ²(JᵀJ)⁻¹, χ²-inflated, plus the model term (0.25 px). It is mapped to field-frame x, y and yaw, with the single-tag ambiguity inflation, the heading-constrained `std_theta = 1000`, the clamps and the validity rules (ambiguity > 0.2, reprojection > 20 px, pose outside the field) that oriond applies. The tests check that the claimed std devs and correlations match the actual error. |
| **Status** | `connected`, `fps` and `latency_ms` as oriond publishes them. `OrionCameraSim::SetEnabled(false)` unplugs the camera. |

Not simulated: images (nothing is rendered on the robot; see "Seeing what the camera sees"),
occlusion, rolling shutter, lighting, glare, tags partly outside the image, object detection
(`/orion/<cam>/objects`), recording, and the map-guided tracking modes.

## Camera properties

`orion::SimCameraProperties` holds the lens, the timing and the detection limits. Every field is
public. Chainable setters exist for the common ones:

```cpp
auto props = orion::SimCameraProperties::ThriftyCam();
props.SetCornerNoisePx(0.4);
props.detectMs = 8.0;                       // a slower coprocessor
props.SetCalibration(1600, 1304, 1012.3, 1011.8, 803.1, 648.9, {0.05, -0.08, 0, 0, 0.01});
```

| Preset | |
|---|---|
| `ThriftyCam()` | 1600x1304, 60 fps, ~77° horizontal, about 14 ms capture → publish (the default) |
| `ThriftyCam1600x1200()` | 1600x1200, 60 fps |
| `ThriftyCam800x600()` | 800x600, 100 fps, faster pipeline, shorter range |
| `UsbWebcam720p()` | 1280x720, 30 fps, 8 ms exposure (more motion blur), slower transfer |
| `Perfect()` | no noise, no latency, no blur: for testing geometry and robot logic |

| Field | Default | |
|---|---|---|
| `width`, `height`, `fx`, `fy`, `cx`, `cy`, `distortion` | ThriftyCam | pinhole + OpenCV k1 k2 p1 p2 k3. `SetFovDiagonalDeg` / `SetFovHorizontalDeg` for an ideal lens; `SetCalibration` to paste a real calibration |
| `calibrated` | true | the CALIBRATED flag |
| `fps` | 60 | |
| `exposureMs` | 1.0 | half of it is part of the latency; also sets the motion blur |
| `transferMs` / `transferStdMs` | 4.0 / 0.3 | sensor readout + USB: mid-exposure → frame in memory |
| `decodeMs` / `decodeStdMs` | 3.0 / 0.3 | MJPEG decode (0 for a GREY camera) |
| `detectMs` / `detectStdMs`, `detectPerTagMs` | 6.0 / 1.0, 0.25 | |
| `poseMs` | 0.3 | |
| `networkMs` / `networkStdMs` | 0.6 / 0.3 | coprocessor → robot, not part of `latency_us` |
| `frameDropProbability` | 0 | |
| `cornerNoisePx` | 0.3 | 1 sigma per axis |
| `minTagAreaPx` | 150 | |
| `maxViewAngleDeg` | 75 | |
| `maxDetectDistanceM` | none | |
| `tagMissProbability` | 0 | |
| `motionBlurNoiseFactor`, `maxMotionBlurPx` | 0.1, 12 | |
| `edgeMarginPx` | 2 | |

The coprocessor's pose settings are on the camera, with oriond's defaults:
`SetMultiTag`, `SetHeadingMode(kOff / kAuto / kAlways)`, `SetMaxAmbiguity` (0.2),
`SetMaxTagDistance` (8 m), `SetModelSigmaPx` (0.25), `SetHeadingSigma` (0.5°).
`SetSeed(n)` makes a camera's noise and jitter repeatable.

## Trying camera positions

`AddCamera` takes the robot → camera transform: x forward, y left, z up from the floor under the
robot centre. The camera looks along its own +x, and a positive pitch tilts it **down** (WPILib
convention; −15° pitch looks up). Copy the transform from CAD the same way you enter it on the
Orion dashboard.

* `AdjustCamera(name, transform)` moves a camera while the simulation runs, for a turret or
  elevator, or to compare positions in one session.
* `OrionCameraSim::VisibleTags(robotPose, tags)` returns the tags a camera would detect from a pose
  (no noise, no random misses), for automated checks of camera coverage over the field.
* `OrionCameraSim::AddFrameListener` gets every frame with its ground truth (`SimFrame`: the true
  robot and camera poses, the published estimate, the tag ids, the timing). Use it to measure the
  estimate's error for a candidate mount over a recorded auto path.

## Seeing what the camera sees

The simulator publishes everything a dashboard needs to draw each camera's view: the true camera
pose, the intrinsics and the detections (`docs/NT_SCHEMA.md`, "Simulation-only topics"). It does
not render images on the robot. A 3D dashboard renders the field from `camera_pose` with the field
of view from `camera_info`, which gives a better picture than a wireframe stream. It then draws the
detected corners from `observation` over it. Mayhem Studio's camera view uses these topics, live
over NetworkTables:

* `camera_pose` (struct Pose3d, field → camera, WPILib camera frame: x out of the lens, y left,
  z up) gives the viewpoint.
* `camera_info` = {width, height, fx, fy, cx, cy, k1, k2, p1, p2, k3}. The vertical field of view
  is `2·atan(height / (2·fy))`, the aspect ratio `width / height`. A camera-frame point
  (x, y, z) is at pixel `u = fx·(−y/x) + cx`, `v = fy·(−z/x) + cy` before distortion (origin top
  left, v down).
* `observation` corners are raw (distorted) pixels in the detector's order: bottom-left,
  bottom-right, top-right, top-left as seen in the image.

On a real robot oriond does not publish `camera_pose` or `camera_info`. There, the camera pose is
the robot pose combined with `/orion/<cam>/robot_to_camera`.

## Compared with PhotonVision's simulation

| PhotonVision | Orion |
|---|---|
| `VisionSystemSim` | `OrionVisionSim` |
| `PhotonCameraSim` | `OrionCameraSim` (from `AddCamera`) |
| `SimCameraProperties` (`setCalibration`, `setCalibError`, `setFPS`, `setAvgLatencyMs`, `setLatencyStdDevMs`, `setExposureTimeMs`) | `SimCameraProperties`, with per-stage latency (transfer, decode, detect per tag, pose, network) instead of one average |
| `visionSim.update(robotPose)` | `Update(robotPose)` |
| `adjustCamera` | `AdjustCamera` |
| raw / processed MJPEG streams (wireframe rendering) | `camera_pose` + `camera_info` + `observation` for a dashboard to render, e.g. Mayhem Studio |
| `getDebugField()` (Field2d) | `/orion/<cam>/pose` and `camera_pose` structs, visible in AdvantageScope or Studio |
| targets of any shape (`VisionTargetSim`) | AprilTags only, for now |

Orion's simulator also simulates things PhotonVision's doesn't: pipeline overload dropping frames
instead of queueing them, motion blur, the time-sync error and the unsynchronised state, the
mirrored single-tag solution and pose flips, the heading-constrained solve, and a measurement
covariance that matches the actual error.
