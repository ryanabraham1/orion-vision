# Orion Vision — NetworkTables schema (v1)

The daemon is an NT4 **client** (identity `orion-<hostname>`). Server: an explicit host, or
WPILib's `SetServerTeam` candidate list for the team number (`10.TE.AM.2`, `172.22.11.2`,
`roboRIO-TEAM-FRC.local` / `.lan` / `.frc-field.local`, `172.26.0.1`, `172.27.0.1`, `172.30.0.1`,
`robot.local`; see `docs/API.md` Settings), all tried on every reconnect, port 5810. All topics live
under `/orion/`.
`<cam>` is the camera's configured nickname (`[a-zA-Z0-9_-]+`).

All timestamps on published values are **capture time in the server time base** (microseconds),
not publish time. All multi-byte binary fields are little-endian. Units: metres, radians, pixels.

## Coprocessor → robot

### `/orion/<cam>/observation` — type `raw`, type string `orion.obs.v1`

One value per processed frame (also when zero tags are seen, so the robot can tell the camera is
alive). `sendAll = true`, `keepDuplicates = true`, `periodic = 0.005`, and the client flushes right after
setting it.

```
Header (40 bytes)
  u8   version            = 1
  u8   flags              bit0 TIME_SYNCED, bit1 POSE_VALID, bit2 MULTI_TAG,
                          bit3 HEADING_CONSTRAINED, bit4 CALIBRATED,
                          bit5 COVARIANCE (std_x / std_y / std_theta and corr_* below are the
                          measurement covariance propagated from the per-corner uncertainty;
                          clear = distance heuristic, corr_* = 0)
  u16  num_tags
  u32  frame_seq          increments per captured frame (gaps = dropped frames)
  i64  capture_time_us    server time base (same as the NT timestamp)
  u32  latency_us         capture → publish
  u32  exposure_us
  u16  image_width
  u16  image_height
  f32  fps                measured processing rate
  i16  corr_xy            correlation of the robot pose errors, x 32767 (-32767..32767):
  i16  corr_xtheta        cov(a,b) = corr_ab / 32767 * std_a * std_b. 0 unless COVARIANCE.
  i16  corr_ytheta        (These 8 bytes were reserved = 0 before 0.3; an older reader ignores them.)
  u16  reserved           = 0

Robot pose block (100 bytes, present always; meaningful only if POSE_VALID)
  f64  x, y, z                    field → robot translation
  f64  qw, qx, qy, qz             field → robot rotation
  f32  reproj_error_px            RMS over all used corners
  f32  ambiguity                  0..1 (single-tag: best_err / alt_err; multi-tag: 0)
  f32  avg_tag_distance_m
  f32  tag_area_fraction          sum of tag areas / image area
  f32  std_x, std_y, std_theta    measurement std devs (m, m, rad) in the field frame, ready for
                                  addVisionMeasurement. With COVARIANCE: sqrt of the diagonal of
                                  the planar pose covariance (see "Uncertainty" below)
  f32  alt_x, alt_y, alt_yaw      second-best planar pose (single-tag only; NaN otherwise)
  u16  num_tags_used
  u16  reserved                   = 0

Per tag (112 bytes each, num_tags entries, sorted by id)
  i16  id
  u8   hamming
  u8   flags                      bit0 used in robot pose, bit1 in field layout
  f32  decision_margin
  f32  corners[8]                 x0,y0 … x3,y3 raw (distorted) pixel coords, detector corner order
  f32  area_px
  f32  ambiguity
  f32  tx, ty, tz                 camera → tag translation (best solution)
  f32  qw, qx, qy, qz             camera → tag rotation (best)
  f32  reproj_error_px            best
  f32  alt_tx, alt_ty, alt_tz
  f32  alt_qw, alt_qx, alt_qy, alt_qz
  f32  alt_reproj_error_px
```

A tag whose pose could not be solved (no calibration for the mode, a degenerate quad) has a zero translation, the
identity rotation and an error of 0 in both solutions; `orionlib` gives no `cameraToTag` for it.

Coordinate conventions: everything published uses the **WPILib convention** (NWU: +x forward,
+y left, +z up). The camera frame is x out of the lens, y left, z up; the tag frame matches
`AprilTagFieldLayout` (x out of the tag's visible face). The field frame is that of the field layout
selected on the dashboard: the blue-side corner for the 2025/2026 layouts, the field centre with +x toward
the blue wall for the `-centered` ones and for WPILib 2027 field files. The OpenCV optical frame is internal only.

Sizes are fixed: total = 40 + 100 + 112·num_tags bytes. A reader must reject a payload whose
length does not match or whose version is unknown.

#### Uncertainty

With `COVARIANCE` set, `std_*` and `corr_*` describe the covariance of (x, y, yaw) of the
field → robot pose, as oriond computes it:

* **Included:** each corner's pixel covariance from the detector's edge fit (an isotropic 0.3 px
  fallback when the detector has none), plus a model term added in quadrature
  (`pose.modelSigmaPx`, default 0.25 px: calibration and tag print / placement error), propagated
  through the undistortion. The pose is the weighted least-squares solution; its covariance is
  (JᵀWJ)⁻¹, multiplied by χ²/dof when the residuals are larger than the corners claimed (never
  shrunk), and mapped to the robot's planar pose through the robot → camera transform.
* **Single tag:** all three std devs are multiplied by `1 + 10·ambiguity`, because the local
  covariance says nothing about the other IPPE solution.
* **Heading-constrained** (`HEADING_CONSTRAINED`): `std_theta` = 1000 (the yaw came from your gyro;
  do not feed it back) and both yaw correlations are 0. The x/y covariance includes the gyro
  heading uncertainty (`pose.headingSigmaDeg`, default 0.5°) pushed through the camera's lever arm.
* Std devs are clamped to [0.005, 1000]; correlations are unchanged by the clamp.
* **Not included:** choosing the wrong IPPE solution (a flipped single-tag pose is wrong by far
  more than its covariance; use `ambiguity`); time-sync error times robot speed (a 1 ms capture-time
  error at 4 m/s is 4 mm, and more while turning); a wrong robot → camera transform or field layout;
  rolling-shutter and motion blur effects that the edge fit does not see.

Validated in simulation only (exact synthetic geometry, corner noise drawn from the stated
covariances): the mean normalised estimation error squared is about 2.6–3.0 for 3 dof (ideal 3) and
about 1.9 for the heading-constrained x/y (ideal 2), near and far (`daemon/tests/test_pose.cpp`).
It has not been checked against real camera data yet.

With `COVARIANCE` clear (pose not valid, `pose.weightedSolve` false, or a degenerate solve), the
std devs are the distance heuristic used before 0.3 and `corr_*` are 0.

### `/orion/<cam>/objects` — type `raw`, type string `orion.objects.v1`

Neural-network object detections (see `docs/OBJECT_DETECTION.md`). Published only while object
detection is enabled on the camera: one value per frame the NPU processed, **also when zero objects
are seen**. Object detection runs beside the AprilTag pipeline at its own rate, so `frame_seq`
skips the frames the NPU did not take. Values are published in capture order; a result that
finishes after a newer one was already published is dropped. Same publish options as
`observation`.

```
Header (72 bytes)
  u8   version            = 1
  u8   flags              bit0 TIME_SYNCED, bit1 CALIBRATED (the camera has a calibration for this
                          mode: n* fields are valid and positions may be)
  u16  num_objects        0..64
  u32  frame_seq          camera frame the detections belong to (same counter as observation)
  i64  capture_time_us    server time base (same as the NT timestamp)
  u32  latency_us         capture → publish
  u32  inference_us       time the NPU spent on this frame
  u16  image_width
  u16  image_height
  f32  fps                measured object-detection result rate
  f32  focal_px           (fx + fy) / 2 of the calibration; 0 when not CALIBRATED
  f32  r2c[7]             robot → camera transform used for the positions: x, y, z, qw, qx, qy, qz
  u32  model_hash         FNV-1a (32 bit) of the model id; changes when another model is selected
  u32  reserved           = 0

Per object (72 bytes each, num_objects entries, sorted by confidence, highest first)
  u16  class_id           index into /orion/<cam>/object_classes
  u8   flags              bit0 BEARING_VALID   n* fields are valid (camera calibrated)
                          bit1 POSITION_VALID  rx, ry, rz and range_std_m are valid
                          bit2 CLIPPED         the box touches the image border (object partly out of view)
                          bit3 GROUND          the ground-plane solve contributed to the position
                          bit4 SIZE            the known-size solve contributed to the position
                          bit5 FLOOR_CONTACT   no geometry is known for this class: the position is the
                                               point on the floor under the bottom edge of the box
  u8   reserved           = 0
  u32  track_id           stable while this camera keeps tracking the object; never 0
  f32  confidence         0..1
  f32  x1, y1, x2, y2     bounding box, raw (distorted) image pixels, x1 < x2, y1 < y2
  f32  ncx, ncy           box centre, undistorted normalized image coordinates (see below)
  f32  nx1, ny1           x of the undistorted left-edge midpoint, y of the top-edge midpoint
  f32  nx2, ny2           x of the undistorted right-edge midpoint, y of the bottom-edge midpoint
  f32  rx, ry, rz         robot → object position, robot frame, metres
  f32  range_std_m        1-sigma uncertainty of the camera → object distance
  u16  age_frames         results this track has been seen in (saturates at 65535)
  u16  reserved           = 0
```

Total = 72 + 72·num_objects bytes; a reader must reject any other length or version. Fields that
are not valid (`n*` without `BEARING_VALID`; `r*` and `range_std_m` without `POSITION_VALID`) are
NaN.

**Normalized coordinates** are pinhole coordinates after undoing the lens distortion, in the
OpenCV optical frame (x right, y down, z = 1 along the optical axis). The ray through `(nx, ny)`
in the WPILib camera frame (x out of the lens, y left, z up) is `(1, −nx, −ny)`. So the bearing of
the box centre is `yaw = atan2(−ncx, 1)` (positive = left, counter-clockwise like every WPILib
angle) and `elevation = atan2(−ncy, sqrt(1 + ncx²))` (positive = up). `orionlib` computes these.

**Position** (`rx, ry, rz`): the object's centre in the robot frame (origin on the floor at the
robot centre, x forward, y left, z up), solved by oriond from the calibration, the robot → camera
transform and the class geometry stored with the model. The method and its limits are specified in
`docs/OBJECT_DETECTION.md` ("3D position"); `orionlib` implements the same solve so robot code can
redo it with its own geometry. The field position is `robotPose ∘ (rx, ry, rz)` with the robot pose
**at `capture_time_us`** (`poseEstimator.sampleAt`), which `orionlib` also does.

### Convenience / debugging topics (also capture-timestamped)

| Topic | Type | Notes |
|---|---|---|
| `/orion/<cam>/pose` | `struct:Pose3d` (publish the `/.schema/struct:Pose3d` etc. schemas) | field→robot, only when valid; shows directly in AdvantageScope |
| `/orion/<cam>/tag_ids` | `int[]` | |
| `/orion/<cam>/tag_poses` | `struct:Pose3d[]` | field poses of seen tags from the layout, for AdvantageScope |
| `/orion/<cam>/fps` | `double` | 5 Hz |
| `/orion/<cam>/latency_ms` | `double` | capture → publish, 5 Hz |
| `/orion/<cam>/connected` | `boolean` | false when the camera delivers no frames, is disabled or renamed, or oriond stops. It cannot turn false when the coprocessor loses power: also check the age of `observation` (`OrionCamera::IsConnected()` does) |
| `/orion/<cam>/tracking_mode` | `string` | every processed frame: `"full"`, `"tracked"` or `"fallback_full"` (temporal tag tracking; see `docs/API.md` `TrackingStatus`) |
| `/orion/<cam>/object_classes` | `string[]` | retained; labels of the active object-detection model, index = `class_id`. Published when the model (or its labels) changes |
| `/orion/<cam>/object_poses` | `struct:Pose3d[]` | field positions of the detected objects (identity rotation), for AdvantageScope. Only while the robot publishes `/orion/robot/pose` (oriond needs the robot pose at capture time); rate-limited like the other convenience topics |
| `/orion/<cam>/recording/frame_index` | `int` | every recorded frame, capture-timestamped |
| `/orion/<cam>/recording/file` | `string` | basename of the current recording, `""` when idle |
| `/orion/status/version` | `string` | |
| `/orion/status/time_sync_rtt_us` | `int` | |
| `/orion/status/cpu_temp_c` | `double` | |
| `/orion/status/heartbeat` | `int` | increments at 1 Hz |

### Coprocessor topics: `/orion/devices/<id>/…`

One entry per coprocessor, so that robot code and the other coprocessors see who is on the robot. `<id>` is
the MAC address of the first Ethernet interface without colons (else another interface's, else the machine id;
the environment variable `ORION_DEVICE_ID` overrides it). Published at 1 Hz, not retained. An entry whose
`heartbeat` has not changed for 5 s (3.5 s in `OrionAlerts`) is gone.

| Topic | Type | Notes |
|---|---|---|
| `name` | `string` | device name (`Settings.hostname`) |
| `version` | `string` | oriond version |
| `protocol` | `int` | version of this schema, currently 1. The robot library has the same number (`OrionVersion.h`) and reports a mismatch. Raised for incompatible changes only |
| `heartbeat` | `int` | increments at 1 Hz |
| `cameras` | `string[]` | names of the enabled cameras |
| `warnings` | `string[]` | what is wrong, as text for the drivers, at most 32: `Status.warnings`, and `<camera>: <warning>` for every camera |
| `field_layout` | `string` | the field layout poses are computed with |
| `time_synced` | `boolean` | |

Two coprocessors with the same device name or the same camera name warn about each other: two cameras
with one name would mix their measurements in the same topics. A camera cannot be named `status`, `robot`,
`control`, `sim` or `devices`.

### Bandwidth per topic

Measured (`daemon/tests/bandwidth_measure.py`, part c): bytes on the wire from the NT server to a
client subscribed with `sendAll`, NT4 framing included (TCP/IP headers not), one camera at 60 fps
with 8 tags in view. `n` = tags in the frame.

| Topic | Rate | Bytes / value | Mbit/s (60 fps, 8 tags) |
|---|---|---|---|
| `observation` | every frame | 19 + 140 + 112·n (1055 at n = 8) | 0.506 |
| `pose` | every frame with a valid pose | 72 | 0.035 |
| `tag_ids` | every frame | ~15 + n for ids < 128 (23 at n = 8) | 0.011 |
| `tag_poses` | every frame | ~18 + 56·n (466 at n = 8) | 0.225 |
| `tracking_mode` | every frame | 22 | 0.011 |
| `fps`, `latency_ms` | 5 Hz | 44 | 0.002 each |
| `connected` | 1 Hz | 115 (first value incl. announce) | 0.001 |

Two cameras at 60 fps, everything under `/orion/` subscribed: 0.20 Mbit/s with 0 tags,
0.92 with 4 and 1.57 with 8. `Settings.network.ntConvenienceHz` limits the convenience topics
(`pose`, `tag_ids`, `tag_poses`, `tracking_mode`): at 10 Hz the 8-tag total drops to 1.10 Mbit/s,
and with 0 (off) to 1.02 Mbit/s. `observation` is always published every frame. The ntcore default
subscription options (no `sendAll`, 100 ms periodic) gave the same byte counts as `sendAll`.

Unsubscribed topics cost nothing on a client's link: a client with no subscription received
0 bytes/s, and one subscribed only to `/orion/status/` received about 0.001 Mbit/s, while oriond
published 1.57 Mbit/s to the server. NT4 servers only forward values (and announcements) for
topics a client subscribes to. The robot-side link (coprocessor to roboRIO, usually wired) always
carries everything oriond publishes.

### Simulation-only topics (`orion::OrionVisionSim`, `docs/SIMULATION.md`)

While robot code runs the vision simulator, it publishes every topic above that `OrionCamera` reads
(`observation`, `pose`, `tag_ids`, `fps`, `latency_ms`, `connected`), the same way oriond does. It
describes itself as the coprocessor `/orion/devices/sim`, and publishes the following, so a dashboard can render each camera's view. oriond does not publish
these.

| Topic | Type | Notes |
|---|---|---|
| `/orion/sim/active` | `boolean` | true while a simulator runs |
| `/orion/<cam>/camera_pose` | `struct:Pose3d` | true field → camera pose at capture time, WPILib camera frame (x out of the lens, y left, z up); every frame, capture-timestamped |
| `/orion/<cam>/camera_info` | `double[11]` | `{width, height, fx, fy, cx, cy, k1, k2, p1, p2, k3}`: pinhole intrinsics in pixels and OpenCV distortion; once a second |
| `/orion/<cam>/sim/robot_to_camera` | `double[7]` | `{x, y, z, qw, qx, qy, qz}` the mount the simulator uses; on change and once a second |



| Topic | Type | Notes |
|---|---|---|
| `/orion/robot/fms_attached` | `boolean` | optional; `DriverStation.isFMSAttached()`. While true (and `network.fieldMode` is `auto`), oriond enforces the competition bandwidth budget on its HTTP traffic (see `docs/API.md` Settings.network) |
| `/orion/robot/heading` | `double[]` `{yaw_rad, yaw_rate_rad_s}` | gyro heading in the field frame, `sendAll`, ≥ 50 Hz, NT timestamp = sample time. The daemon keeps a 1 s buffer and interpolates at capture time for the heading-constrained solve; it extrapolates at most 50 ms past the newest sample, so the robot must **flush** (`NetworkTableInstance.flush()`) after publishing: ntcore's server otherwise forwards its own publishers' values to clients only every 100 ms, and about a third of frames then get no heading constraint (measured, WPILib 2026.2.2 and 2027-alpha-6). |
| `/orion/robot/pose` | `double[]` `{x_m, y_m, yaw_rad, vx_mps, vy_mps, omega_rad_s}` | optional; the robot's fused pose estimate (in the frame of the field layout selected on the dashboard) and field-relative velocity, `sendAll`, ≥ 50 Hz, NT timestamp = sample time, flushed like `heading`. A 3-element value means zero velocity. Used only to predict where tags will appear in the image (map-guided detection, `docs/API.md` Tracking); it never enters the pose solve. Kept in a 1 s buffer, interpolated at capture time, extrapolated at most 50 ms with the velocity. Without it oriond falls back to its own last vision pose advanced by the gyro heading. |
| `/orion/robot/enabled` | `boolean` | drives auto-record |
| `/orion/robot/match` | `string` | e.g. `2027casj_qm42` — used in recording names; empty if unknown. When robot code leaves it empty, oriond builds it from what every WPILib robot publishes under `/FMSInfo` (WPILib 2027: `/DriverStation`) (`EventName`, `MatchType`, `MatchNumber`: `<year><event>_<p\|qm\|e><number>`, the year from oriond's clock, left out before 2020), so recordings on a field are named by match with no robot code |
| `/orion/robot/alliance` | `string` | `red` / `blue` / `` |
| `/orion/control/record` | `boolean` | manual record request |
| `/orion/<cam>/robot_to_camera` | `double[7]` `{x,y,z,qw,qx,qy,qz}` | optional override of the dashboard-configured transform (lets code be the source of truth) |
| `/orion/control/allowed_tag_ids` | `int[]` | optional tag filter; empty = all |
| `/orion/<cam>/fps_limit` | `double` | optional; process at most this many frames per second, 0 = no limit. Limits below 1 count as 1. Skipped frames are not decoded, but count in `frame_seq` |
| `/orion/<cam>/enabled` | `boolean` | optional; false pauses processing. The camera keeps streaming, so true resumes within a few frames. Both are ignored while a calibration collects frames, and forgotten when the robot disconnects |
| `/orion/robot/field_layout` | `double[]` | optional; the AprilTag layout robot code uses: `{length_m, width_m}`, then `{id, x, y, z, qw, qx, qy, qz}` per tag. Only compared with the layout selected on the dashboard (more than 5 mm or 0.5° apart gives a warning) |

## Time sync

Standard NT4: binary frame `[-1, 0, <type int>, <client local time µs>]` → server answers
`[-1, <server time µs>, <type>, <echoed client time>]`. See `docs/ARCHITECTURE.md` for the filter.
On the roboRIO the NT server time **is** FPGA time, so `capture_time_us / 1e6` is directly
comparable with `Timer.getFPGATimestamp()`.

## Preferred time sync: Orion UDP time server (`orionlib`)

NT's own ping shares a TCP/WebSocket queue with all other NT traffic, which inflates and skews
round-trip times. `orionlib` therefore runs a tiny UDP responder on the robot, **port 5809**,
on its own thread, sent to the host the NT session is connected to (while NT is down: every
candidate, keeping the first that answers). The daemon uses it whenever it answers and falls back to NT4 time sync
otherwise (`Status.nt.syncSource` = `"udp"` or `"nt"`). The same min-RTT filter applies to both.

All fields little-endian.

```
Ping  (client → robot, 16 bytes)
  u8[4] magic        = "ORTS"
  u8    version      = 1
  u8    type         = 1
  u16   reserved     = 0
  i64   client_time_us        client monotonic clock at send

Pong  (robot → client, 32 bytes)
  u8[4] magic        = "ORTS"
  u8    version      = 1
  u8    type         = 2
  u16   reserved     = 0
  i64   client_time_us        echoed
  i64   server_time_us        robot time (same clock as NT server time / FPGA time) at receive
  u32   epoch                 random, chosen when the responder starts
  u32   reserved     = 0
```

`offset = server_time_us − rtt/2 − client_send_time` (the robot stamps when the ping arrives, i.e. at
client time `client_send_time + rtt/2`). A changed `epoch`, or a server time that
moves backwards, means robot code restarted: the client discards its sample window and
re-acquires immediately (pings every 20 ms until 10 good samples are in), and counts a sync step.
Normal cadence: every 250 ms for the first 5 s, then every 1 s.
