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
                          bit3 HEADING_CONSTRAINED, bit4 CALIBRATED
  u16  num_tags
  u32  frame_seq          increments per captured frame (gaps = dropped frames)
  i64  capture_time_us    server time base (same as the NT timestamp)
  u32  latency_us         capture → publish
  u32  exposure_us
  u16  image_width
  u16  image_height
  f32  fps                measured processing rate
  u32  reserved           = 0
  u32  reserved2          = 0

Robot pose block (100 bytes, present always; meaningful only if POSE_VALID)
  f64  x, y, z                    field → robot translation
  f64  qw, qx, qy, qz             field → robot rotation
  f32  reproj_error_px            RMS over all used corners
  f32  ambiguity                  0..1 (single-tag: best_err / alt_err; multi-tag: 0)
  f32  avg_tag_distance_m
  f32  tag_area_fraction          sum of tag areas / image area
  f32  std_x, std_y, std_theta    suggested measurement std devs (m, m, rad)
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

Coordinate conventions: everything published uses the **WPILib convention** (NWU: +x forward,
+y left, +z up). The camera frame is x out of the lens, y left, z up; the tag frame matches
`AprilTagFieldLayout` (x out of the tag's visible face). The field frame is the WPILib blue-origin
field frame. The OpenCV optical frame is internal only.

Sizes are fixed: total = 40 + 100 + 112·num_tags bytes. A reader must reject a payload whose
length does not match or whose version is unknown.

### Convenience / debugging topics (also capture-timestamped)

| Topic | Type | Notes |
|---|---|---|
| `/orion/<cam>/pose` | `struct:Pose3d` (publish the `/.schema/struct:Pose3d` etc. schemas) | field→robot, only when valid; shows directly in AdvantageScope |
| `/orion/<cam>/tag_ids` | `int[]` | |
| `/orion/<cam>/tag_poses` | `struct:Pose3d[]` | field poses of seen tags from the layout, for AdvantageScope |
| `/orion/<cam>/fps` | `double` | 5 Hz |
| `/orion/<cam>/latency_ms` | `double` | capture → publish, 5 Hz |
| `/orion/<cam>/connected` | `boolean` | |
| `/orion/<cam>/tracking_mode` | `string` | every processed frame: `"full"`, `"tracked"` or `"fallback_full"` (temporal tag tracking; see `docs/API.md` `TrackingStatus`) |
| `/orion/<cam>/recording/frame_index` | `int` | every recorded frame, capture-timestamped |
| `/orion/<cam>/recording/file` | `string` | basename of the current recording, `""` when idle |
| `/orion/status/version` | `string` | |
| `/orion/status/time_sync_rtt_us` | `int` | |
| `/orion/status/cpu_temp_c` | `double` | |
| `/orion/status/heartbeat` | `int` | increments at 1 Hz |

## Robot → coprocessor (published by `orionlib`)

| Topic | Type | Notes |
|---|---|---|
| `/orion/robot/fms_attached` | `boolean` | optional; `DriverStation.isFMSAttached()`. While true (and `network.fieldMode` is `auto`), oriond enforces the competition bandwidth budget on its HTTP traffic (see `docs/API.md` Settings.network) |
| `/orion/robot/heading` | `double[]` `{yaw_rad, yaw_rate_rad_s}` | gyro heading in the field frame, `sendAll`, ≥ 50 Hz, NT timestamp = sample time. The daemon keeps a 1 s buffer and interpolates at capture time for the heading-constrained solve; it extrapolates at most 50 ms past the newest sample, so the robot must **flush** (`NetworkTableInstance.flush()`) after publishing: ntcore's server otherwise forwards its own publishers' values to clients only every 100 ms, and about a third of frames then get no heading constraint (measured, WPILib 2026.2.2 and 2027-alpha-6). |
| `/orion/robot/enabled` | `boolean` | drives auto-record |
| `/orion/robot/match` | `string` | e.g. `2027casj_qm42` — used in recording names; empty if unknown |
| `/orion/robot/alliance` | `string` | `red` / `blue` / `` |
| `/orion/control/record` | `boolean` | manual record request |
| `/orion/<cam>/robot_to_camera` | `double[7]` `{x,y,z,qw,qx,qy,qz}` | optional override of the dashboard-configured transform (lets code be the source of truth) |
| `/orion/control/allowed_tag_ids` | `int[]` | optional tag filter; empty = all |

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
