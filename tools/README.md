# tools/

Offline tools that work on what `oriond` writes. Python 3 standard library only, unless noted.

## `orion-sync` — line recordings up with robot logs

Each recorded frame carries two capture times: coprocessor `CLOCK_MONOTONIC` (the MKV timestamps
are `capture_mono_us − startMonoUs`) and robot/FPGA time (`capture_server_us` in
`<camera>.frames.csv`, valid when `synced` = 1). Robot logs are stamped in robot time. While a
recording runs, the daemon also publishes `/orion/<camera>/recording/frame_index` with each
frame's capture time as its NT timestamp, so a `.wpilog` that captures NT (WPILib
`DataLogManager.logNetworkTables`, AdvantageKit) holds the same mapping.

```sh
# AdvantageScope video offset (log time of video time 0), sync quality, drops
tools/orion-sync info recordings/20261203-141502_2027casj_qm42/
tools/orion-sync info recording.zip --camera front --log robot.wpilog   # cross-check with the log
tools/orion-sync info recording.zip --json

# constant-frame-rate video aligned to log time (frame j = log time START + j/fps)
tools/orion-sync export recording.zip --camera front --fps 50 -o front-50fps.mp4
tools/orion-sync export rec/ --camera front --fps 50 --start 132.40 --end 145.0 -o clip.mkv
```

`REC` can be a recording directory, a single sidecar `.json`, or the zip downloaded from the
dashboard (`GET /api/v1/recordings/{id}/download`).

**info** prints, per camera, *video time 0 = log time X s*. In AdvantageScope, load the video and
set its offset so that the video starts at X s on the log time line. With `--log`, the offset is
computed again from the `frame_index` entries in the robot log and the difference is printed (it
should be 0 µs; a difference means the robot log and the recording disagree about time — e.g.
the log was written by another robot program run). Exit status 1 if no offset can be determined
(no time-synced frame and no matching log entries).

**export** writes a constant-frame-rate video in which output frame *j* shows the newest camera
frame captured **at or before** log time `START + j/fps` (sample-and-hold; a frame from the
future is never shown, so the video never runs ahead of the robot data). By default `START` is
the first frame's log time rounded up to the output grid, so output frame times are exact
multiples of `1/fps` and line up with a 50 Hz robot loop. Dropped camera frames repeat the
previous frame. `.mkv` output is MJPEG (`--quality`, default 3); `.mp4` is H.264 (`--codec` to
override). Needs ffmpeg: on `PATH`, `--ffmpeg /path/to/ffmpeg`, or the `imageio-ffmpeg` package.
`--dry-run` prints the ffmpeg command.

Caveats

* Frames recorded before the first successful time sync have `synced` = 0 and are ignored for the
  offset (their robot-time column is only an estimate). A recording with no synced frame can
  still be placed with `--log` if the robot log captured `frame_index`.
* If the robot clock stepped during a recording (robot reboot) the offset is not constant; `info`
  warns (`offset varies by …`) and the per-frame robot times in `frames.csv` remain the truth.
* Recordings cut by a crash or power loss (`"interrupted": true`) work as-is: the CSV is flushed
  per frame and the MKV is playable up to the cut.

Tests: `.deps/py/venv/bin/python tools/tests/test_orion_sync.py` (also `ctest -R tools`):
builds a VFR MJPEG MKV with jitter, dropped frames and unsynced frames plus a `.wpilog`, and
checks the offset, the log cross-check and every output frame of 30/50/120 fps exports.
`daemon/tests/e2e.py` additionally runs `info` on a real recording downloaded from the daemon.

## `orion-mount-calib` — solve the robot→camera transform from a recording

Instead of tape-measuring each camera, record the robot driving and turning in front of field
AprilTags and solve every camera's `robotToCamera` from the recording (and the robot log).

```sh
# drive around the field, turning, with a robot log that captured NT (gyro + odometry)
tools/orion-mount-calib recordings/20261214-101500/ --log robot.wpilog
# no robot log: spin the robot in place (centre fixed) in front of tags; hold yaw at a known value
tools/orion-mount-calib rec.zip --spin --init front=0.3,0.1,0.45,0,-15,0 --fix yaw
# options: --camera NAME, --field 2025-reefscape-welded | layout.json, --json, -o report.json,
#          --pose-entry /RealOutputs/Odometry/Robot (struct:Pose2d), --heading-absolute, --detections cache.json
```

**Dependencies** (not standard library): `numpy`, `scipy`, `opencv-python` (or
`opencv-python-headless`, ≥ 4.7 for `cv2.aruco.ArucoDetector`). Tested with numpy 2.5,
scipy 1.18, opencv-python-headless 5.1 on Python 3.12. Set up with
`uv venv --python 3.12 .venv && uv pip install --python .venv numpy scipy opencv-python-headless`.
The tool reuses `orion-sync` (next to it) for the recording and `.wpilog` reading.

**What it does.** Tags are detected in the MKV frames with OpenCV's aruco AprilTag dictionary
(the frame's `num_tags` column picks the frames worth decoding, `--max-frames` per camera, 800 by
default), corners are undistorted with the recording's calibration, and one sparse
Levenberg–Marquardt problem (Huber loss) is solved for

* a planar robot pose (x, y, yaw) per used frame — the floor is flat, so robot z = roll = pitch = 0;
* one 6-DOF robot→camera transform per camera;
* an odometry scale factor (a wheel-radius error would otherwise leak into the lever arm);

minimising tag-corner reprojection error against the field layout (WPILib `AprilTagFieldLayout`
JSON, the built-in names are the files in `daemon/resources/fields/`), plus, from the log,
gyro yaw increments and odometry translation increments (robot frame) between consecutive frames
in time, with noise that grows with distance, time and rotation. Frames are put on the log's time
line with `capture_server_us` (or, for unsynced frames, the log's `frame_index` entries). The
initial guess is the recording's configured `robotToCamera`, with height / roll / pitch replaced
by the vision consensus and yaw seeded from the gyro. Tag views whose corner RMS stays above
`--max-reproj` px are dropped and the problem is solved again.

**Observability.** Vision with the flat-floor constraint always gives the camera's height, roll and
pitch. The x / y offset needs the robot to rotate while its centre is tracked (odometry from the
log, or `--spin`); a gyro alone says how much the robot turned but not about which point. Yaw
needs odometry translation in the robot frame, an absolute field heading (`--heading-absolute`:
trust the logged `/orion/robot/heading` as the true field heading), or a known value
(`--init … --fix yaw`). In a pure spin without a log, yaw is not observable. Axes the data does not
pin down are reported as `NOT OBSERVED` (the value is then the initial guess) or
`poorly constrained` (1σ > 1 cm / 0.5°).

**Output**, per camera: the transform with its 1σ uncertainty (from the Gauss–Newton covariance,
scaled by the fitted residual level), reprojection RMS / median / p95 / max in px, number of frames
and tag views, how far the robot turned and drove, the fitted odometry scale, gyro / odometry
normalised residuals (≈ 1 means the noise model fits; much larger suggests a time offset or a
wrong log entry) and warnings. The `robotToCamera` object (WPILib convention, metres / degrees)
is printed ready to paste into `config.json`, as the body of `PUT /api/v1/cameras/{id}/config`,
and as a WPILib `Transform3d`.

Use `/orion/robot/pose` with care: it is the robot's fused estimate, so vision corrections show up
as jumps (the Huber loss absorbs a few). A pure wheel-odometry entry (`--pose-entry`, e.g.
AdvantageKit's odometry pose as `struct:Pose2d`) is better.

Tests: `python tools/tests/test_orion_mount_calib.py` (about 30 s, no camera or log needed):
checks the aruco → AprilTag corner order against tags rendered from
`detector/third_party/apriltag/tag36h11.c` at four rotations; projects the 2026 field's tags
through two known mounts (distorted camera model, 0.5 px noise) along a driven trajectory with gyro
drift, a 3 % odometry scale error and an odometry origin offset, and checks both mounts come back
within 1 cm / 0.3° with small reported uncertainty; checks a drive without rotation and a gyro-only
log flag x / y (and yaw) as not observed while z / roll / pitch stay exact; checks a spin in place
without a log (yaw fixed) recovers x / y; and runs the CLI end to end on rendered MJPEG frames in
an MKV with sidecars and a `.wpilog` (within 2 cm / 0.5°).
