# tools/

Offline tools that work on what `hyperiond` writes. Python 3 standard library only, unless noted.

## `hyperion-sync` — line recordings up with robot logs

Each recorded frame carries two capture times: coprocessor `CLOCK_MONOTONIC` (the MKV timestamps
are `capture_mono_us − startMonoUs`) and robot/FPGA time (`capture_server_us` in
`<camera>.frames.csv`, valid when `synced` = 1). Robot logs are stamped in robot time. While a
recording runs, the daemon also publishes `/hyperion/<camera>/recording/frame_index` with each
frame's capture time as its NT timestamp, so a `.wpilog` that captures NT (WPILib
`DataLogManager.logNetworkTables`, AdvantageKit) holds the same mapping.

```sh
# AdvantageScope video offset (log time of video time 0), sync quality, drops
tools/hyperion-sync info recordings/20261203-141502_2027casj_qm42/
tools/hyperion-sync info recording.zip --camera front --log robot.wpilog   # cross-check with the log
tools/hyperion-sync info recording.zip --json

# constant-frame-rate video aligned to log time (frame j = log time START + j/fps)
tools/hyperion-sync export recording.zip --camera front --fps 50 -o front-50fps.mp4
tools/hyperion-sync export rec/ --camera front --fps 50 --start 132.40 --end 145.0 -o clip.mkv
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

Tests: `.deps/py/venv/bin/python tools/tests/test_hyperion_sync.py` (also `ctest -R tools`):
builds a VFR MJPEG MKV with jitter, dropped frames and unsynced frames plus a `.wpilog`, and
checks the offset, the log cross-check and every output frame of 30/50/120 fps exports.
`daemon/tests/e2e.py` additionally runs `info` on a real recording downloaded from the daemon.
