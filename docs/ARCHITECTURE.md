# Orion Vision — Architecture & Contracts

Orion is an FRC AprilTag localisation system for the Orange Pi 5 (RK3588: 4x Cortex-A76 on
CPUs 4-7, 4x Cortex-A55 on CPUs 0-3). Goal: **full-resolution 1600x1200 (and 1600x1304) detection
at the camera's full 50-60 fps on two cameras at once, with the lowest possible latency and no
loss of accuracy versus the reference AprilTag 3 detector at `quad_decimate = 1`.**

It is optimised for the ThriftyCam (OmniVision OG02B1B, mono global shutter, 1600x1304 native,
60 fps, USB 3 UVC) but must work with any UVC camera (MJPEG, YUYV, GREY/Y8, NV12, any size).

## Repository layout and ownership

| Path | What | Owner |
|---|---|---|
| `detector/` | `orion_detect` static lib: the AprilTag detector, tests, benchmarks, synthetic dataset tools | detector agent |
| `daemon/` | `oriond`: capture, decode, pipeline, pose, NT4 + time sync, recording, config, HTTP API | platform agent |
| `calib/` | `orion_calib` static lib: calibration board detection + solver (OpenCV) | platform agent |
| `npu/` | `orion-npu`: the worker process that runs object-detection models on the RK3588 NPU through Rockchip's runtime (plain C, glibc), its protocol header and the mock runtime for tests. The rest of object detection is in `daemon/src/objdet/` | platform agent |
| `web/` | Dashboard SPA (Vite + React + TypeScript), built to `web/dist`, embedded into `oriond` | assigned in phase 2 |
| `robotlib/` | `orionlib` robot-side C++ library (header-only, WPILib C++) — the primary robot API | orchestrator |
| `tools/` | Offline tools (log/video sync, replay) | platform agent |
| `packaging/`, `.github/`, `scripts/`, `cmake/`, `docs/`, top-level `CMakeLists.txt` | Build, CI, deploy | orchestrator |

Rules for everyone working in this repo:

* Stay inside the paths you own. If you need a change elsewhere, write it in your final report.
* Commit early and often on `main`, staging **only your own paths** (`git add detector/` …,
  never `git add -A`). If `git` reports `index.lock`, wait a second and retry. Always push after
  committing. Do not rebase, do not amend other people's commits.
* Use your own build directory: `build/<component>-<variant>` (e.g. `build/detector-host`,
  `build/detector-arm64`). Never delete `build/` or `.deps/` wholesale.
* C++20, CMake + Ninja, warnings on (`-Wall -Wextra`), no exceptions thrown across the hot path.
* Third-party code must be permissively licensed (BSD/MIT/Apache/zlib). Pin versions. No GPL/LGPL
  statically linked. Record every dependency in `THIRD_PARTY.md` inside your component.

## Toolchain on the development machine (x86_64, no sudo, no ARM hardware)

```
. scripts/env.sh        # adds node 22, zig 0.13, qemu-aarch64 to PATH
```

* Host build: `cmake -S . -B build/<name> -G Ninja && cmake --build build/<name>`; system g++ 15 / clang++.
* ARM64 build: add `-DCMAKE_TOOLCHAIN_FILE=cmake/aarch64-zig.cmake` (zig cc, `-mcpu=cortex_a76`,
  static musl by default). Binaries run under `qemu-aarch64 ./binary` — CMake/CTest do this
  automatically through `CMAKE_CROSSCOMPILING_EMULATOR`. **QEMU validates NEON correctness, not
  speed.** Set `ORION_ZIG_TARGET=aarch64-linux-gnu.2.31` for a dynamic glibc release build.
* Prebuilt static OpenCV 4.12 (core, imgproc, calib3d, features2d, flann, objdetect) and
  libjpeg-turbo 3.1 are in `.deps/host/` (built by `scripts/bootstrap-deps.sh host`; the top-level
  CMake already puts it on `CMAKE_PREFIX_PATH`). `find_package(OpenCV REQUIRED COMPONENTS ...)`
  and `find_package(libjpeg-turbo)` / `turbojpeg` work. The detector library must NOT depend on
  OpenCV (tests/tools may).
* Python: `uv` is available (`uv venv`, `uv pip install`), system Python is 3.14 — prefer
  `uv venv --python 3.12` for wheels such as `pyntcore`, `opencv-python`, `numpy`.
* There are no cameras attached to this machine. Everything must be testable with synthetic and
  file-based sources.

## Runtime architecture (`oriond`)

One process, one pipeline per camera. **Never queue frames**: every hand-off is a
latest-value slot; if a consumer is slow, older frames are dropped and counted.

```
 V4L2 (mmap, DQBUF) ─► decode to gray ─► detect ─► pose ─► NT4 publish + flush        [A76 core(s)]
        │                    │              │         └──► latest-result slot ─► SSE / overlay
        │                    └──► latest-gray slot ─► preview JPEG encoder (only if watched) [A55]
        └──► compressed frame (refcounted) ─► recorder (MKV writer)                          [A55]
```

* **Capture**: V4L2 mmap streaming, 4 buffers. The timestamp is the kernel buffer timestamp
  (`CLOCK_MONOTONIC`, UVC start-of-exposure/first-packet stamp — check `V4L2_BUF_FLAG_TSTAMP_SRC_*`).
  Always dequeue until the newest buffer is in hand before processing.
  Camera identity is the stable `/dev/v4l/by-path` (and by-id) name so two identical ThriftyCams
  keep their roles across reboots.
  Known camera models have an entry in `camera/quirks.cpp` (by USB id and name): exposure range, modes that do not
  work, manual exposure that only holds after switching automatic exposure on and off. Orion turns dynamic
  frame rate, autofocus and stabilisation off unless the user saved a value, and does not write exposure, white
  balance or focus values while their automatic mode is on (drivers refuse them).
* **Decode**: MJPEG → gray, luma only (chroma is never decoded). By default (`jpegDecoder:
  "parallel"`) a decoder that splits each frame across the camera's two cores, with libjpeg-turbo
  (`JCS_GRAYSCALE`) behind it for anything it does not accept and the same pixels either way
  (`docs/PARALLEL_JPEG.md`); `jpegDecoder: "turbo"` uses libjpeg-turbo alone.
  YUYV/UYVY/NV12/GREY → gray with NEON kernels or zero-copy. An optional Rockchip MPP
  hardware JPEG decoder backend may be loaded with `dlopen` when present; it is not required.
* **Detect**: `orion::Detector` (see `detector/include/orion/detector.h`), one instance per
  camera, pinned to A76 cores. Default CPU plan for two cameras: camera 0 → CPUs 4,5; camera 1 →
  CPUs 6,7; everything else (HTTP, preview, recording, NT I/O) → CPUs 0-3. Pipeline threads use
  `SCHED_FIFO` when permitted.
* **Pose**: undistort corners with the camera calibration; single tag → IPPE-square (both
  solutions, reprojection errors, ambiguity ratio); ≥2 tags → multi-tag PnP on all corners against
  the field layout (WPILib `AprilTagFieldLayout` JSON), refined with LM; optional
  heading-constrained solve using the robot's gyro heading interpolated at the capture timestamp.
  Output: field→robot `Pose3d` using the configured robot→camera transform, plus per-tag
  camera→tag transforms, and suggested standard deviations.
* **Publish**: one atomic NT4 value per frame (see `docs/NT_SCHEMA.md`), timestamped with the
  capture time in the server's time base, flushed immediately.

### Object detection (`daemon/src/objdet/`, `npu/`)

Optional, per camera, beside the tag pipeline and never in its way (`docs/OBJECT_DETECTION.md`):

```
 capture thread ─► latest-frame slot (filled only when a worker waits) ─► object worker thread  [A55, or a free A76 pair]
                                                                            letterbox into shared memory
                                                                            orion-npu process ─ librknnrt.so ─ NPU core
                                                                            decode + NMS ─► tracks ─► 3D solve ─► NT4 + SSE
```

One worker thread and one `orion-npu` process per NPU core in use; the three cores are divided
between the cameras that have detection enabled. `oriond` stays a static musl binary: the vendor
runtime (a glibc library) lives in the worker process, which is a separate glibc build
(`scripts/package.sh`). Results are published in capture order as `orion.objects.v1`
(`docs/NT_SCHEMA.md`); `orionlib` decodes them, redo the 3D solve and keep a
field-frame object map.

### Time synchronisation (pose accuracy depends on this)

All internal time is `CLOCK_MONOTONIC` microseconds. Nothing depends on wall-clock time (the Pi
has no RTC).

1. **Capture time** `t_cap = t_v4l2 − exposure/2 − sensor_latency`, where `t_v4l2` is the kernel
   buffer timestamp, `exposure` is the current exposure time (read back from the control, for the
   mid-exposure instant), and `sensor_latency` is a per-camera constant (readout + USB transfer
   offset between mid-exposure and the kernel stamp) configurable in the dashboard, with a
   sensible ThriftyCam default. If the driver reports an unusable timestamp (zero / not
   monotonic), fall back to the DQBUF return time minus a measured frame-transfer estimate and
   flag the camera as `timestampSource: "dequeue"`.
2. **Clock offset to the robot**: the NT4 client runs the NT4 time-sync protocol (binary RTT
   message, topic id −1) immediately on connect and then every 2 s (every 250 ms for the first 5 s). Each
   exchange gives `offset = server_time + rtt/2 − local_time`. Keep a sliding window (≈ 30 samples)
   and use the offset from the **minimum-RTT** sample; reject samples whose RTT exceeds
   `min_rtt + 2 ms`; slew rather than step when the estimate moves by less than 1 ms, step
   otherwise (and count steps). Publish RTT, offset, jitter and "time since last good sync".
3. Every published value carries `t_cap + offset` as its NT timestamp (the roboRIO's FPGA time
   base, microseconds), so robot code can pass it straight to
   `SwerveDrivePoseEstimator.addVisionMeasurement`. Nothing is published on a new connection until
   the server has answered a time ping (one round trip), as WPILib's own client does: NetworkTables
   drops values older than a topic's newest, so a value stamped with a clock that is ahead (the
   roboRIO rebooted, or the coprocessor booted first) would silence its topic for minutes. When
   sync is lost later, observations are still published but with the `TIME_SYNCED` flag clear, and
   `orionlib` drops them by default.
4. The dashboard shows the whole latency budget per camera (exposure, transfer, decode, detect,
   pose, publish) and the time-sync quality, and warns when sync is stale.

### Recording

Recording must not cost the detection pipeline anything measurable.

* MJPEG cameras: the already-compressed frames are written as-is. Raw cameras: frames are JPEG
  encoded on the A55 cores (quality configurable; drop frames rather than back-pressure).
* Container: Matroska (`.mkv`, `V_MJPEG`), one file per camera per recording, **true per-frame
  timestamps** (variable frame rate), playable in VLC/ffmpeg/AdvantageScope.
* Sidecar `<name>.frames.csv`: `frame_index, capture_mono_us, capture_server_us, synced, exposure_us,
  num_tags, file_offset`. Sidecar `<name>.json`: camera, mode, calibration, time-sync state,
  match info, start time in both time bases.
* While recording, the daemon publishes `/orion/<cam>/recording/frame_index` and
  `/orion/<cam>/recording/file` over NT with capture-time timestamps, so any robot `.wpilog`
  (WPILib DataLogManager or AdvantageKit) that captures NT contains the exact mapping
  log-time ↔ video frame. `tools/orion-sync` uses either that or the sidecar to print the
  AdvantageScope video offset and can export a constant-frame-rate MP4/MKV aligned to log time.
* Triggers: dashboard button, NT `/orion/control/record`, auto-record while the robot is
  enabled (robot publishes `/orion/robot/enabled`). Retention: configurable max disk use,
  oldest recordings deleted first, never fill the disk below a reserve.

### Calibration (`calib/`)

ChArUco (default), chessboard and circle-grid boards via OpenCV. Live session API: the dashboard
shows the stream with detected board corners, a coverage heat-map, per-capture reprojection error,
auto-capture when the board is steady and adds coverage, outlier rejection, then solves
(`cv::calibrateCamera`, rational model optional) and reports RMS error and per-view errors.
Calibrations are stored per camera *and per resolution*, and can be imported/exported as JSON
(native format plus PhotonVision/calibdb-style import).

### Configuration and state

* Config: one JSON file `config.json` in the data dir (`/var/lib/orion` in production,
  `--data-dir` to override), written atomically (temp + fsync + rename), schema-versioned.
  It never stops the daemon: a bad value falls back to its default and costs only itself, a file that is not
  JSON is replaced by the newest usable of three backups (`config.json.bak-1..3`, the last files that loaded
  cleanly). The original is kept as `config.json.corrupt-N`, or `config.json.v<N>` when a newer oriond wrote
  it, and `Status.warnings` says what happened.
* Logs: `<data>/logs/oriond.log` and `oriond.1.log` … `oriond.4.log`, 2 MB each, written by a background thread
  (flushed every second, synced every 10 s and after an error).
* Layout: `<data>/config.json`, `<data>/calibrations/`, `<data>/fields/`, `<data>/recordings/`,
  `<data>/logs/`.
* The daemon must run without root for development (`--data-dir ./run --http-port 5800`) and
  must run with **no cameras and no robot** present (everything shows as disconnected).
* Camera sources are abstracted: `v4l2:<path>`, `file:<video or image dir>` (replay at a given
  fps, loops), and `synthetic:<scene>` (renders moving tags with known ground truth). The
  file/synthetic sources exist so the whole system is testable on a machine with no camera.

### Software updates

`app/updater.cpp` checks an uploaded release and starts `packaging/orion-update` in its own systemd unit, because
the installation stops oriond. The script copies `/opt/orion` to `/opt/orion.prev`, runs `install.sh`, and
puts the copy back unless the new version answers `GET /status` and stays up. The result is in
`<data>/updates/state.json`. `packaging/tests/test_packaging.py` runs this with a stand-in `systemctl`.

### HTTP API and dashboard

`docs/API.md` is the contract between the daemon and the dashboard. Default port 5800 (allowed
through the FRC field firewall). Static dashboard assets are embedded in the binary.

## Performance targets

Stated for Orange Pi 5, 1600x1200 gray input, `quad_decimate = 1`, two cameras running at once:

| Stage | Budget per frame |
|---|---|
| Decode (MJPEG luma-only, 1 A76 core) | ≤ 4 ms (0 for GREY, ≤ 0.5 ms YUYV) |
| Detect (≤ 2 A76 cores) | ≤ 8 ms typical FRC scene, ≤ 12 ms cluttered |
| Pose + publish | ≤ 0.5 ms |
| **End-to-end (kernel timestamp → NT flush)** | **≤ 14 ms**, so 60 fps is sustained with margin |

Because there is no ARM hardware in development, the detector agent maintains a host benchmark and
a conservative host→A76 scaling factor, and `orion-bench` (shipped in the package) reproduces
the numbers on the real Pi.
