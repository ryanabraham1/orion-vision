# Orion Vision

High-frame-rate AprilTag localisation for FRC, built for the Orange Pi 5 and the ThriftyCam.

Orion runs the AprilTag pipeline on every pixel of a 1600x1200 frame, with no decimation, fast
enough to keep up with a 60 fps camera. It publishes time-synchronised robot poses over
NetworkTables, has a web dashboard for camera setup and calibration, and records match footage that
lines up with your robot logs.

> **Status: pre-release.** Everything below is tested on a desktop PC, in emulation and on a cloud
> ARM machine. Nothing has run on a real Orange Pi or a real camera yet. See
> [What is not verified yet](#what-is-not-verified-yet).

## Performance

Detection only, one 1600x1200 frame, same settings for both detectors (decimate 1, refine edges
on), measured with `orion-bench` on synthetic frames with exact ground truth.

![Detection time per 1600x1200 frame](docs/img/detect-time.svg)

| Scene | Threads | Orion | AprilTag 3 (upstream) | Speed-up |
|---|---|---|---|---|
| Typical (about 4 tags) | 1 | 2.9 ms (344 fps) | 96 ms (10.4 fps) | 33x |
| Typical | 2 | 1.7 ms (592 fps) | 52 ms (19.4 fps) | 30x |
| Clutter (about 7 tags, 4x the edges) | 1 | 10.0 ms (100 fps) | 65 ms (15.4 fps) | 6.5x |
| Clutter | 2 | 5.4 ms (185 fps) | 37 ms (26.7 fps) | 6.9x |

Measured on a Ryzen 9 PRO 8945HS (a desktop-class CPU, p50 over 300 frames). The Orange Pi 5 is
slower: the current estimate on two Cortex-A76 cores is 5.1-7.7 ms for a typical scene and
14.6-21.9 ms for the clutter scene. That estimate comes from instruction counts under emulation,
not from hardware; run `orion-bench` on your Pi for the real number.

### Accuracy

The speed does not come from skipping pixels. With sub-pixel refinement turned off, Orion's output
is bit-identical to upstream AprilTag 3.4.5 on all 2000 frames of the accuracy gate, apart from one
extra tag that only Orion finds. With refinement on, which is the default, corners are more accurate
than upstream's.

![Corner error against ground truth](docs/img/corner-error.svg)

| Dataset | Tags found, Orion / upstream | Corner error RMS, Orion / upstream | False positives | Wrong IDs |
|---|---|---|---|---|
| Typical scene (24 frames, 98 tags) | 97 / 97 | 0.060 / 0.085 px | 0 / 0 | 0 / 0 |
| Clutter scene (24 frames, 166 tags) | 148 / 148 | 0.169 / 0.206 px | 0 / 0 | 0 / 0 |
| Accuracy gate (2000 frames, 8317 tags) | 48.86 % / 48.85 % | 0.402 / 0.666 px | 0 / 0 | 0 / 0 |

The accuracy gate deliberately includes tags that no detector can read (8 px tags, 80 degree
tilt, heavy blur and occlusion), which is why recall on it is around 49 % for both. It runs in CI
on x86-64 and on ARM64, and detector results are bit-identical across the two.

All of this is synthetic data. Real ThriftyCam footage has not been tested.

### Where the speed comes from

- **Run-based segmentation.** Pixels are classified 64 at a time with NEON or AVX2 into bitmasks,
  and connected regions are built from runs of pixels instead of pixel by pixel.
- **Edge-proportional work.** Boundary points are generated from overlapping run pairs, so cost
  follows the number of edges in the image, not its area.
- **Contrast floor.** Regions whose contrast is too low to ever produce an accepted tag are
  dropped before segmentation. This is the largest single win and can be switched off.
- **Fixed parallel strips.** The frame is split into strips across threads, with identical output
  for any thread count.
- **No allocation per frame.** Every buffer is reused after warm-up.

Details, including what was taken from prior work such as NAPA and what was not, are in
[`detector/docs/DESIGN.md`](detector/docs/DESIGN.md) and
[`detector/docs/PRIOR_ART.md`](detector/docs/PRIOR_ART.md).

### Tag tracking

Once tags have been seen, Orion searches only the windows where each tag is expected in the next
frame, plus a band that sweeps the rest of the image for new tags. It is on by default and can be
switched off per camera in the dashboard.

Detection time per 1600x1200 frame on simulated sequences, two threads, same desktop PC. These
sequences are much busier than the scenes in the table above, so compare off with on, not with
that table.

| Sequence | Tracking off, p50 / p99 | Tracking on, p50 / p99 |
|---|---|---|
| Typical scene, driving | 25.6 / 26.4 ms | 9.4 / 15.8 ms |
| Typical scene, spinning | 24.7 / 27.9 ms | 15.8 / 27.6 ms |
| Clutter scene, driving | 15.1 / 16.4 ms | 6.8 / 11.4 ms |
| Clutter scene, spinning | 15.8 / 18.3 ms | 14.2 / 17.8 ms |
| Clutter scene, static | 15.0 / 15.6 ms | 6.0 / 9.7 ms |

What it does and does not guarantee:

- Every tag reported from a tracked frame is bit-identical to the full-frame result. Across 6720
  simulated frames at three resolutions, no tracked tag was lost and none differed.
- No frame costs more than a full scan: when the windows would cover more than 85 % of the image,
  the frame is simply a full scan. Fast spins therefore gain little.
- A new tag is not seen until the band or a full scan reaches it: no delay at the median, 4 frames
  at p95, 8 frames (133 ms) at worst at 1600x1200.
- A tracked tag that jumps further than its search area can be missed for one frame; the next
  frame is a full scan. A strict setting removes that case at the cost of worse worst-case latency.

Details are in [`detector/docs/DESIGN.md`](detector/docs/DESIGN.md), section 10.

### End-to-end pipeline

With two synthetic 1600x1200 cameras at 60 fps on the same desktop PC, both cameras hold 60.0 fps.
Timestamps reach the robot with a median error of about 10 microseconds against the robot clock,
and pose error against ground truth is about 1 mm median.

## Network bandwidth

FRC field radios limit each team to 7 Mbit/s. Pose data is small (0.2 to 1.6 Mbit/s for two cameras
at 60 fps, depending on how many tags are visible), but camera previews are not: the default
800x600 preview measures about 3.6 Mbit/s in a normal scene and a full 1600x1200 preview over
50 Mbit/s.

- **At home** there is no limit, so previews run at whatever quality you pick.
- **On the field** Orion keeps previews under a competition budget (default 4 Mbit/s) by lowering
  their frame rate, size and quality. Detection, pose data and recording are never touched.
- Field mode switches on automatically when the robot reports it is attached to the field system.
  Robot code must call `UpdateFromDriverStation()` (or `SetFmsAttached(...)`) for that (see [`robotlib/README.md`](robotlib/README.md));
  it can also be forced on or off under Settings.

## What is in the box

| Component | What it does |
|---|---|
| `oriond` | The daemon: V4L2 capture, JPEG decode, detection, pose estimation, NetworkTables 4, time sync, recording, HTTP API and the embedded dashboard |
| Dashboard | Camera setup, live preview, calibration, recordings and settings, served by `oriond` on port 5800 |
| Object detection | Optional, per camera: runs the same `.rknn` YOLO models PhotonVision takes on the Orange Pi's NPU beside the tag pipeline, and solves each object's position relative to the robot and on the field. [`docs/OBJECT_DETECTION.md`](docs/OBJECT_DETECTION.md) |
| `orion-npu` | The small worker process that runs those models through Rockchip's runtime |
| `robotlib/` | Header-only C++ robot library for WPILib 2026 and the 2027 (SystemCore) alpha, with a vision simulator for robot simulation ([`docs/SIMULATION.md`](docs/SIMULATION.md)) |
| `orion-bench` | Detector benchmark for measuring your own hardware |
| `tools/orion-sync` | Aligns recorded video with a `.wpilog` for AdvantageScope |

The live preview draws each detected tag's outline and ID. Its **2D / 3D** switch (top right, remembered
per browser) also draws each tag's estimated pose, once the camera is calibrated for the current
resolution: a cube standing on the tag and its x (red), y (green) and z (blue) axes, projected with the
same lens model the pose solver uses. Ambiguous single-tag poses are dashed and dimmed.

![3D tag overlay on a synthetic camera](docs/img/tag-overlay-3d.png)

## Install on an Orange Pi 5

Download the release tarball, copy it to the Pi, then:

```sh
tar xzf orion-vision-<version>-linux-arm64.tar.gz
cd orion-vision-<version>
sudo ./install.sh
```

The dashboard is then at `http://<pi-address>:5800`. Set your team number under Settings; Orion
finds the robot the same way WPILib does (`10.TE.AM.2`, the USB address, then mDNS names).

To measure detector speed on the Pi:

```sh
/opt/orion/bin/orion-bench --scene typical --threads 2 --pin 4,5
/opt/orion/bin/orion-bench --scene clutter --threads 2 --pin 4,5
```

## Robot code

```cpp
#include <orion/Orion.h>

orion::OrionRobotState orion;          // publishes heading, enabled state, match info
orion::OrionCamera front{"front"};

void RobotPeriodic() {
  orion.SetHeading(gyro.GetRotation2d(), yawRate);
  for (auto& obs : front.ReadObservations()) {
    poseEstimator.AddVisionMeasurement(obs.robotPose.ToPose2d(), obs.timestamp);
  }
}
```

See [`robotlib/README.md`](robotlib/README.md) and [`docs/NT_SCHEMA.md`](docs/NT_SCHEMA.md).

## Building from source

```sh
. scripts/env.sh
scripts/bootstrap-deps.sh host        # OpenCV and libjpeg-turbo, built once
cmake -S . -B build/host -G Ninja -DCMAKE_BUILD_TYPE=Release -DORION_BUILD_TESTS=ON
cmake --build build/host
(cd build/host && ctest)
scripts/package.sh                    # cross-compiles the Orange Pi tarball
```

Architecture and contracts: [`docs/ARCHITECTURE.md`](docs/ARCHITECTURE.md),
[`docs/API.md`](docs/API.md), [`docs/NT_SCHEMA.md`](docs/NT_SCHEMA.md).

## What is not verified yet

- **Real hardware.** No run on an Orange Pi 5, no real ThriftyCam, no real roboRIO or SystemCore.
  The camera's formats and controls are assumed from third-party notes.
- **Frame rate on the Pi.** The Pi figures above are estimates. Heavily cluttered scenes are
  expected to exceed the 12 ms detection budget on two cores.
- **The installer and updates.** `install.sh` and `orion-update` have not been run on a real Pi, only in a
  test directory with a stand-in for `systemctl`.
- **Camera quirks.** The table of known USB cameras comes from other projects' notes; no entry has been tried with
  the camera itself.
- **Object detection on a real NPU.** Tested end to end with a stand-in for Rockchip's runtime
  only. No model has been run on an RK3588 through Orion, so its speed there is unknown.
- **Calibration with a physical board.** Tested against rendered boards only.

## License

Orion's own code is under the [MIT licence](LICENSE). Third-party components keep their own
licences, listed in [`detector/THIRD_PARTY.md`](detector/THIRD_PARTY.md),
[`daemon/THIRD_PARTY.md`](daemon/THIRD_PARTY.md), [`calib/THIRD_PARTY.md`](calib/THIRD_PARTY.md) and
[`npu/THIRD_PARTY.md`](npu/THIRD_PARTY.md). Object detection uses Rockchip's closed-source NPU
runtime library `librknnrt.so`. It is not Orion's and not in this repository, but the release
package and the SD-card image carry a copy, under Rockchip's own licence, with the licence text
next to it (see [`docs/OBJECT_DETECTION.md`](docs/OBJECT_DETECTION.md), "Installing the runtime").
The SD-card images also contain Armbian and Debian software under their own licences.

## Flashable SD-card image

Instead of installing by hand, you can flash a ready-made image with Orion already installed
(Orange Pi 5 and 5B): `orion-vision-<version>-<board>.img.xz` from the releases page, written with
balenaEtcher or Raspberry Pi Imager. Then open `http://orion.local:5800`. Default login is
`orion` / `orion` (change it). The images are built and checked by CI but have not been booted on a real
Orange Pi yet. See [`docs/IMAGE.md`](docs/IMAGE.md).
