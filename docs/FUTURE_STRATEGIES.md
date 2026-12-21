# Future strategies: accuracy and performance

Status: written 2026-12-04 as a list to revisit. Since then map-guided detection (1) and weighted
corners with a published covariance (2) were built (see `docs/API.md`, `tracking.mapGuided` and
`pose.weightedSolve`). The NAPA comparison and the latency profile below were measured on a desktop
with synthetic frames; nothing here was measured on an Orange Pi 5 or a ThriftyCam.

## Where we stand against NAPA in v0.5.0 (measured 2026-12-20)

New seeds, same harness and machine as below; NAPA v0.6.2 built for x86-64-v3. "Pattern" is the opt-in
whole-pattern detection (`detector.patternFit`, [`DESIGN.md` §11](../detector/docs/DESIGN.md)). Mean ms on 1 / 2 threads:

| scene | Orion default | Orion pattern | NAPA default (22 px) | NAPA 16 px |
|---|---|---|---|---|
| typical, 1600x1304 | 2.70 / 1.58 | 0.77 / 0.52 | 0.46 / 0.40 | 0.84 / 0.64 |
| clutter | 9.66 / 5.20 | 1.74 / 1.05 | 1.01 / 0.84 | 1.78 / 1.37 |
| far | 2.32 / 1.34 | 0.77 / 0.52 | 0.44 / 0.38 | 0.90 / 0.68 |
| noisy | 2.35 / 1.36 | 0.73 / 0.50 | 0.48 / 0.43 | 0.87 / 0.68 |
| accuracy set (800, all scenarios) | 11.52 / 6.40 | 0.91 / 0.60 | 0.41 / 0.35 | 0.82 / 0.63 |
| simulated drives, 1280x800 | 3.67 / 2.03 | 0.84 / 0.52 | 0.51 / 0.43 | 0.76 / 0.62 |

| tags found, no false or wrong ids anywhere | Orion default | Orion pattern | NAPA default (22 px) | NAPA 16 px |
|---|---|---|---|---|
| accuracy set, unoccluded tags | 49.4 % | 58.5 % | 45.9 % | 56.9 % |
| 8-12 px | 14.7 % | 47.9 % | 9.1 % | 42.5 % |
| 12-20 px | 51.0 % | 63.5 % | 38.2 % | 62.4 % |
| simulated drives, 1-cell white border | 72.8 % | 76.2 % | 77.2 % | 77.5 % |
| simulated drives, 2-cell white border | 74.5 % | 80.1 % | 77.5 % | 77.8 % |

Corner error on the tags all of them found (RMS): accuracy set 0.19 / 0.13 / 0.32 / 0.32 px, drives with the
1-cell border 0.27 / 0.08 / 0.20 / 0.19 px. NAPA had no lens calibration, and neither did Orion's detector.
NAPA is ahead on low-contrast and motion-blurred still images (44.9 % vs 40.9 %, 46.8 % vs 45.8 % of the
tags), on fast spins with a 1-cell border (53.3 % vs 49.4 %), and in time at its default setting.
Synthetic frames on a desktop only. The older comparison, before whole-pattern detection:

## Where we stood against NAPA before that (measured 2026-12-04)

Head-to-head on this repo's harness, [`detector/tools/napa_compare/`](../detector/tools/napa_compare/README.md):
the same PGM frames, the same pinned cores, the same timing code, scored against the synthetic ground
truth by the same matcher. AMD Ryzen 9 PRO 8945HS, 2 detector threads on 2 physical cores (CPUs 4,5),
governor powersave. NAPA v0.6.2 (C core, the authors' release flags). Frames are 1600x1304 bench scenes
(100 each; `noisy` is tuned to the real Orange Pi cam1 profile) and the first 600 frames of the
accuracy set (seed 1, all scenarios and lenses). Synthetic data only: no real camera, no Orange Pi.

| set (2 threads) | detector / config | p50 ms | p95 ms | recall % | FP | corner RMSE px* |
|---|---|---|---|---|---|---|
| typical | Orion main (decimate 1, wb 5) | 1.877 | | 99.28 | 0 | |
| | Orion branch as pushed (decimate 1.5, wb 25) | 1.902 | | 97.36 | 0 | |
| | **Orion now (decimate 1, wb 25)** | 1.627 | 2.53 | 99.28 | 0 | 0.066 |
| | NAPA default (min_tag_px 22) | 0.448 | | 97.60 | 0 | |
| | NAPA min_tag_px 16 | 0.80† | | 98.80 | 0 | 0.070 |
| clutter | Orion main / branch / now | 5.726 / 4.281 / 5.049 | 7.0 (now) | 89.75 / 81.10 / 89.75 | 0 | 0.104 |
| | NAPA default / 16 | 0.918 / – | | 80.81 / 91.77 | 0 | 0.082 |
| far | Orion main / branch / now | 1.617 / 1.610 / 1.360 | 2.16 (now) | 60.25 / 29.62 / 60.25 | 0 | 0.195 |
| | NAPA default / 16 | 0.422 / 0.800† | 0.60 / 0.93 | 40.00 / 79.75 | 0 | 0.112 |
| noisy | Orion main / branch / now | 4.591 / 1.761 / 1.413 | 17.8 / – / 2.29 | 95.42 / 91.08 / 95.42 | 0 | 0.109 |
| | NAPA default / 16 | 0.459 / – | | 90.84 / 98.07 | 0 | 0.118 |
| accuracy set (600) | Orion main / branch / now | 1.644 / 1.511 / 1.188 | 59.6 / 4.35 / 55.7 | 48.69 / 41.94 / 48.69 | 0 | 0.344 |
| | NAPA default / 16 | 0.348 / 0.604† | 0.66 / 1.36 | 45.86 / 55.51 | 0 | 0.526 |

\* On the tags both Orion-now and NAPA-16 found (so a detector is not penalised for finding harder
tags). The accuracy set has lens distortion and NAPA was run without a lens calibration, which biases
its corners there; on the undistorted bench scenes NAPA's corners are as good or better.
† measured while other jobs ran on the machine (recall is unaffected; the time is pessimistic).
No configuration produced a false positive or a wrong id on any set.

Accuracy set, recall per bucket (Orion now / NAPA default / NAPA 16): 8-12 px 5.9 / 5.6 / 17.8;
12-20 px 50.3 / 36.4 / 61.9; 20-40 px 69.7 / 70.6 / 73.5; tilt 65-80 deg 24.5 / 20.9 / 26.2;
low contrast 26.6 / 28.9 / 38.5; motion 41.2 / 43.0 / 46.1; defocus 43.6 / 44.4 / 46.1;
noise 57.0 / 54.5 / 64.7. The worst-case gap is the accuracy set's `noise` scenario: Orion 57 ms
p50 there, NAPA under 0.7 ms.

What explains it:

- **Speed** comes from NAPA's design (sparse grid, flat tiles skipped, cost proportional to dark runs,
  cheap shape rejection before any full-resolution work). Orion thresholds and segments every pixel.
- **Recall on small tags** is a back-end property, not a filter setting: letting Orion accept
  max_hamming 3 and decision margin 15 adds only 0.3-1.7 points; NAPA 16's edge sampling and line
  fit keep tags AprilTag-style segmentation loses (8-12 px: 18 % vs 6 %).
- Orion has no false positives at max_hamming 1; NAPA corrects up to 3 bits and still had none here.
  Real field footage (crowds, banners, robots) was not available to test that.

### Would a sparse-proposal mode on Orion's back-end pay? (prototype: oracle bound)

`orion-pgm-runner --rois-gt 0.3` gives Orion perfect, free proposals: it searches only the
ground-truth tag boxes (grown by 30 %) through `Detector::detect(rois)`. Recall is identical to the
full-frame run on every set (the ROI path is exact), so this is the most any proposal stage could
save. p50 / p95 ms, 2 threads (1 thread):

| set | full frame | oracle proposals |
|---|---|---|
| typical | 1.620 / 2.53 (2.73 / 4.42) | 0.904 / 1.49 (0.99 / 1.64) |
| clutter | 4.863 / 7.01 (8.99 / 13.2) | 1.248 / 1.95 (1.44 / 2.47) |
| far | 1.335 / 2.05 (2.29 / 3.65) | 0.249 / 0.45 (0.25 / 0.44) |
| noisy | 1.406 / 2.15 (2.40 / 3.74) | 0.751 / 1.33 (0.83 / 1.43) |
| accuracy set | 1.185 / 56.0 (1.94 / 102) | 0.516 / 2.03 (0.57 / 2.95) |

A real proposal stage costs time and can miss tags, so these are upper bounds. A real stage was not
built: the bound already shows where the value is.

### Verdict

- **Orange Pi end-to-end.** Measured on hardware: about 27 ms total, about 17 ms of it exposure + USB.
  An A76 core is roughly 1.9x slower than this Ryzen core (estimate), so with today's defaults
  detection is about 3 ms on a typical frame and 9-10 ms in heavy clutter. JPEG decode of large camera
  frames costs as much again (below).
- **Replacing the detector with NAPA (default settings): not worth it.** It saves 1-3.5 ms of about
  27 ms (4-13 %) on typical frames, but loses a third of the 12-20 px tags and half of the far ones.
- **NAPA's approach at min_tag_px 16: worth it for small/far tags and for the worst case.** It found
  more tags than Orion in every bucket here, about 2x faster at p50, and it bounds the pathological
  frames (Orion's p95 on the accuracy set is 56 ms on this machine, about 100 ms on a Pi, which costs
  frames). Its corner accuracy is mixed: better on far/clutter, worse with uncorrected lens
  distortion. Licence: NAPA is GPL-3.0-only (or commercial); Orion is MIT, so its code cannot be used.
  The ideas are public (docs/how-it-works.md in NAPA): an independent implementation of the small-tag
  back-end would be its own project, and must be proven on real footage for false positives first.
- **A proposal mode in front of Orion's back-end: worth it only to bound the worst case.** At best it
  saves about 0.7 ms on a typical frame (host; about 1.4 ms on a Pi, about 5 % of end-to-end) and
  gains no recall, because the small-tag loss is in the back-end. Tag tracking and map-guided hints
  already give most of that saving in steady play. Default stays off / not built.

## Strategies, ranked by expected edge

### 1. Map-guided detection

- The robot knows roughly where it is and Orion knows where every tag is on the field, so Orion
  can project each tag into the image before the frame arrives and search only those windows.
- The gyro yaw rate Orion already receives predicts how far tags shift during a spin, which is
  where tag tracking is weakest today (windows grow until most frames are full scans).
- A tag about to enter the view is predicted, not discovered, which removes the new-tag delay.
- Every reported tag is still computed by the exact pipeline; a periodic full scan is the safety
  net for a wrong pose estimate.
- Could reach NAPA-like detector times without skipping pixels blindly.
- Origin: own reasoning, not from a paper. Unproven.
- Needs: the robot's pose published to Orion (small robot-library addition); fallback to a full
  scan when the pose is stale or wrong. Builds on the tag-tracking code.

### 2. Real per-measurement uncertainty

- The sub-pixel edge fit already knows how confident it is in each corner. Carry that through the
  pose solve as weights and publish a proper covariance with each pose.
- Today the solver publishes an ambiguity ratio but no standard deviations, so teams hand-tune
  them by distance.
- Published support: Zea and Hanebeck (Fusion 2019) weight each corner by its fitted covariance in
  the pose estimator; a 2023 Sensors paper gives analytical variance models for planar markers.
- Improves the robot's fused pose, which matters more than detector time.

### 3. Joint two-camera solve

- Treat both cameras as one rig and solve a single pose from all tags in both views.
- One tag per camera normally gives two weak, ambiguous poses; solved together they give a much
  stronger one. Expected gain is largest when each camera sees only one or two tags.

### 4. Cut the non-detector latency

Measured (daemon `latencyMs`, synthetic 1600x1304 MJPEG camera, 60 fps, idle host): exposure 1.0,
transfer 16.3 (the synthetic camera's model), **decode 5.8**, detect 1.4, pose < 0.01, publish < 0.01,
total 24.5 ms; capture-to-process handoff about 0.1 ms. Decode is the only software cost outside the
detector that matters, and it is already luma-only (no chroma IDCT, upsampling or colour conversion).
Its time follows the compressed size, because Huffman decoding dominates and has no SIMD path: the
synthetic camera's 273 KB frames take 5.0 ms in a decode microbenchmark on one core, 41-64 KB frames
of the bench scenes 1.5-1.7 ms and 103 KB noisy ones 3.6 ms (this host's libjpeg-turbo is built
without SIMD; the aarch64 build has the NEON IDCT, so on the Pi entropy decoding is an even larger
share). The fast integer IDCT (JDCT_IFAST) saves only 11-13 % here and changes pixels, so it was not
adopted. Practical levers:

- **Smaller camera JPEGs:** if the camera exposes a compression-quality control, a lower quality
  shortens both USB transfer and decode. Must be checked against detection on real frames.
- **Two-core JPEG decode:** implemented and on by default (`jpegDecoder: "parallel"`,
  `docs/PARALLEL_JPEG.md`). Same pixels as libjpeg-turbo; on the host, decode in the daemon went
  from 3.3 ms to 2.1 ms against a libjpeg-turbo with SIMD, and CI's arm64 runner decodes a typical
  frame in 1.4 ms instead of 3.6 ms. Not yet measured on the Pi.
- **Windowed JPEG decode:** decode only the image rows covering the predicted windows. Pairs with
  strategy 1.
- **Hardware JPEG decode:** the RK3588 has a hardware decoder, but reports conflict on whether
  MJPEG decode is supported and no latency figures were found. Must be benchmarked on the Pi.
- **Raw mono from the ThriftyCam:** if the camera offers an uncompressed format at 60 fps, decode
  disappears. Needs `v4l2-ctl --list-formats-ext` from the real camera.

### 5. Opt-in sparse-grid mode with exact verification

- Matches NAPA's own technique: a sparse proposal stage, then the exact pipeline inside the
  candidate rectangles, with a full-resolution fallback. Design sketch is in `PRIOR_ART.md`
  ("If the sparse grid is needed").
- Measured bound (above): at most about 0.7 ms saved per typical frame, more in clutter, and the
  pathological p95 drops from 56 ms to about 2 ms; no recall gained. Worth it only to bound the worst
  case; not an edge.

### 6. A small-tag back-end (NAPA-style edge sampling), independently implemented

- The measured recall gap to NAPA at min_tag_px 16 (far tags 60 % vs 80 %, 8-12 px 6 % vs 18 %) is
  in the quad finding, not in the thresholds. Sampling each side at full resolution and fitting lines
  from a rough blob outline keeps tags that AprilTag's segmentation merges away.
- Must be clean-room (NAPA is GPL), must pass the accuracy gate's no-false-positive bar, and needs
  real field footage before it can be trusted.

## Considered and not recommended

- **YOLO tag proposals on the NPU (PhotonVision MLTag):** NPU inference alone costs more than
  Orion's whole detection time, small-tag recall is a risk, and there are licence complications.

## Suggested order

1 and 2 first, then 3. The combined claim would be: about as fast as NAPA in normal play with no
blind pixel skipping, better pose accuracy from weighting and the joint solve, and honest
uncertainty for the robot's pose estimator. Each part must be proven on the accuracy gate before
it is claimed.

## Sources

- Zea and Hanebeck, Fusion 2019: https://isas.iar.kit.edu/pdf/Fusion19_Zea.pdf
- Analytical Models for Pose Estimate Variance of Planar Fiducial Markers (Sensors 2023):
  https://www.ncbi.nlm.nih.gov/pmc/articles/PMC10300747/
- Analysis and Improvements in AprilTag Based State Estimation:
  https://www.ncbi.nlm.nih.gov/pmc/articles/PMC6960891/
- Kallwies and Forkel, ICRA 2020 (announcement only; results not read):
  https://www.unibw.de/tas-en/news/icra-2020-paper-determining-and-improving-the-localization-accuracy-of-apriltag-detection-accepted
- Frigate discussion on RK3588 hardware MJPEG decode:
  https://github.com/blakeblackshear/frigate/discussions/18033
- libv4l-rkmpp: https://github.com/JeffyCN/libv4l-rkmpp
