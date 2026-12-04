# Future strategies: accuracy and performance

Status: **ideas only, nothing here is built.** Written 2026-12-04 as a list to revisit, ideally
after there are real measurements from an Orange Pi 5 and a ThriftyCam.

## Where we stand against NAPA

- NAPA's published detector median is 0.3-0.6 ms on one laptop core; Orion's is 2.9 ms on a
  comparable desktop core. NAPA's lead comes from a sparse grid that does not process most pixels.
  Orion processes every pixel and matches upstream AprilTag's detections.
- The corpora, resolutions and error metrics differ, so this is not a like-for-like comparison.
  See [`detector/docs/PRIOR_ART.md`](../detector/docs/PRIOR_ART.md).
- In Orion's own end-to-end bench, detection is about 5 ms of roughly 28 ms total latency
  (synthetic camera, so the remainder is not a real-hardware breakdown). A 0 ms detector would
  remove less than a fifth of that.

The edge is therefore unlikely to come from raw detector milliseconds. NAPA is a detector that
knows nothing about the robot or the field. Orion already receives the robot's heading and yaw
rate, holds the field layout, and runs two cameras.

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
- Worth having as an option; not an edge.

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
