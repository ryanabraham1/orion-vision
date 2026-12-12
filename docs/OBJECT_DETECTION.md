# Object detection on the NPU

Orion can run a YOLO object-detection model on the RK3588's neural processing unit (NPU) next to
the AprilTag pipeline, publish the detections over NetworkTables, and turn each detection into a
3D position relative to the robot and on the field.

> **Not tested on hardware yet.** There is no Orange Pi on the development machine. Everything up
> to the Rockchip runtime is tested: model handling, pre- and post-processing, the worker process
> and its protocol, the 3D solve, the libraries, and the whole path through the real `oriond` with
> a stand-in for the runtime (`npu/tests/mock_rknnrt.c`). The worker is checked against the real
> `librknnrt.so`'s symbols and struct layouts, and the real library loads in it under emulation.
> Nobody has run a model on a real NPU through Orion yet, and none of the speeds below are
> measured on an Orange Pi. Treat the first run as a test and report what happens.

## Models: the same files PhotonVision takes

Orion loads the `.rknn` files PhotonVision uses on the Orange Pi 5, unchanged:

* Ultralytics **YOLOv5, YOLOv8 and YOLO11** detection models, converted for **RK3588** with
  Rockchip's export (PhotonVision's `rknn_conversion.ipynb` notebook produces exactly this).
* Any input size the model was converted with (PhotonVision requires 640x640; Orion reads the size
  from the model).
* Quantized (int8) models are the fast path. A non-quantized model also runs, slower.

Upload a model on the dashboard (**Settings → Object detection models**) or with
`POST /api/v1/models`. Orion needs the same three facts PhotonVision asks for, and fills in what
it can:

| | Where it comes from |
|---|---|
| YOLO version | the upload form, else the file name (a PhotonVision convention, or any name with a part such as `yolo11n`), else the model's own output tensors (YOLOv8 and YOLO11 have the same outputs, so such a model is recorded as `yolov8`; it runs the same). When the model is loaded its outputs decide how it is decoded; a declared version that does not match them is reported as a warning |
| Labels | a `-labels.txt` file picked with the model, the PhotonVision export file name, or typed in |
| Input size | read from the model itself |

File names understood: `name-640-640-yolov8n.rknn` with `name-640-640-yolov8n-labels.txt` (the
PhotonVision 2025 convention) and `name-RKNN-YOLOV8-640x640-label1_label2….rknn` (what
PhotonVision's "export model" button writes; the digits it appends to the last label are dropped).
Any other name works too. The model's id is the part of the file name before those fields.

A file that is not an RKNN model, or one converted for another chip (`rk3566`, `rk3568`, ...), is
refused at upload with the reason.

Models are stored in `<data>/models/` as `<id>.rknn` plus `<id>.json` (metadata) and are included
in the configuration export. A `.rknn` file copied into that directory by hand, PhotonVision
style with its `-labels.txt` beside it, is picked up as well.

### What the model must look like

These are the layouts Rockchip's YOLO export produces, the only ones PhotonVision supports too:

| Layout | Outputs |
|---|---|
| YOLOv5 | 3 tensors `[1, 3·(5 + classes), H, W]` at strides 8 / 16 / 32, sigmoid applied in the model, the standard anchors |
| YOLOv8 / YOLO11 | per stride a box tensor `[1, 4·reg, H, W]` (DFL) and a class-score tensor `[1, classes, H, W]`, optionally a score-sum tensor `[1, 1, H, W]`: 6 or 9 outputs |

A plain ONNX-style export (one `[1, 4 + classes, 8400]` output) is not supported, as in
PhotonVision. Orion says so when it loads such a model.

## How it runs

```
capture thread ──► latest-frame slot ──► object worker threads (one per NPU core)
                                           │  letterbox into shared memory
                                           ▼
                                     orion-npu process (one per NPU core) ── librknnrt.so ── NPU
                                           │  output tensors in shared memory
                                           ▼
                                     decode + NMS ─► track ─► 3D solve ─► NT publish, dashboard
```

* The AprilTag pipeline is not touched. The capture thread hands a frame over only when a worker
  is waiting for one (the check is two atomic reads per frame), nothing queues, and if the NPU is
  slower than the camera, frames are skipped, not delayed.
* The worker threads run on the A55 cores, away from the tag pipelines. With a single camera the
  A76 pair the second camera would use is free, and they run there instead.
* The Rockchip runtime is closed source and needs glibc, so it lives in a small separate process,
  `orion-npu`, one per model instance. The image and the output tensors are exchanged through
  shared memory, not copied through a pipe. If the process crashes or hangs, oriond restarts it;
  tag detection keeps running. The processes end with oriond, also when oriond is killed.
* **Parallel NPU cores.** The RK3588 NPU has three cores. One model instance on one core does
  roughly 50 to 60 inferences per second for an `n`-size model at 640x640 (PhotonVision's own
  benchmark: 15 to 20 ms). Orion starts one instance per core (`parallelism`), each taking the
  newest frame as it becomes free, so an `s`-size model can still keep up with a 60 fps camera.
  With two cameras the three cores are shared between them.
* Results are published in capture order. One that finishes after a newer one was already
  published is dropped (counted as `stale`).
* Latency per result is still one inference: capture, input preparation, NPU, decode. On the
  development PC (not an Orange Pi) preparing a 1600x1200 frame for a 640x640 model takes about
  0.9 ms from the gray frame, 2 ms from YUYV and 6 ms from MJPEG (the JPEG has to be decoded a
  second time, in colour), and decoding the outputs with NMS under 0.1 ms. Expect several times
  that on an A55 core.

Things done to keep it fast: the quantized output tensors are scanned as integers against a
threshold converted once (NEON, 16 cells at a time, skipping cells that cannot pass), only
candidate cells are dequantized, the box distribution uses a lookup table instead of `exp`, the
colour JPEG is decoded directly at 1/2, 1/4 or 1/8 size, and the resize runs as a vertical blend
the compiler vectorizes followed by a two-tap horizontal pass.

### Input

The frame is scaled to fit the model input with its aspect ratio kept, centred, and the rest
padded with gray (value 114): a letterbox, as PhotonVision does. Three-channel models get RGB.

`color` in the camera's object-detection settings chooses what is fed in:

* `gray`: the grayscale frame the tag detector already decoded, copied to all three channels.
  No extra decode. This is what a mono camera (ThriftyCam) gives.
* `color`: the camera frame decoded again in colour (MJPEG is decoded at reduced size; the cost
  is on the object worker's core, not on the tag pipeline's).
* `auto` (default): colour when the camera mode has colour (MJPEG, YUYV, UYVY, NV12), gray for
  GREY modes.

A model trained on colour images works on a mono camera only as well as its training data lets it.
For a mono camera, train on grayscale images.

## Detections

Each result holds up to `maxDetections` objects, sorted by confidence: class, confidence, bounding
box in image pixels, and a `trackId` that stays the same while the camera keeps seeing the same
object. Boxes are matched from one result to the next per class, by overlap with where the object
is predicted to be from its motion in the image (so a small fast object keeps its id), and an
object that is missed for up to 0.4 s gets its id back.

`confidence` and `nms` mean what they mean in PhotonVision: the minimum score, and the overlap
(IoU) above which the weaker of two boxes of the same class is removed.

## 3D position

A bounding box is a direction, not a position. With the camera calibrated and its mounting
(robot → camera transform) set, Orion solves a position for every object. Two measurements are
available, and by default both are used.

All of this is implemented identically in oriond, in `orionlib` (C++) and in the Java library.
The inputs are in the `orion.objects.v1` packet (`docs/NT_SCHEMA.md`), so robot code can redo the
solve with its own numbers.

### Class geometry

Per class, stored with the model (dashboard: the model's "Object sizes"):

| | |
|---|---|
| `widthM` | real width of the object as the camera sees it (a ball: its diameter) |
| `heightM` | real height |
| `centerHeightM` | height of the object's centre above the floor when it lies on the floor. Default `heightM / 2` |

All optional, each between 0 and 10 m. Without any, the position is the **floor contact**
estimate below.

### Rays

For a box with undistorted normalized coordinates `ncx, ncy, nx1, ny1, nx2, ny2` (see the NT
schema), the rays in the camera frame (x out of the lens, y left, z up) are

```
centre  c = (1, −ncx, −ncy)        bottom  b = (1, −ncx, −ny2)
left    l = (1, −nx1, −ncy)        right   r = (1, −nx2, −ncy)
top     t = (1, −ncx, −ny1)
```

`θw` is the angle between `l` and `r`, `θh` the angle between `t` and `b`. With the robot → camera
transform `(R, p)`: a ray `d` becomes `R·d` in the robot frame, and the camera is at `p` (the robot
frame's origin is on the floor, z up). `û` is the unit vector of `R·c`.

### Ground plane

The object's centre is at a known height `h = centerHeightM`. The centre ray is intersected with
the horizontal plane `z = h`:

```
s = (h − p.z) / û.z          range_g = s          position = p + s·û
```

Valid when `s > 0`, `|û.z| ≥ sin(2°)` (a ray almost parallel to the floor gives no usable
distance) and `range_g ≤ 20 m`. Its uncertainty:

```
σφ² = max(1.5 / focal_px, 0.03·θh)² + (0.5°)²        (box centre noise, mounting angle error)
σ_g = range_g · sqrt(1 − û.z²) / |û.z| · σφ
```

This is the accurate one when the camera looks down at the object, and it degrades fast as the ray
flattens (a far object seen from a low camera).

### Known size

The object's real width `W` (or height `H`) and its angular size give the distance directly:

```
range_w = W / (2·tan(θw / 2))        range_h = H / (2·tan(θh / 2))
```

Each is used only if that dimension is known and the box does not touch the image border on that
axis (an edge within 1 px of the border counts as touching: `x1 ≤ 1` or `x2 ≥ width − 1` for the
width, likewise for the height). With both, `range_s` is their mean; it is valid up to 20 m. The
position is `p + range_s·û`. Uncertainty:

```
σ_s = range_s · max(2 / (focal_px · θ), 0.06)        (θ = the angular size used; the larger σ of the two)
```

This works at any height (an object in the air, a camera level with the object) but is only as good
as the box is tight, about 6 % of the distance at best.

### Fusion (`solve: "auto"`)

When both are valid, the two ranges are combined by their variances along the centre ray:

```
range = (range_g / σ_g² + range_s / σ_s²) / (1 / σ_g² + 1 / σ_s²)
σ     = sqrt(1 / (1 / σ_g² + 1 / σ_s²))
position = p + range·û
```

With one valid, that one is used. With neither, the object has a bearing and no position.

`solve: "ground"` and `"size"` force a method; `"off"` publishes bearings only. In `ground` mode a
class without a centre height (no `centerHeightM` and no `heightM`) gets the floor-contact
estimate, also when its width is known. In `size` mode a class without a width or height gets no
position.

### Floor contact (no geometry)

With no geometry for the class, the bottom ray `b` is intersected with the floor `z = 0`. The
result is the point where the object touches the floor nearest the camera, not its centre, and is
flagged `FLOOR_CONTACT`. Same validity limits and `σ` formula as the ground plane (with the bottom
ray).

### Field position

```
field = robotPose(capture time) ∘ position        x_f = X + cos(θ)·rx − sin(θ)·ry
                                                  y_f = Y + sin(θ)·rx + cos(θ)·ry        z_f = rz
```

The robot pose must be the one **at the capture time**, not the current one: at 3 m/s a 40 ms old
detection is 12 cm off otherwise. Use the pose estimator's history (`poseEstimator.sampleAt(t)`);
the libraries take that function directly.

### What the numbers do not cover

* The box centre is not exactly the projection of the object's centre for a non-spherical object
  seen at an angle, and a partly hidden object gives a box that is too small (too far by size,
  shifted by ground plane). `CLIPPED` marks boxes cut by the image border; occlusion by other
  objects is not detected.
* A wrong camera mounting angle is the largest error of the ground-plane solve: 1° at 3 m from a
  camera 0.5 m up is about 30 cm. `σ` assumes 0.5°.
* `σ` is a model with fixed noise assumptions, not a measured covariance. It ranks detections and
  weights a filter sensibly; it has not been validated against real data.

## Robot code

Java:

```java
OrionCamera intake = new OrionCamera("intake");

// in periodic():
for (OrionObjectFrame frame : intake.readObjectFrames()) {
  for (OrionObject obj : frame.objects()) {
    if (!obj.positionValid()) continue;
    Translation3d robotRelative = obj.robotToObject();
  }
  // field positions, using the pose the robot had when the frame was captured
  tracker.update(frame, poseEstimator::sampleAt);
}
Optional<OrionObjectTracker.Track> nearest = tracker.nearest(poseEstimator.getEstimatedPosition(), "fuel");
```

C++ mirrors it (`ReadObjectFrames()`, `orion::OrionObjectTracker`). See `robotlib/README.md`.

`OrionObjectTracker` keeps a field-frame map of objects across frames and cameras: detections are
matched to known objects by class and distance, positions are averaged by their uncertainty,
objects that have not been seen for a while are dropped, and an object that should be in view but
is not detected is dropped sooner.

## Dashboard and API

* **Cameras → a camera → Objects**: enable, pick a model, confidence / NMS, classes, input
  colour, parallel NPU cores, 3D solve mode; the live list of objects with bearing and position;
  detector status with rate, timings and warnings. Boxes are drawn on the preview.
* **Settings → Models**: upload (with progress), edit labels and object sizes, download, delete;
  the NPU status (worker, runtime library, driver, per-core load).
* API: `docs/API.md` (`Model`, `ObjectDetectionConfig`, `ObjectDetectionStatus`, `ObjectsResult`,
  `/models`).

## Installing the runtime

Object detection needs three things on the coprocessor. **Settings → Models** (and `Status.npu` in
the API) says which were found, and why not when one is missing.

1. **`orion-npu`**, the worker program. Part of every release (`/opt/orion/bin/orion-npu`).
2. **Rockchip's runtime library `librknnrt.so`.** Part of every release and of the Orion SD-card
   image: `install.sh` puts it in `/opt/orion/lib`, so nothing has to be downloaded on the
   coprocessor. It is Rockchip's closed-source library, version 2.3.2, under Rockchip's own
   licence (installed next to it as `librknnrt.LICENSE.txt`). It is not in the Orion repository:
   `scripts/package.sh` downloads it from Rockchip's repository (`airockchip/rknn-toolkit2`) and
   checks it against a pinned SHA-256 when the release is built.

   A release built with `ORION_BUNDLE_RKNN_RUNTIME=0 scripts/package.sh` has no copy. Then
   `install.sh` uses the one the system already has (`/usr/lib/librknnrt.so`; the Orange Pi
   vendor images often ship one) and otherwise downloads the same file into `/opt/orion/lib`. If
   that failed (no network), connect the coprocessor to the internet once and run

   ```
   sudo /opt/orion/share/fetch-rknn-runtime.sh && sudo systemctl restart orion
   ```

   or copy a `librknnrt.so` (aarch64 Linux) to `/opt/orion/lib/` yourself.
3. **The kernel's NPU driver (`rknpu`).** The vendor 6.1 kernel of the Orion image has it. A
   mainline kernel does not (its NPU driver is a different one that this runtime cannot use).

oriond looks for the library in `/opt/orion/lib`, `/usr/lib`, `/usr/lib/aarch64-linux-gnu`,
`/usr/local/lib` and `/lib`; `ORION_RKNN_LIB=/path/librknnrt.so` in the service's environment
overrides the search, `ORION_NPU_WORKER` the worker's path.

A model converted with a newer `rknn-toolkit2` than the runtime may fail to load; the runtime's
error is shown on the camera. The PhotonVision model looked at during development was converted
with toolkit 2.3.2, the version of the pinned runtime.

## Testing without an NPU

`npu/tests/mock_rknnrt.c` builds a stand-in for `librknnrt.so` that "detects" what a small text
file tells it to (or the bright region of the input image), with the same tensor layouts and
quantization as a real YOLO export. Host builds use it for `test_daemon`'s worker and pipeline
tests and for `daemon/tests/objdet_e2e.py`, which drives the real `oriond` and `orion-npu`:

```
ORION_NPU_WORKER=build/<dir>/npu/orion-npu ORION_RKNN_LIB=build/<dir>/npu/libmockrknnrt.so \
  build/<dir>/daemon/oriond --data-dir /tmp/orion
```

The dashboard then shows the runtime as a test double, and a model file starting with
`MOCKRKNN` can be uploaded (see the top of `mock_rknnrt.c` for its format).
