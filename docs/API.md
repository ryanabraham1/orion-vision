# Orion Vision — HTTP API (v1)

Contract between `oriond` and the dashboard. Base path `/api/v1`. JSON everywhere
(`application/json`, UTF-8, camelCase keys). Default port **5800**. No authentication (robot
network only). Errors: non-2xx with `{"error": {"code": "string", "message": "human text"}}`.
Anything not under `/api/` serves the embedded dashboard (SPA fallback to `index.html` for paths
without a file extension); unknown `/api/` paths are a JSON 404.

Status codes used besides 200/202/204: 400 invalid input (`bad_json`, `invalid`, …), 403
forbidden (builtin layouts, reboot without permission), 404, 409 conflict (state does not allow
it: already recording, board not visible, layout in use, duplicate nickname, …), 413 body too
large (JSON bodies ≤ 1 MB, uploads ≤ 64 MB, a configuration import or a software update ≤ 256 MB), 502
`control_write_failed` (the camera driver rejected a control write), 503 `busy` (too many concurrent streams, max 32), 507 `storage` (the
change was **applied but could not be saved** — disk full or read-only — or the disk is below the
recording reserve). Fields marked *additive* below were added by the daemon after the first
version of this contract; clients must ignore fields they do not know.

If the daemon needs to change this contract it must update this file in the same commit.

## Live data — Server-Sent Events

`GET /api/v1/events` → `text/event-stream`. Optional `?cameras=a,b` filter. Events:

| event | rate | data |
|---|---|---|
| `status` | 4 Hz | the same object as `GET /status` |
| `frame` | ≤ `Settings.network.sseFrameHz` per camera (default 10 Hz; latest wins, decimated from the real rate) | `FrameResult` |
| `objects` | additive: ≤ `Settings.network.sseFrameHz` per camera with object detection enabled (latest wins) | `ObjectsResult` |
| `calibration` | on change | `CalibrationSession` |
| `recording` | on change + 1 Hz while recording | `RecordingState` |
| `log` | as they happen | `{ "tsMs": number, "level": "debug"|"info"|"warn"|"error", "msg": string }` |

A comment line (`: ping`) is sent every 10 s as keep-alive.

## Objects

```ts
type Status = {
  version: string; gitSha: string; hostname: string; uptimeS: number;
  simdBackend: string;                       // "neon" | "avx2" | "scalar"
  nt: {
    connected: boolean; server: string; teamNumber: number | null;
    timeSynced: boolean; syncSource: "udp" | "nt" | null; rttUs: number; offsetUs: number; jitterUs: number;
    lastSyncAgeMs: number; syncSteps: number;
    // additive:
    protocol: string;             // negotiated WebSocket subprotocol ("v4.1.networktables.first.wpi.edu" | "networktables.first.wpi.edu" | "")
    lastError: string | null;     // why the last connection attempt / session ended
    connects: number; malformed: number;   // sessions established; malformed messages dropped
    udpAlive: boolean;            // the UDP time server answered in the last 3 s
    // additive, robot discovery:
    discovery: "explicit" | "team" | "none" | string;   // "explicit" = ntServer set; "team" = candidate
                                  // list from teamNumber (see Settings.teamNumber); "none" = neither set
    candidates: {                 // every server tried, in order ([] when "none"); one entry for "explicit"
      host: string;               // as configured / generated, e.g. "roboRIO-254-FRC.local"
      port: number;
      address: string | null;     // last resolved numeric address
      connected: boolean;
      lastError: string | null;   // why the last attempt at this candidate failed (resolve failure,
                                  // "resolving (no answer yet)", connect refused / timeout, upgrade failure)
      lastAttemptAgeMs: number | null;
    }[];
    connectedHost: string | null;     // candidate host of the current session
    connectedAddress: string | null;  // "addr:port" actually connected ("[v6]:port" for IPv6)
    udpTarget: string | null;         // address the UDP time sync currently talks to: the NT host while
                                      // NT is connected, otherwise the candidate that answered
  };
  system: {
    cpuTempC: number | null; cpuLoad: number[];   // per core, 0..1
    cpuFreqMHz: number[]; memUsedMb: number; memTotalMb: number;
    diskFreeMb: number; diskTotalMb: number; throttled: boolean;
    rssKb: number; openFds: number;              // additive: daemon process memory / descriptors
    // additive:
    deviceModel: string | null;    // /proc/device-tree/model, e.g. "Orange Pi 5"; null off device-tree systems
    throttleTempC: number | null;  // lowest "passive" thermal trip point (kernel starts throttling); null if none exposed
    criticalTempC: number | null;  // lowest "critical" trip point (kernel shuts down)
    throttledAboveC: number;       // `throttled` = a core's max frequency is capped while cpuTempC >= this
                                   // (throttleTempC - 5, or 80 when no passive trip is known)
    thermalTrips: { zone: string; zoneType: string; type: "passive" | "active" | "hot" | "critical" | string;
                    tempC: number }[];
    network: { name: string; mac: string; operstate: "up" | "down" | "unknown" | string;
               speedMbps: number | null;          // link speed; null for Wi-Fi / virtual / link down
               ipv4: string[]; ipv6: string[] }[]; // CIDR notation, e.g. "10.99.99.11/24"; loopback excluded
  };
  cameras: CameraStatus[];
  recording: RecordingState;
  network: NetworkStatus;     // additive: bandwidth use and the budget in force (see Settings.network)
  warnings: string[];         // additive: problems of this coprocessor as a whole, as text (settings file damaged, name
                              // used twice, field layout differs from robot code's, last update failed)
  device: { id: string; name: string };   // additive: this coprocessor on NetworkTables (/orion/devices/<id>)
  otherDevices: { id: string; name: string; version: string; cameras: string[] }[];   // additive: the others on this robot
  npu: NpuStatus;             // additive: neural processing unit (object detection, docs/OBJECT_DETECTION.md)
};

// additive. Object detection needs three things: the worker program (orion-npu), Rockchip's runtime
// library (librknnrt.so) and the kernel's NPU device. `available` is true when all three were found;
// it does not prove a model loads (see ObjectDetectionStatus).
type NpuStatus = {
  available: boolean;
  reason: string | null;        // why not, e.g. "librknnrt.so not found (looked in /opt/orion/lib, /usr/lib)"
  worker: string | null;        // path of orion-npu
  library: string | null;       // path of the runtime library
  runtime: string | null;       // runtime (API) version, known once a model was loaded, e.g. "2.3.2"
  driver: string | null;        // kernel driver version, known once a model was loaded, e.g. "0.9.8"
  cores: number;                // NPU cores (3 on an RK3588)
  loadPercent: number[] | null; // per-core load from the kernel, null when it cannot be read
  mock: boolean;                // true: a test runtime, not a real NPU (development machines, CI)
};

// additive. Rates are bytes actually written to sockets, averaged over the last `windowS` seconds,
// in Mbit/s (1e6 bit/s). "Radio" traffic = HTTP to non-loopback clients (dashboard on the driver
// station): previews + SSE + other API responses. Only radio traffic counts against a budget.
type NetworkStatus = {
  fieldMode: {
    active: boolean;                      // true = the competition budget is in force
    setting: "auto" | "on" | "off";       // = Settings.network.fieldMode
    fmsAttached: boolean | null;          // last value of /orion/robot/fms_attached; null = never
                                          // received (robot code does not publish it) or NT down
    reason: "fms_attached" | "fms_not_attached" | "no_fms_topic" | "forced_on" | "forced_off";
  };
  budgetMbps: number | null;              // budget in force: competitionBudgetMbps while field mode is
                                          // active, else homeBudgetMbps; null = unlimited
  usage: {
    windowS: number;                      // averaging window (2 s)
    totalMbps: number;                    // radio total = previewMbps + sseMbps + apiMbps
    previewMbps: number; sseMbps: number; apiMbps: number;
    loopbackMbps: number;                 // HTTP to loopback clients (not budgeted)
    ntMbps: number;                       // NT4 bytes oriond sends to the NT server (robot Ethernet; never
                                          // limited; what reaches the driver station depends on what
                                          // its NT clients subscribe to, see docs/NT_SCHEMA.md)
    totalBytes: { preview: number; sse: number; api: number; nt: number; loopback: number };   // since start
  };
  limited: boolean;                       // true = the governor is degrading previews below their settings
  limitedReason: string | null;           // human-readable, e.g. "budget 4.00 Mbit/s (field mode: fms_attached):
                                          // 3 previews reduced (down to 15 fps / scale 4 / quality 60)", with
                                          // "; previews at the floor (about 160x120 @ 2 fps)[ and still over
                                          // the budget]" and "; N new previews refused (503 bandwidth) in the
                                          // last 10 s" appended when they apply; null when not limited
  streams: {                              // open MJPEG previews
    camera: string; client: string;       // client address
    loopback: boolean;                    // loopback clients are never limited
    requested: { fps: number; scale: number; quality: number };   // after clamping to the camera's preset
    effective: { fps: number; scale: number; quality: number };   // what the governor currently allows
    mbps: number;                         // measured
  }[];
};

type CameraStatus = {
  id: string;                 // stable id derived from the USB path
  nickname: string;
  connected: boolean; streaming: boolean; error: string | null;
  mode: VideoMode | null;
  fps: number;                // processed frames per second
  captureFps: number;         // frames delivered by the camera
  droppedFrames: number;      // since start of stream
  tagsSeen: number;           // in the latest frame
  poseValid: boolean;
  calibrated: boolean;        // a calibration exists for the current resolution
  timestampSource: "kernel" | "dequeue";
  pausedByRobot: boolean; fpsLimit: number | null;   // additive: what robot code asked for (docs/NT_SCHEMA.md)
  latencyMs: { exposure: number; transfer: number; decode: number; detect: number;
               pose: number; publish: number; total: number };   // rolling medians
  latencyP99Ms: number;
  // additive:
  timestampDetail: "kernel-soe" | "kernel-eof" | "dequeue";   // which stamp the capture time came from
  warnings: string[];         // human-readable, e.g. "NOT CALIBRATED for the current mode 1280x720 …",
                              // "CAMERA MOVED PORTS …", "camera delivers 21 fps, mode is 60 fps …"
  counters: { framesCaptured: number; framesProcessed: number; corruptFrames: number; badTimestamps: number;
              reconnects: number; stalls: number; published: number };
  decoder: string;            // JPEG decoder backend: "libjpeg-turbo", "parallel (2 threads)" or "parallel (1 thread)"
                              // (CameraConfig.jpegDecoder; "mpp" if a hardware decoder is added)
  tracking: TrackingStatus;   // additive: temporal tag tracking (see CameraConfig.tracking)
  poseModel: PoseModel | null;   // additive: the camera model + tag size the pose solver uses for the
                              // current mode; null when it is not calibrated (no per-tag poses then)
  objectDetection: ObjectDetectionStatus;   // additive
};

// additive. Object detection on this camera (CameraConfig.objectDetection).
type ObjectDetectionStatus = {
  state: "off"             // not enabled
       | "unavailable"     // enabled, but there is no usable NPU (Status.npu.reason) or no model selected
       | "starting"        // workers are loading the model
       | "running"
       | "error";          // the model could not be loaded or the workers keep failing (`error`)
  error: string | null;
  model: string | null;                    // Model.id in use
  layout: "yolov5" | "yolov8" | null;      // output layout found in the model ("yolov8" also covers YOLO11)
  inputWidth: number | null; inputHeight: number | null;   // model input, read from the model
  quantized: boolean | null;
  numClasses: number | null;               // classes the model's outputs have
  input: "color" | "gray" | null;          // what is fed to the model (CameraConfig.objectDetection.color resolved)
  workers: number;                         // model instances running
  cores: number[];                         // NPU core of each
  fps: number;                             // results per second
  objects: number;                         // objects in the latest result
  preprocessMs: number; inferenceMs: number; postprocessMs: number;   // medians
  latencyMs: number; latencyP99Ms: number; // capture → publish
  counters: { results: number;             // results published
              stale: number;               // results dropped because a newer one was already published
              errors: number;              // failed inferences
              restarts: number };          // worker processes restarted
  warnings: string[];                      // e.g. "model has 2 classes but 3 labels were given"
};

// Projecting TagObservation.cameraToTag with this model reproduces the daemon's own reprojection
// (the dashboard's 3D tag overlay does): a tag-frame point p (WPILib tag frame) goes to the WPILib
// camera frame as P = R(rollDeg, pitchDeg, yawDeg)·p + (x, y, z), R = Rz(yaw)·Ry(pitch)·Rx(roll);
// then xn = -P.y / P.x, yn = -P.z / P.x (optical frame) and pixel = OpenCV distortion of (xn, yn)
// with distCoeffs (k1 k2 p1 p2 k3 k4 k5 k6 s1 s2 s3 s4; the tilt terms are not applied), fx fy cx cy.
type PoseModel = {
  width: number; height: number;          // the mode it belongs to (= FrameResult width / height)
  fx: number; fy: number; cx: number; cy: number;
  distCoeffs: number[];                   // 14, OpenCV order, zero-padded
  tagSizeM: number;                       // CameraConfig.pose.tagSizeM in use
  maxAmbiguity: number;                   // CameraConfig.pose.maxAmbiguity in use
};

// additive. Rates / fractions / percentiles are over the frames of the last 1 s (detectUs: last
// 5 s), null when there were none. While the camera is not streaming: mode null, numTracks 0,
// trackedFraction / meanPixelFraction / fullScansPerS null (after 1 s), detectUs entries null
// (after 5 s); lastFallbackReason, newTags, lostTags, researchRois, resets and lastResetReason keep
// their last values.
type TrackingStatus = {
  available: boolean;                     // false = this build's detector library has no tracking
                                          // implementation yet: every frame is full (reason "unsupported")
  enabled: boolean;                       // = config.tracking.enabled, but false while detector.patternFit runs
  mode: "full" | "tracked" | "fallback_full" | null;   // how the latest frame was processed
  lastFallbackReason: "disabled" | "unsupported" | "first_frame" | "size_changed" | "time_gap" |
      "time_backwards" | "no_tracks" | "interval" | "too_many_rois" | "roi_area" | "tag_lost" |
      "not_provable" | string | null;     // why the most recent full / fallback_full frame ran in full;
                                          // never "none" (null until the first such frame). With the
                                          // default policy (strictRerun false) "tag_lost" /
                                          // "not_provable" are reported on the NEXT frame, which is a
                                          // plain full scan (mode "full"); "fallback_full" (same-frame
                                          // re-run) only occurs with strictRerun true
  trackedFraction: number | null;         // frames with mode "tracked" / all frames
  meanPixelFraction: number | null;       // pixels the detector processed / image pixels (1 = full frame;
                                          // > 1 possible only on fallback_full frames, i.e. with
                                          // strictRerun; otherwise <= maxFrameWork on tracked frames)
  numTracks: number;                      // tags tracked after the latest frame, in every mode (a full
                                          // scan re-seeds the tracks, so it is normally > 0 on full
                                          // frames too); 0 when not streaming
  fullScansPerS: number | null;           // frames with mode full or fallback_full, per second
  newTags: number;                        // tags first found (not tracked before), since the daemon started
  lostTags: number;                       // additive: tracked tags not re-found on their frame (reported
                                          // without them; the next frame is a full scan), since start
  researchRois: number;                   // additive: lost-tag re-search windows run, since start
  resets: number;                         // tracking resets by the daemon since the daemon started
  lastResetReason: string | null;         // "stream_start" (also after a mode / source change) |
                                          // "reconnect" | "controls" |
                                          // "clock_step" | "timestamp_source" | "calibration" |
                                          // "allowed_ids" | "detector_config" | "tracking_config" | …
                                          // (capture-time gaps are handled by the detector itself:
                                          // lastFallbackReason "time_gap" / "time_backwards")
  detectUs: {                             // detector wall time per frame by mode (whole call, including a
                                          // fallback's window attempt + full re-run)
    full: { p50: number; p99: number; n: number } | null;
    tracked: { p50: number; p99: number; n: number } | null;
    fallbackFull: { p50: number; p99: number; n: number } | null;
  };
  // additive: map-guided detection (CameraConfig.tracking.mapGuided). Latest-frame values; null /
  // 0 / "none" while not streaming or when no hints were sent.
  mapGuided: {
    enabled: boolean;                     // tracking.enabled (as above) && tracking.mapGuided
    source: "robot_pose" | "vision_gyro" | "none";   // where the camera pose for the hints came from:
                                          // robot_pose = /orion/robot/pose at capture time;
                                          // vision_gyro = this camera's last valid pose (≤ 1 s old)
                                          // turned by the gyro heading since then; none = no hints
                                          // (also: not calibrated, no layout, clock not synced)
    hints: number;                        // hints sent to the detector on the latest frame
    hintsAccepted: number;                // of which the detector used (0 while suspended)
    hintedTracks: number;                 // tracks whose window the hints predicted
    hintRois: number;                     // speculative windows for hinted, untracked tags
    hintNewTags: number;                  // tags first found through a hint window, since start
    residualPx: number | null;            // median |observed - predicted| corner of hinted tracks
    confirmed: boolean;                   // the hints agreed with the latest frame
    suspended: number;                    // frames left with hints ignored after a miss
    hintedFraction: number | null;        // frames with hints / all frames, last 1 s
    // additive: map-trusted mode (tracking.mapTrusted, experimental)
    trusted: boolean;                     // tracking.mapTrusted effective (also needs mapGuided)
    lastFrameTrusted: boolean;            // the latest frame skipped the scan bands on the hints' word
    trustedFraction: number | null;       // trusted frames / all frames, last 1 s
    lastBreakReason: "none" | "unhinted_tag" | "hint_wrong" | "no_hints";   // why trust was last
                                          // dropped (full scan + trust suspended): a tag the hints did
                                          // not predict was seen; a hinted tag was missing / off its
                                          // hint; no or stale hints
    trustBreaks: number;                  // times trust was dropped, since start
  };
};

type VideoMode = { width: number; height: number; fps: number; format: "MJPG"|"YUYV"|"GREY"|"NV12"|"UYVY"|string };

type Control = {
  id: string;                 // v4l2 control name, snake_case, e.g. "exposure_time_absolute"
  name: string; type: "int" | "bool" | "menu";
  min: number; max: number; step: number; default: number; value: number;
  menu?: { value: number; label: string }[];
  inactive: boolean;          // e.g. exposure while auto-exposure is on
  unit: string;               // additive: "us", "" …
};

type Transform3d = { x: number; y: number; z: number; rollDeg: number; pitchDeg: number; yawDeg: number };

type CameraConfig = {
  nickname: string;
  enabled: boolean;
  source: string;             // "v4l2:<by-path>" | "file:<path>" | "synthetic:<scene>"
  mode: VideoMode;
  controls: Record<string, number>;       // persisted control values
  robotToCamera: Transform3d;             // WPILib convention
  sensorLatencyMs: number;                // see ARCHITECTURE "Time synchronisation"
  transferTimeMs: number;                 // additive: readout + USB transfer; used for EOF / dequeue stamps
  lastDevice: { name: string; usbPath: string };   // additive: identity last seen (model / port change warnings)
  cpuAffinity: number[];                  // empty = automatic plan
  jpegDecoder: "turbo" | "parallel";      // additive: MJPEG decoder. "parallel" (default) uses both of the camera's
                                          // cores, same pixels (docs/PARALLEL_JPEG.md); changing it restarts capture
  detector: {
    family: "tag36h11" | "tag16h5" | "tag25h9";
    threads: number; quadDecimate: number; quadSigma: number;
    refineEdges: boolean; subpixelRefine: boolean; decodeSharpening: number;
    fastQuads: boolean;                 // additive, experimental, default false. Saves work on edges and
                                         // rejects unlikely contours early. Partial tags may be missed.
    patternFit: boolean;                // additive, experimental, default false. New detector for tag36h11: finds
                                         // more tags and refits the whole tag pattern for the corners. Replaces
                                         // fastQuads, refineEdges and subpixelRefine; minDecisionMargin counts a
                                         // third (30 keeps margins >= 10). Ignored if quadDecimate > 1, quadSigma != 0 or another family.
                                         // While it runs, every frame is scanned in full and `tracking` has no effect.
    maxHamming: number; minDecisionMargin: number; minTagSidePx: number;
    minWhiteBlackDiff: number;            // additive, default 25: minimum tag-edge contrast (0-255); higher skips
                                          // noise (faster), 50+ starts to miss faint tags
    allowedIds: number[];
  };
  pose: {
    tagSizeM: number;                     // 0.1651 for FRC 36h11
    multiTag: boolean;
    headingConstrained: "off" | "auto" | "always";
    maxAmbiguity: number;                 // single-tag poses above this are flagged invalid
    maxTagDistanceM: number;
    // additive (pose uncertainty, docs/NT_SCHEMA.md "Uncertainty"):
    weightedSolve: boolean;               // default true: weight corners by the detector's per-corner
                                          // covariance and publish the propagated pose covariance
                                          // (NT COVARIANCE flag). false = the 0.2 solver exactly:
                                          // unweighted, distance-heuristic std devs, no covariance
    modelSigmaPx: number;                 // 0..10, default 0.25: per-corner model error (calibration,
                                          // tag print / placement) added in quadrature, px
    headingSigmaDeg: number;              // 0..45, default 0.5: gyro heading uncertainty used for the
                                          // heading-constrained x/y covariance
  };
  stream: { maxFps: number; scale: number; quality: number; overlay: boolean;
            // additive: preset = named upper bounds for previews of this camera. Setting a preset fills
            // maxFps / scale / quality; setting any of those directly makes it "custom".
            //   low: 10 fps, scale 4, quality 50    medium: 15 fps, scale 2, quality 60
            //   high (default; = the previous defaults): 30 fps, scale 2, quality 70
            //   full: 30 fps, scale 1, quality 85
            preset: "low" | "medium" | "high" | "full" | "custom" };
  // additive: temporal tag tracking. Every tag reported is identical to full-frame detection. Only
  // the first sighting of a NEW tag can come a few frames later; and with the default lost-tag
  // policy (strictRerun false) a tracked tag that moved further than its re-search neighbourhood in
  // one frame, or is unprovable there, can be missing for that one frame (counted in
  // TrackingStatus.lostTags; the next frame is a full scan). strictRerun true never drops a tracked
  // tag, at the cost of windows + a full re-run on such frames (worse p99 detect time).
  // Pixel values (bandOverlapPx, minRoiPx, lostSearchPx) are for a 1600 px wide image and scale
  // with image width / 1600. A
  // config without this object loads with the defaults below. Applied live (no stream restart;
  // tracking restarts with a full scan). Out-of-range values -> 400 `invalid` with message
  // "tracking.<key>: must be an integer in [lo, hi]" (integers), "tracking.<key>: must be in
  // [lo, hi]" (numbers), "tracking.<key>: must be a boolean", "tracking: must be an object".
  tracking: {
    enabled: boolean;                     // the user-facing switch (default true); false = every
                                          // frame is a full-frame detect, exactly as before
    // advanced tuning (defaults come from the detector library and may change):
    fullScanInterval: number;             // 0..10000 frames between forced full scans; 0 = none (default 0)
    scanBands: number;                    // 0..64 rotating bands scanned on tracked frames; 0 = off (default 6)
    bandOverlapPx: number;                // 0..4096 (default 128)
    roiMargin: number;                    // 0..10, window margin in tag sides (default 0.25)
    velocityMargin: number;               // 0..10, window margin in predicted motion (default 0.25)
    minRoiPx: number;                     // 8..4096 minimum window side in px (default 64)
    maxRois: number;                      // 1..256 windows before a full scan is used instead (default 32)
    maxRoiAreaFraction: number;           // 0.01..1 fraction of the image covered by windows (band not
                                          // counted) above which a full scan is used (default 0.5)
    maxFrameWork: number;                 // 0.05..1 hard per-frame work bound: windows + band + re-search
                                          // may process at most this fraction of the image, else the
                                          // frame is a plain full scan (default 0.85)
    strictRerun: boolean;                 // lost / unprovable tracked tag: false (default) = bounded
                                          // same-frame re-search, then a full scan on the next frame;
                                          // true = same-frame full re-run (mode fallback_full)
    lostSearchPx: number;                 // 0..4096 lost-tag re-search margin around the predicted
                                          // position, px at 1600 px width (default 256)
    maxFrameGapUs: number;                // 1000..10000000 capture-time gap that forces a full scan (default 100000)
    maxMissedFrames: number;              // 0..1000 frames a vanished tag keeps its window (default 3)
    // additive: map-guided detection. The daemon projects every layout tag through the camera
    // pose expected at capture time (robot pose from /orion/robot/pose, else this camera's own
    // last pose turned by the gyro) and tells the tracker where to look. Hints only choose where
    // the exact detector runs: reported tags are unchanged, a wrong pose costs time only. Needs
    // tracking enabled, a calibration for the mode, a field layout and a synced robot clock.
    mapGuided: boolean;                   // default true; false = no hint work, detect() without hints
    hintMotionMargin: number;             // 0..10 (default 0.1) window growth per hint-predicted motion
    maxHintWork: number;                  // 0..1 (default 0.15) image fraction for speculative windows
    hintedScanBands: number;              // 0..64 (default 12) bands while hints are confirmed; 0 = scanBands
    hintSuspendFrames: number;            // 0..10000 (default 30) frames hints are ignored after a miss
    mapPosSigmaM: number;                 // 0..5 (default 0.10) assumed error of the robot pose, m
    mapYawSigmaDeg: number;               // 0..45 (default 1.5) assumed error of its yaw, degrees
    // additive, EXPERIMENTAL (test mode): map-trusted tracking. While the hints are confirmed the
    // tracker searches only the hinted / tracked windows and skips the rotating scan bands; a full
    // "safety" scan runs every trustedFullScanInterval frames, and any surprise (a tag the hints
    // did not predict, a hinted tag missing) drops trust for a while. Only effective with
    // mapGuided on. WARNING: a tag the field layout does not predict (not in the layout, moved,
    // or the robot pose is wrong) can go unseen until the next safety scan, i.e. for up to
    // trustedFullScanInterval frames. Leave off on a robot that competes.
    mapTrusted: boolean;                  // default false
    trustedFullScanInterval: number;      // 1..10000 (default 30) frames between safety full scans while trusted
  };
  objectDetection: ObjectDetectionConfig;   // additive
};

// additive. Object detection on the NPU, beside the AprilTag pipeline (docs/OBJECT_DETECTION.md).
// Applied live; changing `model` or `parallelism` (or uploading a new file for the model in use)
// reloads the workers. PUT with a `model` that does not exist is 400 `invalid`.
type ObjectDetectionConfig = {
  enabled: boolean;                     // default false
  model: string;                        // Model.id; "" = none
  confidence: number;                   // 0.01..1 (default 0.5) minimum score
  nms: number;                          // 0..1 (default 0.45) IoU above which the weaker box of a class is dropped
  maxDetections: number;                // 1..64 (default 20)
  maxFps: number;                       // 0..1000 (default 0 = every frame the NPU can take)
  parallelism: number;                  // 0..3 (default 0 = auto) model instances, one per NPU core
  color: "auto" | "color" | "gray";     // default "auto": colour if the camera mode has colour
  classes: number[];                    // class ids to keep; [] = all
  solve: "auto" | "ground" | "size" | "off";   // default "auto": how the 3D position is solved
};

type Camera = { id: string; status: CameraStatus; config: CameraConfig;
                configured: boolean;   // additive: false = detected device with no saved config (config is a proposal,
                                       // enabled: false); true = saved config (possibly enabled: false)
                modes: VideoMode[]; controls: Control[]; device: { name: string; usbPath: string; driver: string } };

type TagObservation = {
  id: number; hamming: number; decisionMargin: number;
  corners: [number, number][];            // 4 corners, image pixels
  center: [number, number];
  distanceM: number | null; ambiguity: number | null;
  cameraToTag: Transform3d | null;
  usedInPose: boolean; inLayout: boolean;   // additive
  cornerSd: [number, number, number, number];   // additive: per-corner 1-sigma position uncertainty
                                          // from the detector (px, sqrt of the larger eigenvalue of
                                          // the corner covariance; 0.3 = fallback, detector gave none)
};

type FrameResult = {
  camera: string; frameSeq: number; captureTimeUs: number;   // local monotonic
  width: number; height: number;
  tags: TagObservation[];
  robotPose: (Transform3d & { reprojErrorPx: number; tagsUsed: number; multiTag: boolean;
               headingConstrained: boolean; ambiguity: number; stdDevs: [number, number, number] }) | null;
               // (headingConstrained / ambiguity / stdDevs [x m, y m, θ rad] are additive)
               // additive: covariance: number[3][3] — (x, y, θ) covariance exactly as published on
               // NT (stdDevs and the corr_* fields: cov = corr·σa·σb); covarianceValid: boolean — the
               // NT COVARIANCE flag (false: stdDevs are the distance heuristic, off-diagonals 0)
  timingsUs: { decode: number; detect: number; pose: number; total: number };
  captureServerTimeUs: number; timeSynced: boolean;   // additive: robot-time capture stamp (as on NT)
  trackingMode: "full" | "tracked" | "fallback_full";   // additive: how this frame was detected
  pixelFraction: number;                  // additive: detector pixels / image pixels for this frame
  trackingRois: [number, number, number, number][];   // additive: search windows of this frame as
                                          // [x, y, w, h] in full-resolution pixels (band not included);
                                          // [] on full frames; on fallback_full frames, the windows
                                          // tried before the full re-run; the last
                                          // trackingResearchRois entries are lost-tag re-search windows
  trackingBand: [number, number, number, number] | null;   // additive: rotating scan band searched on
                                          // this frame ([x, y, w, h], full width), null if none
  trackingNumRois: number;                // additive: = trackingRois.length
  trackingBandIndex: number | null;       // additive: band index 0..scanBands-1, null if none
  trackingTracks: number;                 // additive: tags tracked after this frame
  trackingLostTags: number;               // additive: tracked tags not re-found on this frame
  trackingResearchRois: number;           // additive: lost-tag re-search windows on this frame
  mapGuided: {                            // additive: map-guided detection on this frame
    source: "robot_pose" | "vision_gyro" | "none";
    hints: { id: number; corners: [number, number][]; uncertaintyPx: number }[];   // predicted tag
                                          // quads passed to the detector (full-res px, detector corner
                                          // order, may lie outside the image); [] when none
    hintUs: number;                       // time spent generating them
    hintsAccepted: number; hintedTracks: number; hintRois: number; hintNewTags: number;
    residualPx: number | null; confirmed: boolean; suspended: number;   // see TrackingStatus.mapGuided
    trusted: boolean;                     // this frame ran map-trusted (scan bands skipped)
    breakReason: "none" | "unhinted_tag" | "hint_wrong" | "no_hints";   // trust dropped on this frame
  };
};

// additive. SSE `objects` event: the latest object-detection result of a camera.
type ObjectsResult = {
  camera: string;
  seq: number;                  // camera frame sequence the result belongs to
  captureUs: number;            // local monotonic clock
  captureServerUs: number; timeSynced: boolean;
  width: number; height: number;          // of the camera image the boxes refer to
  inferenceMs: number; latencyMs: number; // NPU time; capture → publish
  calibrated: boolean;
  objects: {
    classId: number;
    label: string;                        // Model.labels[classId], or "class N"
    confidence: number;
    trackId: number; ageFrames: number;
    box: [number, number, number, number];   // x1, y1, x2, y2 in image pixels
    clipped: boolean;                     // the box touches the image border
    yawDeg: number | null;                // bearing of the box centre in the camera frame, positive = left
    elevationDeg: number | null;          // positive = up; both null when not calibrated
    robot: [number, number, number] | null;   // robot → object, metres (robot frame); null = no position
    distanceM: number | null;             // camera → object
    rangeStdM: number | null;
    method: "fused" | "ground" | "size" | "floor" | null;   // how the position was solved
    field: [number, number, number] | null;   // field position, only while the robot publishes its pose
  }[];
};

// additive. An object-detection model (docs/OBJECT_DETECTION.md).
type Model = {
  id: string;                   // [A-Za-z0-9._-]{1,64}; the file is <data>/models/<id>.rknn
  name: string;                 // display name (default: the id)
  family: "rknn";
  version: "yolov5" | "yolov8" | "yolo11";
  width: number; height: number;          // model input as declared at upload (0 = unknown); the size
                                          // actually used is read from the model (ObjectDetectionStatus)
  labels: string[];             // index = class id
  classes: {                    // one per label: real-world size for the 3D position, all optional
    widthM: number | null;      // 0..10
    heightM: number | null;
    centerHeightM: number | null;   // centre above the floor when lying on it; null = heightM / 2
  }[];
  sizeBytes: number;
  usedBy: string[];             // camera ids whose objectDetection.model is this model
};

type Settings = {
  teamNumber: number | null;              // 1..25599. With no ntServer, every reconnect attempt tries
                                          // WPILib's SetServerTeam candidates in parallel: 10.TE.AM.2,
                                          // 172.22.11.2, roboRIO-TEAM-FRC.local, roboRIO-TEAM-FRC.lan,
                                          // roboRIO-TEAM-FRC.frc-field.local (2026 list), then 172.26.0.1,
                                          // 172.27.0.1, 172.30.0.1, robot.local (added by the 2027 list);
                                          // the first to answer wins and is kept until it fails.
  network: {                              // additive: bandwidth (FRC field radios cap a team at 7 Mbit/s)
    fieldMode: "auto" | "on" | "off";     // auto (default): competition budget while the robot reports
                                          // FMS-attached (/orion/robot/fms_attached); on / off: forced
    competitionBudgetMbps: number;        // 0.5..100, default 4.0: radio budget in field mode
    homeBudgetMbps: number | null;        // 0.5..1000 or null = unlimited (default null): budget otherwise
    sseFrameHz: number;                   // 1..30, default 10: max `frame` events per camera per SSE client
                                          // (latest wins; status / log / recording events unaffected)
    ntConvenienceHz: number | null;       // null (default) = convenience NT topics every frame; 0 = off;
                                          // else at most this rate (0..120). /orion/<cam>/observation is always
                                          // published every frame.
  };
  ntServer: string | null;                // overrides teamNumber when set (null or "" = use teamNumber):
                                          // "host", "a.b.c.d", "[v6]", each with optional ":port"
                                          // (default 5810). Stored normalised: IPv4 leading zeros are
                                          // decimal ("10.02.54.2" -> "10.2.54.2", never octal) and a
                                          // default ":5810" is dropped. Malformed values (bad octet or
                                          // port, invalid host name characters, unbracketed IPv6) -> 400.
  hostname: string;                       // device name: NT client identity `orion-<hostname>` (applied
                                          // immediately, NT reconnects). It does NOT change the OS hostname
                                          // (Status.hostname), which needs root and is set by the OS image.
  fieldLayout: string;                    // name of the active layout
  recording: {
    autoRecordOnEnable: boolean; maxDiskUseMb: number; reserveFreeMb: number;
    rawJpegQuality: number; cameras: string[];   // camera ids to record; empty = all
    maxFps: number;            // additive: recorded frame-rate cap, default 30, 0 = every frame. While the writer
                               // falls behind (queue half full) the kept rate also drops on its own (floor 5 fps)
                               // and recovers after 2 s of an empty queue. Vision/NT always run at the camera rate.
  };
};

type RecordingState = {
  active: boolean; label: string | null; startedAtUs: number | null; durationS: number;
  trigger: "manual" | "nt" | "auto" | null;
  files: { camera: string; file: string; frames: number; droppedFrames: number; bytes: number;
           skippedFrames: number }[];   // additive: left out on purpose by maxFps / back-off (droppedFrames = lost)
  error: string | null;       // additive: why the last recording stopped on its own (disk full, reserve, write error)
  id: string | null;          // additive: id of the current / last recording (for GET /recordings/{id})
};

type Recording = {
  id: string; label: string; match: string | null; startedAt: string | null;   // ISO if wall time known
  durationS: number; sizeBytes: number; timeSynced: boolean;
  files: { camera: string; video: string; index: string; meta: string; frames: number; width: number; height: number;
           complete: boolean; interrupted: boolean;   // additive: interrupted = cut by a crash / power loss
           // additive, from the sidecar / index (no sidecar fetch needed):
           startMonoUs: number | null; startServerUs: number | null; startSynced: boolean;
           videoStartServerUs: number | null;   // robot (log) time of video time 0, from the first TIME_SYNCED
                                                // frame; null if no frame was synced (see tools/orion-sync)
           mp4: string | null;    // additive: H.264 MP4 of this video (POST /recordings/{id}/export), fetch it
                                  // with GET /recordings/{id}/files/{mp4}; null until converted
         }[];
};

// additive: MP4 export job. One job at a time (all cameras of one recording, or one camera).
type ExportState = {
  state: "idle" | "running" | "paused" | "done" | "failed" | "canceled";   // paused: held while a recording runs
  recording: string | null;  // recording id of the current / last job
  video: string | null;      // MKV being converted now
  outputs: string[];         // MP4 files finished by the current / last job
  index: number; count: number;    // position of `video` in the job
  frame: number; frames: number;   // progress within `video`
  encoder: string | null;    // h264_rkmpp | libx264 | libopenh264
  error: string | null;      // why the job failed
  available: boolean;        // ffmpeg with an H.264 encoder is installed on the coprocessor
  unavailableReason: string | null;
};

type CalibrationBoard =
  | { type: "charuco"; squaresX: number; squaresY: number; squareLengthMm: number; markerLengthMm: number;
      dictionary: "DICT_4X4_50"|"DICT_5X5_100"|"DICT_5X5_1000"|"DICT_6X6_250"|string; legacyPattern: boolean }
  | { type: "chessboard"; innerCornersX: number; innerCornersY: number; squareLengthMm: number };

type CalibrationSession = {
  camera: string; active: boolean; board: CalibrationBoard; mode: VideoMode;
  state: "collecting" | "solving" | "solved" | "failed";
  autoCapture: boolean;
  captures: { id: number; corners: number; reprojErrorPx: number | null; rejected: boolean }[];
  coverage: { cols: number; rows: number; cells: number[] };   // 0..1 per cell, row-major
  live: { boardFound: boolean; corners: [number, number][]; steady: boolean; novelty: number } | null;
  result: Calibration | null; error: string | null;
};

type Calibration = {
  camera: string; width: number; height: number; createdAt: string | null;
  cameraMatrix: number[];      // 9, row-major
  distCoeffs: number[];        // 5, 8 or 14 (OpenCV order)
  rmsErrorPx: number; perViewErrorsPx: number[]; numViews: number;
  fovDeg: { horizontal: number; vertical: number; diagonal: number };
  board: CalibrationBoard | null; source: "orion" | "import";
  warnings: string[];          // additive: reasons to calibrate again (under 15 views, below 640x480, error over 1.5 px)
};

// additive: software update
type UpdateStatus = {
  supported: boolean; reason: string | null;   // reason: why this device cannot update itself
  version: string;                             // running now
  state: "idle" | "installing" | "succeeded" | "rolled_back" | "failed";   // of the last update, until DELETE
  from: string | null; to: string | null; message: string;   // message: why it was rolled back / failed
  finishedAt: string | null;
};

// additive: IPv4 address of the Ethernet port (SD-card image only)
type NetworkAddress = {
  supported: boolean; reason: string | null;
  mode: "dhcp" | "static" | "custom" | null;   // custom = set up by hand
  team: number | null; host: number | null;    // static: 10.TE.AM.<host>
};

type FieldLayout = { name: string; builtin: boolean; fieldLengthM: number; fieldWidthM: number;
                     origin: "blue-corner" | "center";   // additive; center: +x toward the blue wall (WPILib 2027)
                     tags: { id: number; pose: Transform3d }[] };
```

## Endpoints

### Status & settings
* `GET /status` → `Status`
* `GET /settings` → `Settings`; `PUT /settings` (full or partial object, merged) → `Settings`
* `GET /logs?limit=500` → `{ lines: LogLine[] }` (each line also carries an additive `seq`)
* additive: `GET /system/logs.zip` → log files of the last runs, system journal, `status.json`, `config.json`
* additive: `GET /system/update` → `UpdateStatus`; `POST /system/update` (body: the release `.tar.gz`) →
  202 `UpdateStatus`. The archive is unpacked and the new oriond is run once before anything changes (400
  `invalid` if it is not a release or is for another processor). 409 `conflict` while the robot is enabled or on
  a field, while a recording runs or another update is being installed; 501 `unsupported`; 507 `storage` (300 MB
  needed). The daemon then restarts; follow `GET /system/update`. `DELETE /system/update` → `UpdateStatus`
  (forget the last result)
* additive: `GET /system/address` → `NetworkAddress`; `PUT /system/address`
  `{ mode: "dhcp" } | { mode: "static", host?: 6..19 }` → 202 `{ address: string | null }`, applied a second later.
  The team number is the one in the settings
* `POST /system/update` and `PUT /system/address` need the header `X-Orion-Request` (any value; 403 without), which
  a page from another site cannot send
* `POST /system/restart` → 202 (restarts the daemon process)
* `POST /system/reboot` → 202 (reboots the device; 403 if not permitted)
* `GET /system/export` → `application/zip` of the whole config (settings, cameras, calibrations, layouts,
  object-detection models as `models/<id>.rknn` + `models/<id>.json`)
* `POST /system/import` (zip body, ≤ 256 MB: it may carry several models) → 200

### Cameras
* `GET /cameras` → `Camera[]` (configured cameras + any newly detected, unconfigured devices with `config.enabled = false`)
* `GET /cameras/{id}` → `Camera`
* `PUT /cameras/{id}/config` (partial `CameraConfig`, deep-merged; applied live — restarts the stream only if `source`/`mode`/`enabled` changed) → `Camera`. On an unknown id it creates the camera (the body must then contain `source`). 409 if the nickname is used by another camera, 400 if it is one NetworkTables uses itself (`status`, `robot`, `control`, `sim`, `devices`); 507 if applied but not saved.
* `PUT /cameras/{id}/controls` `{ [controlId]: number }` → `Control[]` (applied immediately and persisted; 400 unknown control / out of range, 502 if the driver rejects the write)
* additive: `GET /cameras/{id}/focus` → `{ seq: number, sharpness: number }` of the next frame (waits up to 1.5 s). Higher is sharper; only comparable for the same scene
* `DELETE /cameras/{id}` → 204 (forget a camera's config)
* `GET /cameras/{id}/stream.mjpg?overlay=1&scale=2&fps=20&quality=70` → `multipart/x-mixed-replace` JPEG stream (503 `busy` beyond 32 concurrent streams; additive: 503 `bandwidth` when a budget is in force and the previews already open are at the floor of 160x120 @ 2 fps — the message says so). Query values above the camera's `stream` settings are clamped to them while a budget is in force (unlimited: allowed up to full resolution / the camera fps). While a budget is in force the governor lowers each radio stream's fps, then scale, then quality (fair share per stream) and raises them again when there is headroom; the vision pipeline, NT and recording are never affected. (gray preview with optional tag overlay drawn server-side; the dashboard normally draws its own overlay from `frame` events and requests `overlay=0`)
* `GET /cameras/{id}/snapshot.jpg?full=1` → single JPEG (full resolution when `full=1`)

### Calibration
* `POST /cameras/{id}/calibration/session` `{ board: CalibrationBoard, autoCapture?: boolean }` → `CalibrationSession` (starts or replaces the session; detection continues to run)
* `GET /cameras/{id}/calibration/session` → `CalibrationSession` (404 if none)
* `PUT /cameras/{id}/calibration/session` `{ autoCapture: boolean }` → `CalibrationSession` (additive: change options mid-session; captures are kept; 404 no session, 409 no longer collecting)
* `POST /cameras/{id}/calibration/session/capture` → `CalibrationSession` (409 if the board is not visible)
* `DELETE /cameras/{id}/calibration/session/captures/{captureId}` → `CalibrationSession`
* `POST /cameras/{id}/calibration/session/solve` → 202; progress via `calibration` events
* `POST /cameras/{id}/calibration/session/accept` → `Calibration` (saves it and ends the session)
* `DELETE /cameras/{id}/calibration/session` → 204 (cancel)
* `GET /cameras/{id}/calibrations` → `Calibration[]` (one per resolution)
* `PUT /cameras/{id}/calibrations` (`Calibration` body, or a PhotonVision / calibdb JSON export — auto-detected) → `Calibration`
* `DELETE /cameras/{id}/calibrations/{width}x{height}` → 204
* `GET /calibration/board.svg?…board params…` → printable board image

### Field layouts
* `GET /fields` → `FieldLayout[]` (without `tags` unless `?full=1`)
* `GET /fields/{name}` → `FieldLayout`
* `PUT /fields/{name}` (WPILib `AprilTagFieldLayout` JSON, or a WPILib 2027 field file) → `FieldLayout`
* `DELETE /fields/{name}` → 204 (403 for builtin)

### Object detection models (additive)
* `GET /models` → `Model[]`
* `POST /models?filename=<name>.rknn[&name=…][&version=yolov5|yolov8|yolo11][&labels=a,b,c][&width=640&height=640]`
  with the `.rknn` file as the body (`application/octet-stream`, ≤ 64 MB) → 201 `Model`. `filename` is
  required; version, input size and labels are taken from it when it follows a PhotonVision convention
  (`name-640-640-yolov8n.rknn`, `name-RKNN-YOLOV8-640x640-label1_label2<digits>.rknn`), and query parameters
  override them. With neither, the version is read from the model's output tensors (`yolov8` for the layout
  YOLOv8 and YOLO11 share). The id is the file name without the convention's fields, characters outside
  `[A-Za-z0-9._-]` replaced by `_`. 400 `invalid` if the file is not an RKNN model, was converted for a chip
  other than the RK3588, has outputs that are none of the supported layouts, or a parameter is malformed;
  409 `conflict` if a model with that id exists (`&replace=1` overwrites it and keeps the sizes of classes
  whose label stays); 413 `too_large` above 64 MB; 507 on a write failure.
* `PUT /models/{id}` (partial `{ name?, version?, labels?, classes? }`) → `Model`. Cameras using the model
  reload it.
* `DELETE /models/{id}` → 204 (409 `in_use` while a camera has it selected, 404)
* `GET /models/{id}/file` → the `.rknn` file (`application/octet-stream`, download)

### Recording
* `GET /recording` → `RecordingState`
* `POST /recording/start` `{ label?: string, cameras?: string[] }` → `RecordingState` (409 already recording / nothing streaming, 404 unknown camera, 507 free disk below the reserve)
* `POST /recording/stop` → `RecordingState`
* `GET /recordings` → `Recording[]`
* `GET /recordings/{id}` → `Recording`
* `GET /recordings/{id}/files/{file}` → the file, with HTTP Range support (video playback/seek in the browser)
* `GET /recordings/{id}/download` → `application/zip` (video + sidecars)
* `DELETE /recordings/{id}` → 204 (cancels an MP4 export of that recording first)
* additive: `POST /recordings/{id}/export` `{ camera?: string }` → `ExportState`. Converts the MKV (Motion JPEG)
  to H.264 MP4 next to it (`<video>.mp4`): every camera that has no MP4 yet, or only `camera` (converted again
  if it already has one). Keeps the recorded frame times (variable frame rate, video time 0 = first frame), so
  `videoStartServerUs` applies to the MP4 too. Runs `ffmpeg` as a child process on the background cores at
  `SCHED_IDLE` / nice 19, paused (`SIGSTOP`) while a recording runs, stopped if free disk falls below the
  recording reserve. 409 `busy` (another job runs, or the recording is in progress), 503 `unavailable` (no
  ffmpeg with an H.264 encoder: `unavailableReason`), 507 `disk_full`, 404.
* additive: `GET /export` → `ExportState`; `POST /export/cancel` → `ExportState`

### Test only
* `GET /debug/fault`, `POST /debug/fault` exist only when the daemon runs with
  `--enable-fault-injection` (404 otherwise). Body: `{ camera?: string, unplugged?, stallMs?,
  fpsDivisor?, corrupt?: "none"|"corrupt"|"truncate"|"zero"|"wrongsize", corruptEvery?,
  corruptCount?, timestamps?: "none"|"zero"|"backwards"|"jump", timestampJumpUs?, failOpen?,
  failControls?, extraDelayMs?, identity?: { name?, usbPath?, usbId? }, uvcControls?: boolean, storage?: { enospc?: boolean,
  diskFreeMb?: number | null }, clearAll?: boolean, nt?: { candidates: string[] | null },
  resolver?: { hang?: string[], fail?: string[], map?: { [name: string]: string[] } } | null }`.
  additive: `uvcControls` gives a synthetic camera the controls of a USB camera; the writes it saw are in `GET /debug/fault`
  as `controlWrites`.
  additive: `network?: { fmsAttached: boolean | null }` overrides what the daemon believes the robot
  published on /orion/robot/fms_attached (null = back to NT), `network?: { treatLoopbackAsRadio: boolean }`
  counts loopback clients as radio clients (so budgets can be tested on one machine).
  `nt.candidates` replaces the team-number candidate list (`discovery: "team-test"`; null restores
  it); `resolver` makes the named hosts hang forever, fail, or resolve to the given addresses
  (null removes the override). Used by `daemon/tests/faults.py`.
