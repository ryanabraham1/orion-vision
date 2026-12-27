// Types mirroring docs/API.md (HTTP API v1). Fields the daemon sends that the doc does not
// mention are marked "daemon extra" and optional so a stricter/older daemon still type-checks.

export type ApiErrorBody = { error: { code: string; message: string } };

export type VideoMode = {
  width: number;
  height: number;
  fps: number;
  format: 'MJPG' | 'YUYV' | 'GREY' | 'NV12' | 'UYVY' | (string & {});
};

export type Transform3d = { x: number; y: number; z: number; rollDeg: number; pitchDeg: number; yawDeg: number };

export type LatencyMs = {
  exposure: number;
  transfer: number;
  decode: number;
  detect: number;
  pose: number;
  publish: number;
  total: number;
};

export type CameraStatus = {
  id: string;
  nickname: string;
  connected: boolean;
  streaming: boolean;
  error: string | null;
  mode: VideoMode | null;
  fps: number;
  captureFps: number;
  droppedFrames: number;
  tagsSeen: number;
  poseValid: boolean;
  calibrated: boolean;
  timestampSource: 'kernel' | 'dequeue';
  latencyMs: LatencyMs;
  latencyP99Ms: number;
  // daemon extras
  timestampDetail?: string;
  warnings?: string[];
  counters?: {
    framesCaptured: number;
    framesProcessed: number;
    corruptFrames: number;
    badTimestamps: number;
    reconnects: number;
    stalls: number;
    published: number;
  };
  decoder?: string;
  /** Temporal tag tracking (additive; absent on a daemon without it). */
  tracking?: TrackingStatus;
  /** Additive: the camera model and tag size the pose solver uses for the current mode (null = not calibrated; absent on an older daemon). */
  poseModel?: PoseModel | null;
  /** Additive: robot code paused this camera (OrionCamera::SetEnabled(false)). */
  pausedByRobot?: boolean;
  /** Additive: frame-rate limit set by robot code, null = none. */
  fpsLimit?: number | null;
  /** Additive: object detection on the NPU (absent on a daemon without it). */
  objectDetection?: ObjectDetectionStatus;
};

export type ObjectDetectionState = 'off' | 'unavailable' | 'starting' | 'running' | 'error';

/** Object detection on one camera (CameraConfig.objectDetection). Unknown `state` strings (a newer daemon) are shown raw. */
export type ObjectDetectionStatus = {
  /** off = not enabled; unavailable = no usable NPU (Status.npu.reason) or no model selected; error = the model could not be loaded or the workers keep failing. */
  state: ObjectDetectionState | (string & {});
  error: string | null;
  /** Model.id in use. */
  model: string | null;
  /** Output layout found in the model ("yolov8" also covers YOLO11). */
  layout: 'yolov5' | 'yolov8' | (string & {}) | null;
  /** Model input, read from the model. */
  inputWidth: number | null;
  inputHeight: number | null;
  quantized: boolean | null;
  numClasses: number | null;
  /** What is fed to the model (`color` resolved). */
  input: 'color' | 'gray' | null;
  /** Model instances running, and the NPU core of each. */
  workers: number;
  cores: number[];
  /** Results per second. */
  fps: number;
  /** Objects in the latest result. */
  objects: number;
  /** Medians. */
  preprocessMs: number;
  inferenceMs: number;
  postprocessMs: number;
  /** Capture to publish. */
  latencyMs: number;
  latencyP99Ms: number;
  counters: { results: number; stale: number; errors: number; restarts: number };
  warnings: string[];
};

/** The neural processing unit: worker program, Rockchip runtime library and kernel device. `available` does not prove a model loads. */
export type NpuStatus = {
  available: boolean;
  reason: string | null;
  /** Path of orion-npu. */
  worker: string | null;
  /** Path of librknnrt.so. */
  library: string | null;
  /** Runtime (API) and kernel driver versions, known once a model was loaded. */
  runtime: string | null;
  driver: string | null;
  cores: number;
  /** Per-core load in percent; null when the kernel does not report it. */
  loadPercent: number[] | null;
  /** true = a test runtime, not a real NPU. */
  mock: boolean;
};

/** Pinhole + OpenCV distortion, as the daemon projects (`CameraModel::distort_project`). */
export type PoseModel = {
  width: number;
  height: number;
  fx: number;
  fy: number;
  cx: number;
  cy: number;
  /** OpenCV order k1 k2 p1 p2 k3 k4 k5 k6 s1 s2 s3 s4 [tx ty], zero-padded to 14 (tilt is not applied). */
  distCoeffs: number[];
  tagSizeM: number;
  /** Single-tag poses above this ambiguity are flagged invalid by the daemon. */
  maxAmbiguity: number;
};

export type TrackingMode = 'full' | 'tracked' | 'fallback_full';

export type DetectTimes = { p50: number; p99: number; n: number };

/** Rates / fractions over the last 1 s, detectUs over the last 5 s; null when there were no frames. Reason strings may be new ones: show them raw. */
export type TrackingStatus = {
  enabled: boolean;
  mode: TrackingMode | null;
  lastFallbackReason: string | null;
  trackedFraction: number | null;
  meanPixelFraction: number | null;
  numTracks: number;
  fullScansPerS: number | null;
  newTags: number;
  /** Additive: tracked tags not re-found on their frame, since the daemon started. */
  lostTags?: number;
  /** Additive: lost-tag re-search windows run, since the daemon started. */
  researchRois?: number;
  resets: number;
  lastResetReason: string | null;
  detectUs: { full: DetectTimes | null; tracked: DetectTimes | null; fallbackFull: DetectTimes | null };
  /** Additive: map-guided detection (latest frame). */
  mapGuided?: MapGuidedStatus;
};

export type MapGuidedSource = 'robot_pose' | 'vision_gyro' | 'none';

export type MapGuidedStatus = {
  enabled: boolean;
  source: MapGuidedSource | string;
  hints: number;
  hintsAccepted: number;
  hintedTracks: number;
  hintRois: number;
  /** Tags first found through a hint window, since the daemon started. */
  hintNewTags: number;
  residualPx: number | null;
  confirmed: boolean;
  suspended: number;
  hintedFraction: number | null;
  /** Additive (experimental map-trusted mode); absent on an older daemon. */
  trusted?: boolean;
  lastFrameTrusted?: boolean;
  trustedFraction?: number | null;
  lastBreakReason?: TrustBreakReason | string;
  trustBreaks?: number;
};

export type TrustBreakReason = 'none' | 'unhinted_tag' | 'hint_wrong' | 'no_hints';

export type Control = {
  id: string;
  name: string;
  type: 'int' | 'bool' | 'menu';
  min: number;
  max: number;
  step: number;
  default: number;
  value: number;
  menu?: { value: number; label: string }[];
  inactive: boolean;
  unit?: string; // daemon extra
};

export type DetectorConfig = {
  family: 'tag36h11' | 'tag16h5' | 'tag25h9';
  threads: number;
  quadDecimate: number;
  quadSigma: number;
  refineEdges: boolean;
  subpixelRefine: boolean;
  /** Experimental detector path. Absent on older daemons. */
  fastQuads?: boolean;
  /** Experimental whole-pattern detector (tag36h11). Absent on older daemons. */
  patternFit?: boolean;
  decodeSharpening: number;
  maxHamming: number;
  minDecisionMargin: number;
  minTagSidePx: number;
  /** Additive: minimum edge contrast (0-255); absent on older daemons. */
  minWhiteBlackDiff?: number;
  allowedIds: number[];
};

export type PoseConfig = {
  tagSizeM: number;
  multiTag: boolean;
  headingConstrained: 'off' | 'auto' | 'always';
  maxAmbiguity: number;
  maxTagDistanceM: number;
  /** Additive: weight corners by their uncertainty and publish the pose covariance (false = 0.2 behaviour). */
  weightedSolve?: boolean;
  modelSigmaPx?: number;
  headingSigmaDeg?: number;
};

export type TrackingConfig = {
  enabled: boolean;
  fullScanInterval: number;
  scanBands: number;
  bandOverlapPx: number;
  roiMargin: number;
  velocityMargin: number;
  minRoiPx: number;
  maxRois: number;
  maxRoiAreaFraction: number;
  /** 0.05..1: hard per-frame work bound (fraction of the image); above it the frame is a plain full scan. */
  maxFrameWork: number;
  /** false: bounded same-frame re-search of a lost tag, then a full scan next frame; true: same-frame full re-run. */
  strictRerun: boolean;
  /** 0..4096: lost-tag re-search margin, px at 1600 px width. */
  lostSearchPx: number;
  maxFrameGapUs: number;
  maxMissedFrames: number;
  /** Additive: steer the tracker with tag positions predicted from the field layout and the robot pose. */
  mapGuided?: boolean;
  hintMotionMargin?: number;
  maxHintWork?: number;
  hintedScanBands?: number;
  hintSuspendFrames?: number;
  mapPosSigmaM?: number;
  mapYawSigmaDeg?: number;
  /** Additive, experimental: skip the background sweep while the map's predictions hold (safety scan every trustedFullScanInterval frames). */
  mapTrusted?: boolean;
  trustedFullScanInterval?: number;
};

/** Named upper bounds for previews of a camera (docs/API.md CameraConfig.stream). Setting maxFps / scale / quality directly makes it "custom". */
export type StreamPreset = 'low' | 'medium' | 'high' | 'full' | 'custom';

export type StreamConfig = {
  maxFps: number;
  scale: number;
  quality: number;
  overlay: boolean;
  /** Additive: absent on a daemon without bandwidth presets. */
  preset?: StreamPreset;
};

export type CameraConfig = {
  nickname: string;
  enabled: boolean;
  source: string;
  mode: VideoMode;
  controls: Record<string, number>;
  robotToCamera: Transform3d;
  sensorLatencyMs: number;
  cpuAffinity: number[];
  detector: DetectorConfig;
  pose: PoseConfig;
  stream: StreamConfig;
  transferTimeMs?: number; // daemon extra
  /** Additive: which JPEG decoder reads MJPEG frames (absent on a daemon without the choice). */
  jpegDecoder?: 'turbo' | 'parallel';
  lastDevice?: { name: string; usbPath: string }; // daemon extra
  /** Temporal tag tracking (additive; absent on a daemon without it). */
  tracking?: TrackingConfig;
  /** Additive: object detection on the NPU (absent on a daemon without it). */
  objectDetection?: ObjectDetectionConfig;
};

export type ObjectColor = 'auto' | 'color' | 'gray';
export type ObjectSolve = 'auto' | 'ground' | 'size' | 'off';

/** Applied live; changing `model`, `parallelism` or `color` reloads the workers. */
export type ObjectDetectionConfig = {
  enabled: boolean;
  /** Model.id; "" = none. */
  model: string;
  /** 0.01..1 (default 0.5): minimum score. */
  confidence: number;
  /** 0..1 (default 0.45): IoU above which the weaker box of a class is dropped. */
  nms: number;
  /** 1..64 (default 20). */
  maxDetections: number;
  /** 0..1000 (default 0 = every frame the NPU can take). */
  maxFps: number;
  /** 0..3 (default 0 = auto): model instances, one per NPU core. */
  parallelism: number;
  color: ObjectColor;
  /** Class ids to keep; [] = all. */
  classes: number[];
  solve: ObjectSolve;
};

export type Camera = {
  id: string;
  status: CameraStatus;
  config: CameraConfig;
  /** false = detected device with no saved config (config is a proposal). Absent on older daemons. */
  configured?: boolean;
  modes: VideoMode[];
  controls: Control[];
  device: { name: string; usbPath: string; driver: string };
};

export type TagObservation = {
  id: number;
  hamming: number;
  decisionMargin: number;
  corners: [number, number][];
  center: [number, number];
  distanceM: number | null;
  ambiguity: number | null;
  cameraToTag: Transform3d | null;
  usedInPose?: boolean; // daemon extra
  inLayout?: boolean; // daemon extra
  /** Additive: per-corner 1-sigma uncertainty from the detector, px. */
  cornerSd?: [number, number, number, number];
};

export type RobotPose = Transform3d & {
  reprojErrorPx: number;
  tagsUsed: number;
  multiTag: boolean;
  headingConstrained?: boolean; // daemon extra
  ambiguity?: number; // daemon extra
  stdDevs?: [number, number, number]; // daemon extra
  /** Additive: (x, y, θ) covariance as published on NT. */
  covariance?: [[number, number, number], [number, number, number], [number, number, number]];
  /** Additive: true = stdDevs / covariance come from the propagated corner uncertainty; false = distance heuristic. */
  covarianceValid?: boolean;
};

export type TagHint = { id: number; corners: [number, number][]; uncertaintyPx: number };

export type FrameMapGuided = {
  source: MapGuidedSource | string;
  hints: TagHint[];
  hintUs: number;
  hintsAccepted: number;
  hintedTracks: number;
  hintRois: number;
  hintNewTags: number;
  residualPx: number | null;
  confirmed: boolean;
  suspended: number;
  trusted?: boolean;
  breakReason?: TrustBreakReason | string;
};

export type FrameResult = {
  camera: string;
  frameSeq: number;
  captureTimeUs: number;
  width: number;
  height: number;
  tags: TagObservation[];
  robotPose: RobotPose | null;
  timingsUs: { decode: number; detect: number; pose: number; total: number };
  captureServerTimeUs?: number; // daemon extra
  timeSynced?: boolean; // daemon extra
  trackingMode?: TrackingMode; // additive: how this frame was detected
  pixelFraction?: number; // additive: detector pixels / image pixels
  /** Additive: search windows of this frame as [x, y, w, h] in full-resolution pixels (the band is not included); [] on full frames. */
  trackingRois?: Rect4[];
  /** Additive: the rotating scan band searched on this frame ([x, y, w, h], full width); null = none. */
  trackingBand?: Rect4 | null;
  trackingNumRois?: number; // additive: = trackingRois.length
  trackingBandIndex?: number | null; // additive: band index 0..scanBands-1, null if none
  trackingTracks?: number; // additive: tags tracked after this frame
  trackingLostTags?: number; // additive: tracked tags not re-found on this frame
  trackingResearchRois?: number; // additive: lost-tag re-search windows on this frame (the last entries of trackingRois)
  /** Additive: map-guided detection on this frame (hint quads, may lie outside the image). */
  mapGuided?: FrameMapGuided;
};

/** [x, y, w, h] in full-resolution pixels. */
export type Rect4 = [number, number, number, number];

export type ObjectMethod = 'fused' | 'ground' | 'size' | 'floor';

export type DetectedObject = {
  classId: number;
  /** Model.labels[classId], or "class N". */
  label: string;
  confidence: number;
  trackId: number;
  ageFrames: number;
  /** x1, y1, x2, y2 in image pixels. */
  box: [number, number, number, number];
  /** The box touches the image border. */
  clipped: boolean;
  /** Bearing of the box centre in the camera frame, positive = left / up; both null when not calibrated. */
  yawDeg: number | null;
  elevationDeg: number | null;
  /** Robot to object, metres (robot frame); null = no position. */
  robot: [number, number, number] | null;
  /** Camera to object. */
  distanceM: number | null;
  rangeStdM: number | null;
  /** How the position was solved. Unknown strings (a newer daemon) are shown raw. */
  method: ObjectMethod | (string & {}) | null;
  /** Field position, only while the robot publishes its pose. */
  field: [number, number, number] | null;
};

/** SSE `objects` event: the latest object-detection result of a camera. */
export type ObjectsResult = {
  camera: string;
  seq: number;
  captureUs: number;
  captureServerUs: number;
  timeSynced: boolean;
  /** Of the camera image the boxes refer to. */
  width: number;
  height: number;
  inferenceMs: number;
  latencyMs: number;
  calibrated: boolean;
  objects: DetectedObject[];
};

export type ModelVersion = 'yolov5' | 'yolov8' | 'yolo11';

/** Real-world size of one class for the 3D position; all optional (0..10 m). */
export type ModelClass = {
  widthM: number | null;
  heightM: number | null;
  /** Centre above the floor when lying on it; null = heightM / 2. */
  centerHeightM: number | null;
};

/** An object-detection model (docs/OBJECT_DETECTION.md). */
export type Model = {
  /** [A-Za-z0-9._-]{1,64}; the file is <data>/models/<id>.rknn. */
  id: string;
  name: string;
  family: 'rknn' | (string & {});
  version: ModelVersion;
  /** Model input as declared at upload (0 = unknown); the size actually used is in ObjectDetectionStatus. */
  width: number;
  height: number;
  /** Index = class id. */
  labels: string[];
  /** One per label. */
  classes: ModelClass[];
  sizeBytes: number;
  /** Camera ids whose objectDetection.model is this model. */
  usedBy: string[];
};

export type RecordingState = {
  active: boolean;
  label: string | null;
  startedAtUs: number | null;
  durationS: number;
  trigger: 'manual' | 'nt' | 'auto' | null;
  files: { camera: string; file: string; frames: number; droppedFrames: number; bytes: number; skippedFrames?: number }[];
  error?: string | null; // daemon extra
  id?: string | null; // daemon extra
};

export type NtStatus = {
  connected: boolean;
  server: string;
  teamNumber: number | null;
  timeSynced: boolean;
  syncSource: 'udp' | 'nt' | null;
  rttUs: number;
  offsetUs: number;
  jitterUs: number;
  lastSyncAgeMs: number;
  syncSteps: number;
  protocol?: string; // daemon extra
  lastError?: string | null; // daemon extra
  connects?: number; // daemon extra
  malformed?: number; // daemon extra
  udpAlive?: boolean; // daemon extra
  // robot discovery (additive)
  discovery?: 'explicit' | 'team' | 'none' | (string & {});
  candidates?: NtCandidate[];
  connectedHost?: string | null;
  connectedAddress?: string | null;
  udpTarget?: string | null;
};

export type NtCandidate = {
  host: string;
  port: number;
  address: string | null;
  connected: boolean;
  lastError: string | null;
  lastAttemptAgeMs: number | null;
};

export type NetworkInterface = {
  name: string;
  mac: string;
  operstate: 'up' | 'down' | 'unknown' | (string & {});
  speedMbps: number | null;
  ipv4: string[];
  ipv6: string[];
};

export type SystemStatus = {
  cpuTempC: number | null;
  cpuLoad: number[];
  cpuFreqMHz: number[];
  memUsedMb: number;
  memTotalMb: number;
  diskFreeMb: number;
  diskTotalMb: number;
  throttled: boolean;
  rssKb?: number; // daemon extra
  openFds?: number; // daemon extra
  deviceModel?: string | null;
  throttleTempC?: number | null;
  criticalTempC?: number | null;
  throttledAboveC?: number;
  network?: NetworkInterface[];
};

export type Status = {
  version: string;
  gitSha: string;
  hostname: string;
  uptimeS: number;
  simdBackend: string;
  nt: NtStatus;
  system: SystemStatus;
  cameras: CameraStatus[];
  recording: RecordingState;
  /** Additive: bandwidth use and the budget in force. Absent on an older daemon. */
  network?: NetworkStatus;
  /** Additive: the neural processing unit (object detection). Absent on an older daemon. */
  npu?: NpuStatus;
  /** Additive: what is wrong with this coprocessor as a whole, ready to show. */
  warnings?: string[];
  /** Additive: how this coprocessor appears on NetworkTables (/orion/devices/<id>). */
  device?: { id: string; name: string };
  /** Additive: the other coprocessors on the same robot. */
  otherDevices?: { id: string; name: string; version: string; cameras: string[] }[];
};

/** GET /system/update: whether this device can update itself, and how the last update went. */
export type UpdateStatus = {
  supported: boolean;
  /** Why not, when `supported` is false. */
  reason: string | null;
  version: string;
  state: 'idle' | 'installing' | 'succeeded' | 'rolled_back' | 'failed';
  from: string | null;
  to: string | null;
  message: string;
  finishedAt: string | null;
};

/** GET /system/address. `mode` "custom" = set up by hand, not by Orion. */
export type NetworkAddress = {
  supported: boolean;
  reason: string | null;
  mode: 'dhcp' | 'static' | 'custom' | null;
  team: number | null;
  host: number | null;
};

export type FieldModeSetting = 'auto' | 'on' | 'off';

/** Why the budget in force is the one it is. Unknown strings (a newer daemon) are possible: show them raw. */
export type FieldModeReason = 'fms_attached' | 'fms_not_attached' | 'no_fms_topic' | 'forced_on' | 'forced_off' | (string & {});

/** One open MJPEG preview as the governor sees it. */
export type NetworkStream = {
  camera: string;
  client: string;
  /** Loopback clients are never limited. */
  loopback: boolean;
  /** After clamping to the camera's preset. */
  requested: { fps: number; scale: number; quality: number };
  /** What the governor currently allows. */
  effective: { fps: number; scale: number; quality: number };
  mbps: number;
};

/** Rates are bytes written to sockets over the last `windowS` seconds, in Mbit/s. Only radio traffic counts against a budget. */
export type NetworkStatus = {
  fieldMode: {
    /** true = the competition budget is in force. */
    active: boolean;
    setting: FieldModeSetting;
    /** null = never received (robot code does not publish it) or NT down. */
    fmsAttached: boolean | null;
    reason: FieldModeReason;
  };
  /** Budget in force; null = unlimited. */
  budgetMbps: number | null;
  usage: {
    windowS: number;
    totalMbps: number;
    previewMbps: number;
    sseMbps: number;
    apiMbps: number;
    loopbackMbps: number;
    /** NT4 bytes oriond sends to the NT server (robot Ethernet; never limited). */
    ntMbps: number;
    totalBytes: { preview: number; sse: number; api: number; nt: number; loopback: number };
  };
  /** true = the governor is degrading previews below their settings. */
  limited: boolean;
  limitedReason: string | null;
  streams: NetworkStream[];
};

export type NetworkSettings = {
  fieldMode: FieldModeSetting;
  /** 0.5..100, default 4. */
  competitionBudgetMbps: number;
  /** 0.5..1000 or null = unlimited. */
  homeBudgetMbps: number | null;
  /** 1..30, default 10: max `frame` events per camera per SSE client. */
  sseFrameHz: number;
  /** null = every frame; 0 = off; else at most this rate. */
  ntConvenienceHz: number | null;
};

export type Settings = {
  teamNumber: number | null;
  ntServer: string | null;
  hostname: string;
  fieldLayout: string;
  /** Additive: absent on a daemon without bandwidth budgets. */
  network?: NetworkSettings;
  recording: {
    autoRecordOnEnable: boolean;
    maxDiskUseMb: number;
    reserveFreeMb: number;
    rawJpegQuality: number;
    /** Additive: recorded frame-rate cap, 0 = every frame (absent on older daemons). */
    maxFps?: number;
    cameras: string[];
  };
};

export type Recording = {
  id: string;
  label: string;
  match: string | null;
  startedAt: string | null;
  durationS: number;
  sizeBytes: number;
  timeSynced: boolean;
  files: {
    camera: string;
    video: string;
    index: string;
    meta: string;
    frames: number;
    width: number;
    height: number;
    complete?: boolean; // daemon extra
    interrupted?: boolean; // daemon extra
    startMonoUs?: number | null;
    startServerUs?: number | null;
    startSynced?: boolean;
    videoStartServerUs?: number | null;
    mp4?: string | null; // daemon extra: H.264 MP4 made by POST /recordings/{id}/export
  }[];
};

/** MP4 export job on the coprocessor (GET /export). One job at a time. */
export type ExportState = {
  state: 'idle' | 'running' | 'paused' | 'done' | 'failed' | 'canceled';
  recording: string | null;
  video: string | null; // video being converted now
  outputs: string[]; // MP4 files finished by the current / last job
  index: number;
  count: number;
  frame: number;
  frames: number;
  encoder: string | null;
  error: string | null;
  available: boolean; // ffmpeg with an H.264 encoder is installed
  unavailableReason: string | null;
};

/** Fields of the sidecar `<name>.json` the dashboard reads (daemon: recorder.cpp write_meta). */
export type RecordingMeta = {
  camera: string;
  nickname?: string;
  frames: number;
  droppedFrames?: number;
  startServerUs?: number | null;
  startSynced?: boolean;
  trigger?: string;
  complete?: boolean;
};

export type CalibrationBoard =
  | {
      type: 'charuco';
      squaresX: number;
      squaresY: number;
      squareLengthMm: number;
      markerLengthMm: number;
      dictionary: 'DICT_4X4_50' | 'DICT_5X5_100' | 'DICT_5X5_1000' | 'DICT_6X6_250' | (string & {});
      legacyPattern: boolean;
    }
  | { type: 'chessboard'; innerCornersX: number; innerCornersY: number; squareLengthMm: number };

export type CalibrationState = 'collecting' | 'solving' | 'solved' | 'failed';

export type CalibrationSession = {
  camera: string;
  active: boolean;
  board: CalibrationBoard;
  mode: VideoMode;
  state: CalibrationState;
  autoCapture: boolean;
  captures: { id: number; corners: number; reprojErrorPx: number | null; rejected: boolean }[];
  coverage: { cols: number; rows: number; cells: number[] };
  live: { boardFound: boolean; corners: [number, number][]; steady: boolean; novelty: number } | null;
  result: Calibration | null;
  error: string | null;
};

export type Calibration = {
  camera: string;
  width: number;
  height: number;
  createdAt: string | null;
  cameraMatrix: number[];
  distCoeffs: number[];
  rmsErrorPx: number;
  perViewErrorsPx: number[];
  numViews: number;
  fovDeg: { horizontal: number; vertical: number; diagonal: number };
  board: CalibrationBoard | null;
  source: 'orion' | 'import';
  /** Additive: reasons to calibrate again (few views, low resolution, high error). */
  warnings?: string[];
};

export type FieldLayout = {
  name: string;
  builtin: boolean;
  fieldLengthM: number;
  fieldWidthM: number;
  /** Where poses are measured from: the blue-side corner, or the field centre with +x toward the blue wall (WPILib 2027). */
  origin?: 'blue-corner' | 'center';
  tags: { id: number; pose: Transform3d }[];
};

export type LogLevel = 'debug' | 'info' | 'warn' | 'error';
export type LogLine = { tsMs: number; level: LogLevel; msg: string; seq?: number };

/** Events delivered over GET /api/v1/events. */
export type ServerEvent =
  | { event: 'status'; data: Status }
  | { event: 'frame'; data: FrameResult }
  | { event: 'objects'; data: ObjectsResult }
  | { event: 'calibration'; data: CalibrationSession }
  | { event: 'recording'; data: RecordingState }
  | { event: 'log'; data: LogLine };

/** Deep partial for PUT /cameras/{id}/config (server deep-merges). */
export type DeepPartial<T> = { [K in keyof T]?: T[K] extends object ? (T[K] extends unknown[] ? T[K] : DeepPartial<T[K]>) : T[K] };
