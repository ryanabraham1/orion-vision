// In-memory fake of the oriond HTTP API v1 (docs/API.md). Used by `npm run dev:mock`, the
// screenshot script and the Vitest suites. Pure: no sockets, no timers; the caller drives time.

import type {
  Calibration,
  CalibrationBoard,
  CalibrationSession,
  Camera,
  CameraConfig,
  Model,
  ModelClass,
  ModelVersion,
  NpuStatus,
  NtCandidate,
  ObjectDetectionConfig,
  ObjectDetectionStatus,
  ObjectsResult,
  NetworkSettings,
  NetworkStatus,
  NetworkStream,
  StreamPreset,
  Control,
  FieldLayout,
  FrameResult,
  LogLevel,
  LogLine,
  ExportState,
  Recording,
  RecordingMeta,
  TrackingMode,
  TrackingStatus,
  RecordingState,
  ServerEvent,
  Settings,
  Status,
  NetworkAddress,
  UpdateStatus,
  VideoMode,
} from '../src/api/types';
import { parseModelFileName } from '../src/lib/models';
import { LOOP_FRAMES, SRC_H, SRC_W, boardCorners, sceneObjects, sceneTags } from './scene';

export type MockRequest = { method: string; path: string; query: URLSearchParams; body?: unknown; rawBody?: Uint8Array };
export type MockResponse = {
  status: number;
  json?: unknown;
  /** Non-JSON payload (svg, jpeg, zip …). */
  raw?: { type: string; data: string | Uint8Array; filename?: string };
};

export type MockOptions = {
  /** Allow POST /system/reboot (the real daemon needs root). */
  root?: boolean;
  /** Camera ids that start streaming. Default: both configured cameras. */
  seed?: 'full' | 'empty' | 'calibrated';
};

/** Allowed ranges of Settings.network (docs/API.md): [min, max, integer]. */
const NETWORK_RANGES: Record<string, [number, number, boolean]> = {
  competitionBudgetMbps: [0.5, 100, false],
  homeBudgetMbps: [0.5, 1000, false],
  sseFrameHz: [1, 30, true],
  ntConvenienceHz: [0, 120, false],
};

/** Stream presets (docs/API.md CameraConfig.stream.preset). */
const PRESETS: Record<string, { maxFps: number; scale: number; quality: number }> = {
  low: { maxFps: 10, scale: 4, quality: 50 },
  medium: { maxFps: 15, scale: 2, quality: 60 },
  high: { maxFps: 30, scale: 2, quality: 70 },
  full: { maxFps: 30, scale: 1, quality: 85 },
};

type Triple = { fps: number; scale: number; quality: number };
export type MockStream = Omit<NetworkStream, 'mbps'> & { id: number };

/** Rough size of a grey JPEG preview frame: bytes per pixel grow with quality. */
const bytesPerPx = (q: number) => 0.03 + 0.17 * (q / 100) ** 2;
const previewMbps = (w: number, h: number, t: Triple) => (((w / t.scale) * (h / t.scale) * bytesPerPx(t.quality) * t.fps * 8) / 1e6);
const FLOOR_W = 160;

const MODES: VideoMode[] = [
  { width: 1600, height: 1200, fps: 60, format: 'MJPG' },
  { width: 1600, height: 1304, fps: 60, format: 'MJPG' },
  { width: 1600, height: 1200, fps: 30, format: 'YUYV' },
  { width: 1280, height: 800, fps: 120, format: 'MJPG' },
];

/** Allowed ranges of CameraConfig.tracking (docs/API.md): [min, max, integer]. Out of range -> 400 naming the field. */
const TRACKING_RANGES: Record<string, [number, number, boolean]> = {
  fullScanInterval: [0, 10000, true],
  scanBands: [0, 64, true],
  bandOverlapPx: [0, 4096, true],
  roiMargin: [0, 10, false],
  velocityMargin: [0, 10, false],
  minRoiPx: [8, 4096, true],
  maxRois: [1, 256, true],
  maxRoiAreaFraction: [0.01, 1, false],
  maxFrameWork: [0.05, 1, false],
  lostSearchPx: [0, 4096, true],
  maxFrameGapUs: [1000, 10_000_000, true],
  maxMissedFrames: [0, 1000, true],
  hintMotionMargin: [0, 10, false],
  maxHintWork: [0, 1, false],
  hintedScanBands: [0, 64, true],
  hintSuspendFrames: [0, 10000, true],
  mapPosSigmaM: [0, 5, false],
  mapYawSigmaDeg: [0, 45, false],
  trustedFullScanInterval: [1, 10000, true],
};

/** Allowed ranges of CameraConfig.objectDetection (docs/API.md): [min, max, integer]. Out of range -> 400 naming the field. */
const OBJECT_RANGES: Record<string, [number, number, boolean]> = {
  confidence: [0.01, 1, false],
  nms: [0, 1, false],
  maxDetections: [1, 64, true],
  maxFps: [0, 1000, false],
  parallelism: [0, 3, true],
};

const MODEL_VERSIONS: ModelVersion[] = ['yolov5', 'yolov8', 'yolo11'];
const MAX_MODEL_BYTES = 64 * 1024 * 1024;

export function defaultObjectDetection(): ObjectDetectionConfig {
  return { enabled: false, model: '', confidence: 0.5, nms: 0.45, maxDetections: 20, maxFps: 0, parallelism: 0, color: 'auto', classes: [], solve: 'auto' };
}

/** What the daemon calls a model uploaded as `filename`: the file name without `.rknn`, limited to [A-Za-z0-9._-]{1,64}. */
export function modelIdFor(filename: string): string {
  return filename.replace(/^.*[\\/]/, '').replace(/\.rknn$/i, '').replace(/[^A-Za-z0-9._-]+/g, '-').slice(0, 64) || 'model';
}

type MockModel = Omit<Model, 'usedBy'>;

function defaultConfig(nick: string, source: string, enabled: boolean): CameraConfig {
  return {
    nickname: nick,
    enabled,
    source,
    mode: MODES[0]!,
    controls: {},
    robotToCamera: { x: 0.3, y: 0.1, z: 0.5, rollDeg: 0, pitchDeg: -20, yawDeg: 0 },
    sensorLatencyMs: 0.7,
    transferTimeMs: 15,
    cpuAffinity: [],
    jpegDecoder: 'parallel',
    detector: {
      family: 'tag36h11',
      threads: 2,
      quadDecimate: 1,
      quadSigma: 0,
      refineEdges: true,
      subpixelRefine: true,
      fastQuads: false,
      patternFit: false,
      decodeSharpening: 0.25,
      maxHamming: 1,
      minDecisionMargin: 30,
      minTagSidePx: 12,
      allowedIds: [],
    },
    pose: { tagSizeM: 0.1651, multiTag: true, headingConstrained: 'auto', maxAmbiguity: 0.2, maxTagDistanceM: 6, weightedSolve: true, modelSigmaPx: 0.25, headingSigmaDeg: 0.5 },
    stream: { maxFps: 30, scale: 2, quality: 70, overlay: false, preset: 'high' as StreamPreset },
    tracking: { enabled: true, fullScanInterval: 0, scanBands: 6, bandOverlapPx: 128, roiMargin: 0.25, velocityMargin: 0.25, minRoiPx: 64, maxRois: 32, maxRoiAreaFraction: 0.5, maxFrameWork: 0.85, strictRerun: false, lostSearchPx: 256, maxFrameGapUs: 100000, maxMissedFrames: 3, mapGuided: true, hintMotionMargin: 0.1, maxHintWork: 0.15, hintedScanBands: 12, hintSuspendFrames: 30, mapPosSigmaM: 0.1, mapYawSigmaDeg: 1.5, mapTrusted: false, trustedFullScanInterval: 30 },
    objectDetection: defaultObjectDetection(),
  };
}

function defaultControls(): Control[] {
  return [
    { id: 'auto_exposure', name: 'Automatic exposure', type: 'bool', min: 0, max: 1, step: 1, default: 0, value: 0, inactive: false },
    { id: 'exposure_time_absolute', name: 'Exposure', type: 'int', min: 100, max: 33000, step: 100, default: 8000, value: 800, inactive: false, unit: 'us' },
    { id: 'gain', name: 'Gain', type: 'int', min: 0, max: 4, step: 1, default: 2, value: 2, inactive: false },
    {
      id: 'power_line_frequency',
      name: 'Power line frequency',
      type: 'menu',
      min: 0,
      max: 2,
      step: 1,
      default: 2,
      value: 2,
      inactive: false,
      menu: [
        { value: 0, label: 'Disabled' },
        { value: 1, label: '50 Hz' },
        { value: 2, label: '60 Hz' },
      ],
    },
  ];
}

type Cam = {
  id: string;
  config: CameraConfig;
  /** false = detected but never saved (the daemon's `configured` flag). */
  configured: boolean;
  controls: Control[];
  device: Camera['device'];
  streaming: boolean;
  dropped: number;
  calibrations: Calibration[];
  phase: number;
  session: CalibrationSession | null;
  /** Internal: when a solve finishes. */
  solveAt: number | null;
  tagOffset: number;
  /** Tracking resets since the stream started and the last reason (the daemon's `resets` / `lastResetReason`). */
  trackResets?: number;
  trackResetReason?: string;
  /** When the object-detection workers were last (re)loaded: `starting` for a moment after it. */
  odLoadedAt?: number;
};

type FieldStore = FieldLayout & { raw?: unknown };

const err = (status: number, code: string, message: string): MockResponse => ({ status, json: { error: { code, message } } });
const ok = (json: unknown, status = 200): MockResponse => ({ status, json });

function fieldTags(n: number): FieldLayout['tags'] {
  const tags: FieldLayout['tags'] = [];
  for (let i = 1; i <= n; i++) tags.push({ id: i, pose: { x: 1 + (i % 8) * 2, y: i <= n / 2 ? 0.1 : 8.1, z: 1.2, rollDeg: 0, pitchDeg: 0, yawDeg: i <= n / 2 ? 90 : -90 } });
  return tags;
}

export function boardKey(b: CalibrationBoard): string {
  return b.type === 'charuco' ? `charuco ${b.squaresX}x${b.squaresY}` : `chessboard ${b.innerCornersX}x${b.innerCornersY}`;
}

export class MockDaemon {
  now = 0;
  cams: Cam[] = [];
  settings: Settings;
  fields: FieldStore[];
  recordings: Recording[];
  recording: RecordingState = { active: false, label: null, startedAtUs: null, durationS: 0, trigger: null, files: [] };
  /** MP4 export job; `exportAvailable = false` mimics a coprocessor without ffmpeg. */
  exportAvailable = true;
  exportJob: ExportState = { state: 'idle', recording: null, video: null, outputs: [], index: 0, count: 0, frame: 0, frames: 0, encoder: null, error: null, available: true, unavailableReason: null };
  private exportQueue: { rec: Recording; file: Recording['files'][number] }[] = [];
  logs: LogLine[] = [];
  root: boolean;
  /** When set, the "daemon" is down until this time (ms). */
  downUntil = 0;
  /** Tests / screenshots: hold every camera in one tracking mode instead of the built-in 20 s cycle. */
  trackingPin: TrackingMode | null = null;
  /** Mock only: `false` makes the daemon behave like one without temporal tag tracking (no `tracking` anywhere). */
  trackingSupported = true;
  /** Mock only: `false` imitates an older daemon with no bandwidth budgets (no Status.network, Settings.network or stream.preset). */
  networkSupported = true;
  /** Mock only: `false` imitates an older daemon without object detection (no Status.npu, no `objectDetection` anywhere, no /models). */
  objectsSupported = true;
  /**
   * Object-detection scenario (also `GET /mock/npu?mode=…` on the mock HTTP server): `ok` = models load and run; `unavailable` =
   * the runtime library was not found (Status.npu.available false, cameras `unavailable`); `error` = the NPU is there but the
   * model fails to load (cameras `error`).
   */
  npuMode: 'ok' | 'unavailable' | 'error' = 'ok';
  /** Status.npu.mock: true = the test runtime of a development machine, which the dashboard must say clearly. */
  npuMock = false;
  /** false = the kernel does not report the per-core NPU load (Status.npu.loadPercent null). */
  npuLoadReadable = true;
  /** Shown in every running camera's ObjectDetectionStatus.warnings. */
  objectWarnings: string[] = [];
  /** Uploaded object-detection models (`usedBy` is derived from the camera configs). */
  models: MockModel[] = [];
  /** Demo / test hook: what the robot published on /orion/robot/fms_attached (null = never; also settable with POST /debug/fault { network: { fmsAttached } }). */
  fmsAttached: boolean | null = null;
  /** Accepted for compatibility with the real daemon's debug route; the mock counts every client as radio. */
  treatLoopbackAsRadio = false;
  /** Open previews. The mock HTTP server registers one per stream.mjpg request; tests call openStream directly. */
  streams: MockStream[] = [];
  private streamSeq = 1;
  restarts = 0;
  version = '0.9.2';
  /** Status.warnings and Status.otherDevices. */
  warnings: string[] = [];
  otherDevices: NonNullable<Status['otherDevices']> = [];
  update: UpdateStatus = { supported: true, reason: null, version: '0.9.2', state: 'idle', from: null, to: null, message: '', finishedAt: null };
  /** How the next installed update ends (3 s after it starts, with the daemon down in between). */
  updateResult: 'succeeded' | 'rolled_back' = 'succeeded';
  private updateDoneAt = 0;
  address: NetworkAddress = { supported: true, reason: null, mode: 'dhcp', team: null, host: null };
  /** What robot code asked for, by nickname (/orion/<camera>/enabled and fps_limit). */
  robotPaused: string[] = [];
  robotFpsLimit: Record<string, number> = {};
  private focusSeq = 0;
  /** Requests received, for assertions. */
  calls: { method: string; path: string; body?: unknown; /** The query string, without the `?`. */ query?: string }[] = [];
  /** Inject failures: path substring -> response (first match, consumed when `once`). */
  faults: { match: string; method?: string; res: MockResponse; once?: boolean }[] = [];
  private lastStatus = -1e9;
  private lastFrame = -1e9;
  private lastObjects = -1e9;
  private frameSeq = 0;
  private recMs = 0;
  private cpu = [22, 18, 31, 12, 64, 58, 66, 55];
  private events: ServerEvent[] = [];
  private seq = 1;

  constructor(opts: MockOptions = {}) {
    this.root = opts.root ?? false;
    const empty = opts.seed === 'empty';
    const front: Cam = {
      id: 'usb-0:1.2',
      configured: true,
      config: defaultConfig('front', 'v4l2:platform-xhci-hcd.0-usb-0:1.2:1.0-video-index0', true),
      controls: defaultControls(),
      device: { name: 'ThriftyCam', usbPath: 'platform-xhci-hcd.0-usb-0:1.2:1.0-video-index0', driver: 'uvcvideo' },
      streaming: true,
      dropped: 0,
      calibrations: [],
      phase: 0,
      session: null,
      solveAt: null,
      tagOffset: 0,
    };
    const rear: Cam = {
      ...front,
      configured: true,
      id: 'usb-0:1.3',
      config: defaultConfig('rear', 'v4l2:platform-xhci-hcd.0-usb-0:1.3:1.0-video-index0', true),
      controls: defaultControls(),
      device: { name: 'ThriftyCam', usbPath: 'platform-xhci-hcd.0-usb-0:1.3:1.0-video-index0', driver: 'uvcvideo' },
      dropped: 2,
      phase: 40,
      tagOffset: 4,
      calibrations: [],
    };
    const fresh: Cam = {
      ...front,
      configured: false,
      id: 'usb-0:1.4',
      config: { ...defaultConfig('cam2', 'v4l2:platform-xhci-hcd.0-usb-0:1.4:1.0-video-index0', false) },
      controls: [],
      device: { name: 'ThriftyCam', usbPath: 'platform-xhci-hcd.0-usb-0:1.4:1.0-video-index0', driver: 'uvcvideo' },
      streaming: false,
      calibrations: [],
      tagOffset: 0,
    };
    const cal = (cam: string, w: number, h: number, rms: number): Calibration => ({
      camera: cam,
      width: w,
      height: h,
      createdAt: '2026-11-21T18:04:11Z',
      cameraMatrix: [1210.4, 0, w / 2 + 3.1, 0, 1208.9, h / 2 - 2.4, 0, 0, 1],
      distCoeffs: [-0.28, 0.09, 0, 0, -0.01],
      rmsErrorPx: rms,
      perViewErrorsPx: [0.21, 0.18, 0.25, 0.3, 0.22],
      numViews: 24,
      fovDeg: { horizontal: 66.2, vertical: 52.1, diagonal: 78.4 },
      board: { type: 'charuco', squaresX: 8, squaresY: 11, squareLengthMm: 20, markerLengthMm: 15, dictionary: 'DICT_5X5_100', legacyPattern: false },
      source: 'orion',
    });
    if (opts.seed !== 'empty') {
      front.calibrations = [cal(front.id, 1600, 1200, 0.24), cal(front.id, 1280, 800, 0.41)];
      rear.calibrations = opts.seed === 'calibrated' ? [cal(rear.id, 1600, 1200, 0.33)] : [];
    }
    const size = (widthM: number | null, heightM: number | null, centerHeightM: number | null = null): ModelClass => ({ widthM, heightM, centerHeightM });
    this.models = empty
      ? []
      : [
          { id: 'gamepieces-RKNN-YOLO11-640x640-algae_coral', name: 'Game pieces 2025', family: 'rknn', version: 'yolo11', width: 640, height: 640, labels: ['algae', 'coral'], classes: [size(0.41, 0.41), size(0.3, 0.11)], sizeBytes: 9_812_480 },
          { id: 'notes-640-640-yolov8n', name: 'notes-640-640-yolov8n', family: 'rknn', version: 'yolov8', width: 640, height: 640, labels: ['note'], classes: [size(null, null)], sizeBytes: 4_317_184 },
        ];
    // The front camera detects objects out of the box, so the overlay, the list and the readout have something to show.
    if (!empty) front.config.objectDetection = { ...defaultObjectDetection(), enabled: true, model: this.models[0]!.id };
    this.cams = empty ? [fresh] : [front, rear, fresh];
    this.settings = {
      teamNumber: 3256,
      ntServer: null,
      hostname: 'orion-1',
      fieldLayout: '2026-welded',
      network: { fieldMode: 'auto', competitionBudgetMbps: 4, homeBudgetMbps: null, sseFrameHz: 10, ntConvenienceHz: null },
      recording: { autoRecordOnEnable: true, maxDiskUseMb: 20000, reserveFreeMb: 2000, rawJpegQuality: 85, cameras: [] },
    };
    this.fields = [
      { name: '2026-welded', builtin: true, fieldLengthM: 16.54, fieldWidthM: 8.21, tags: fieldTags(22) },
      { name: '2025-welded', builtin: true, fieldLengthM: 17.55, fieldWidthM: 8.05, tags: fieldTags(22) },
      { name: '2024-crescendo', builtin: true, fieldLengthM: 16.54, fieldWidthM: 8.21, tags: fieldTags(16) },
    ];
    const rec = (id: string, label: string, match: string | null, durationS: number, mb: number, synced: boolean, cams: string[]): Recording => ({
      id,
      label,
      match,
      startedAt: '2026-11-22T15:30:00Z',
      durationS,
      sizeBytes: mb * 1_000_000,
      timeSynced: synced,
      files: cams.map((c, i) => ({ camera: c, video: `${id}-${c}.mkv`, index: `${id}-${c}.frames.csv`, meta: `${id}-${c}.json`, frames: Math.round(durationS * 59.9) - i * 30, width: 1600, height: 1200, complete: true, startMonoUs: 4_120_000_000 + i * 900, startServerUs: synced ? 31_184_000 + i * 1200 : null, startSynced: synced, videoStartServerUs: synced ? 31_184_000 + i * 1200 + 16_700 : null })),
    });
    const both = [front.id, rear.id];
    this.recordings = empty
      ? []
      : [
          rec('20261122-153000', 'qm41', 'qm41', 150, 612, true, both),
          rec('20261122-141500', 'qm37', 'qm37', 151, 608, true, both),
          rec('20261122-130200', 'qm33', 'qm33', 150, 597, true, both),
          rec('20261121-171000', 'practice-3', null, 252, 502, true, [front.id]),
          rec('20261121-160500', 'pit-test', null, 65, 263, false, both),
          rec('20261121-151200', 'qm29', 'qm29', 150, 601, true, both),
        ];
    this.log('info', 'oriond 0.9.2 starting (mock)');
    this.log('info', 'NT4 connected to 10.32.56.2');
    this.log('info', 'time sync: UDP server, offset +1284019337 us');
    this.log('warn', 'camera usb-0:1.3: 2 frames dropped (USB bandwidth)');
  }

  // ---------- helpers ----------
  private log(level: LogLevel, msg: string) {
    const l: LogLine = { tsMs: Date.now() - 1000 * (60 - (this.logs.length % 60)), level, msg, seq: this.seq++ };
    this.logs.push(l);
    this.events.push({ event: 'log', data: l });
    if (this.logs.length > 1000) this.logs.shift();
  }

  get down(): boolean {
    return this.now < this.downUntil;
  }

  private cam(id: string): Cam | undefined {
    return this.cams.find((c) => c.id === id);
  }

  private currentCal(c: Cam): Calibration | undefined {
    const m = c.config.mode;
    return c.calibrations.find((x) => x.width === m.width && x.height === m.height);
  }

  /**
   * What temporal tracking is doing right now. A 20 s cycle (shifted per camera): a full scan right after the
   * stream starts, tracked frames, one fallback full scan when a tag is "lost". No tags in view = full scans
   * (nothing to follow). `trackingPin` overrides the cycle.
   */
  private trackNow(c: Cam, tags: number): { mode: TrackingMode; reason: string | null; tracked: number; pixels: number } {
    const t = c.config.tracking!;
    const full = { mode: 'full' as TrackingMode, tracked: 0, pixels: 1 };
    if (!t.enabled) return { ...full, reason: 'disabled' };
    const s = (this.now / 1000 + c.phase * 0.5) % 20;
    const pin = this.trackingPin;
    const mode: TrackingMode = pin ?? (tags === 0 ? 'full' : s < 1.5 ? 'full' : s >= 15 && s < 16 ? 'fallback_full' : 'tracked');
    const perFrame = Math.min(0.9, (t.scanBands > 0 ? 1 / t.scanBands : 0) + 0.02 * tags);
    if (mode === 'tracked') return { mode, reason: null, tracked: 0.94 - 0.02 * Math.sin(this.now / 900), pixels: 0.94 * perFrame + 0.06 };
    if (mode === 'fallback_full') return { mode, reason: 'tag_lost', tracked: 0.7, pixels: 0.7 * perFrame + 0.3 * 1.15 };
    return { mode, reason: tags === 0 ? 'no_tracks' : 'first_frame', tracked: tags === 0 ? 0 : 0.3, pixels: 1 };
  }

  private trackingStatus(c: Cam, live: boolean, tags: number, fps: number): TrackingStatus {
    const t = c.config.tracking!;
    const resets = (c.trackResets ?? 1) + Math.floor(this.now / 60000);
    const resetReason = c.trackResetReason ?? 'stream_start';
    if (!live) {
      return { enabled: t.enabled, mode: null, lastFallbackReason: null, trackedFraction: null, meanPixelFraction: null, numTracks: 0, fullScansPerS: null, newTags: 0, lostTags: 0, researchRois: 0, resets: 0, lastResetReason: null, detectUs: { full: null, tracked: null, fallbackFull: null } };
    }
    const n = this.trackNow(c, tags);
    const frames5 = Math.round(fps * 5);
    const split = (share: number) => Math.max(1, Math.round(frames5 * share));
    return {
      enabled: t.enabled,
      mode: n.mode,
      lastFallbackReason: n.reason,
      trackedFraction: n.tracked,
      meanPixelFraction: n.pixels,
      numTracks: t.enabled ? tags : 0,
      fullScansPerS: fps * (1 - n.tracked),
      newTags: Math.floor(this.now / 3000) % 40,
      lostTags: Math.floor(this.now / 20000) * (t.strictRerun ? 0 : 1),
      researchRois: Math.floor(this.now / 20000) * 2,
      resets,
      lastResetReason: resetReason,
      detectUs: {
        full: { p50: 2400, p99: 3150, n: split(t.enabled ? 0.05 : 1) },
        tracked: t.enabled && n.tracked > 0 ? { p50: 780, p99: 1650, n: split(n.tracked) } : null,
        fallbackFull: t.enabled && n.mode === 'fallback_full' ? { p50: 3350, p99: 4300, n: split(0.02) } : null,
      },
      mapGuided: {
        enabled: t.enabled && t.mapGuided !== false,
        source: t.enabled && t.mapGuided !== false && tags > 0 ? 'robot_pose' : 'none',
        hints: t.enabled && t.mapGuided !== false && tags > 0 ? tags + 1 : 0,
        hintsAccepted: t.enabled && t.mapGuided !== false && tags > 0 ? tags + 1 : 0,
        hintedTracks: t.enabled && t.mapGuided !== false ? tags : 0,
        hintRois: t.enabled && t.mapGuided !== false && tags > 0 ? 1 : 0,
        hintNewTags: Math.floor(this.now / 5000) % 20,
        residualPx: t.enabled && t.mapGuided !== false && tags > 0 ? 1.4 : null,
        confirmed: tags > 0,
        suspended: 0,
        hintedFraction: t.enabled && t.mapGuided !== false ? 1 : null,
        trusted: t.enabled && t.mapGuided !== false && t.mapTrusted === true,
        lastFrameTrusted: t.enabled && t.mapGuided !== false && t.mapTrusted === true && tags > 0,
        trustedFraction: t.enabled && t.mapGuided !== false && t.mapTrusted === true ? 0.9 : null,
        lastBreakReason: t.enabled && t.mapGuided !== false && t.mapTrusted === true && tags === 0 ? 'no_hints' : 'none',
        trustBreaks: 0,
      },
    };
  }

  private camStatus(c: Cam): Camera['status'] {
    const live = c.streaming && c.config.enabled;
    const jitter = (k: number) => Math.sin(this.now / 700 + c.phase + k) * 0.15;
    const tags = live ? sceneTags((Math.floor(this.now / 66) + c.phase) % LOOP_FRAMES, c.tagOffset).length : 0;
    const fps = live ? 60 - Math.abs(jitter(1)) * 0.5 : 0;
    const tracking = this.trackingSupported && c.config.tracking ? this.trackingStatus(c, live, tags, fps) : undefined;
    // tracked frames detect faster than full ones, and the latency breakdown follows
    const detect = tracking?.mode === 'tracked' ? 0.8 : 2.4;
    const turboExtra = c.config.jpegDecoder === 'turbo' ? 1.5 : 0; // the standard decoder takes longer than the two-core one
    return {
      id: c.id,
      nickname: c.config.nickname,
      connected: true,
      streaming: live,
      error: null,
      mode: live ? c.config.mode : null,
      fps,
      captureFps: live ? 60 : 0,
      droppedFrames: live ? c.dropped : 0,
      tagsSeen: tags,
      poseValid: live && tags > 0 && !!this.currentCal(c),
      calibrated: !!this.currentCal(c),
      timestampSource: 'kernel',
      latencyMs: live ? { exposure: 0.4, transfer: 15.5 + jitter(2), decode: 2.9 + turboExtra + jitter(3), detect: detect + jitter(4), pose: 0.15, publish: 0.05, total: 21.4 + turboExtra - (2.4 - detect) + jitter(5) } : { exposure: 0, transfer: 0, decode: 0, detect: 0, pose: 0, publish: 0, total: 0 },
      latencyP99Ms: live ? 23.8 : 0,
      warnings: [],
      pausedByRobot: this.robotPaused.includes(c.config.nickname),
      fpsLimit: this.robotFpsLimit[c.config.nickname] ?? null,
      counters: { framesCaptured: Math.floor(this.now / 16), framesProcessed: Math.floor(this.now / 16), corruptFrames: 0, badTimestamps: 0, reconnects: 0, stalls: 0, published: Math.floor(this.now / 16) },
      decoder: c.config.jpegDecoder === 'turbo' ? 'libjpeg-turbo' : 'parallel (2 threads)',
      ...(tracking ? { tracking } : {}),
      ...(this.objectsSupported && c.config.objectDetection ? { objectDetection: this.odStatus(c) } : {}),
    };
  }

  // ---------- object detection: models, NPU, per-camera status, results ----------

  private modelJson(m: MockModel): Model {
    return { ...structuredClone(m), usedBy: this.cams.filter((c) => c.config.objectDetection?.model === m.id).map((c) => c.id) };
  }

  /** Cameras whose detector would be running right now, and how the three NPU cores are shared between them. */
  private odRunning(): Cam[] {
    if (this.npuMode !== 'ok') return [];
    return this.cams.filter((c) => {
      const od = c.config.objectDetection;
      return !!od?.enabled && c.streaming && c.config.enabled && this.models.some((m) => m.id === od.model);
    });
  }

  private odCores(c: Cam): number[] {
    const running = this.odRunning();
    const idx = running.indexOf(c);
    if (idx < 0) return [];
    const want = c.config.objectDetection!.parallelism;
    // auto: all three cores for one camera, shared when two cameras detect
    const share = running.length === 1 ? 3 : idx === 0 ? 2 : 1;
    const n = Math.max(1, Math.min(want > 0 ? want : share, share));
    const first = running.length === 1 || idx === 0 ? 0 : 2;
    return Array.from({ length: n }, (_, k) => first + k);
  }

  private odStatus(c: Cam): ObjectDetectionStatus {
    const od = c.config.objectDetection!;
    const idle: ObjectDetectionStatus = { state: 'off', error: null, model: null, layout: null, inputWidth: null, inputHeight: null, quantized: null, numClasses: null, input: null, workers: 0, cores: [], fps: 0, objects: 0, preprocessMs: 0, inferenceMs: 0, postprocessMs: 0, latencyMs: 0, latencyP99Ms: 0, counters: { results: 0, stale: 0, errors: 0, restarts: 0 }, warnings: [] };
    if (!od.enabled) return idle;
    const model = this.models.find((m) => m.id === od.model);
    if (this.npuMode === 'unavailable') return { ...idle, state: 'unavailable', model: od.model || null };
    if (!od.model) return { ...idle, state: 'unavailable' };
    if (!model) return { ...idle, state: 'error', model: od.model, error: `model "${od.model}" not found` };
    if (this.npuMode === 'error') {
      return { ...idle, state: 'error', model: model.id, error: 'rknn_init failed (-6): the model was converted with rknn-toolkit2 2.4.0, newer than the runtime 2.3.2', counters: { results: 0, stale: 0, errors: 0, restarts: 3 + Math.floor(this.now / 5000) } };
    }
    const live = c.streaming && c.config.enabled;
    const facts = { model: model.id, layout: model.version === 'yolov5' ? ('yolov5' as const) : ('yolov8' as const), inputWidth: model.width || 640, inputHeight: model.height || 640, quantized: true, numClasses: model.labels.length, input: od.color === 'auto' ? (c.config.mode.format === 'GREY' ? ('gray' as const) : ('color' as const)) : od.color };
    if (!live || this.now - (c.odLoadedAt ?? -1e9) < 800) return { ...idle, ...facts, state: 'starting' };
    const cores = this.odCores(c);
    const wob = Math.sin(this.now / 800 + c.phase);
    const fps = Math.min(60, cores.length * 55, od.maxFps > 0 ? od.maxFps : Infinity) - Math.abs(wob) * 0.6;
    return {
      ...idle,
      ...facts,
      state: 'running',
      workers: cores.length,
      cores,
      fps,
      objects: this.objectsFor(c, (Math.floor(this.now / 66) + c.phase) % LOOP_FRAMES, false).objects.length,
      preprocessMs: 1.8 + wob * 0.1,
      inferenceMs: 17.4 + wob * 0.5,
      postprocessMs: 0.4,
      latencyMs: 36.1 + wob * 0.8,
      latencyP99Ms: 44.9,
      counters: { results: Math.floor((this.now / 1000) * fps), stale: Math.floor(this.now / 9000), errors: 0, restarts: 0 },
      warnings: [...this.objectWarnings],
    };
  }

  private npuStatus(): NpuStatus {
    const down = this.npuMode === 'unavailable';
    const running = this.odRunning();
    const busy = new Set(running.flatMap((c) => this.odCores(c)));
    return {
      available: !down,
      reason: down ? 'librknnrt.so not found (looked in /opt/orion/lib, /usr/lib)' : null,
      worker: '/opt/orion/bin/orion-npu',
      library: down ? null : '/opt/orion/lib/librknnrt.so',
      runtime: running.length > 0 ? '2.3.2' : null,
      driver: running.length > 0 ? '0.9.8' : null,
      cores: 3,
      loadPercent: down || !this.npuLoadReadable ? null : [0, 1, 2].map((k) => (busy.has(k) ? Math.round(52 + 9 * Math.sin(this.now / 1100 + k * 2)) : 0)),
      mock: this.npuMock,
    };
  }

  /**
   * The `objects` result of a camera for loop position `loopIndex`: the scene's objects after the confidence threshold, the
   * class filter and `maxDetections`, with a bearing and a robot-relative position while the camera is calibrated.
   */
  objectsFor(c: Cam, loopIndex: number, count = true): ObjectsResult {
    const od = c.config.objectDetection!;
    const model = this.models.find((m) => m.id === od.model);
    const W = c.config.mode.width;
    const H = c.config.mode.height;
    const kx = W / SRC_W;
    const ky = H / SRC_H;
    const cal = this.currentCal(c);
    const fx = cal ? cal.cameraMatrix[0]! * (W / cal.width) : 0;
    const mount = c.config.robotToCamera;
    const deg = 180 / Math.PI;
    const n = model?.labels.length ?? 0;
    const objects = sceneObjects(loopIndex, c.tagOffset)
      .map((o) => ({ ...o, classId: n > 0 ? o.classId % n : o.classId })) // a one-class model calls everything its one class
      .filter((o) => o.confidence >= od.confidence && (od.classes.length === 0 || od.classes.includes(o.classId)))
      .sort((a, b) => b.confidence - a.confidence)
      .slice(0, od.maxDetections)
      .map((o): ObjectsResult['objects'][number] => {
        const box: [number, number, number, number] = [o.box[0] * kx, o.box[1] * ky, o.box[2] * kx, o.box[3] * ky];
        const yaw = cal ? -Math.atan(((box[0] + box[2]) / 2 - W / 2) / fx) * deg : null;
        const elevation = cal ? -Math.atan(((box[1] + box[3]) / 2 - H / 2) / fx) * deg : null;
        const geo = model?.classes[o.classId];
        const sized = !!geo && (geo.widthM != null || geo.heightM != null);
        const solved = cal && od.solve !== 'off' && yaw != null;
        const heading = solved ? (mount.yawDeg + yaw) / deg : 0;
        const robot: [number, number, number] | null = solved ? [mount.x + o.distanceM * Math.cos(heading), mount.y + o.distanceM * Math.sin(heading), sized ? (geo.centerHeightM ?? (geo.heightM ?? geo.widthM ?? 0) / 2) : 0] : null;
        const method = !solved ? null : !sized ? 'floor' : od.solve === 'auto' ? 'fused' : od.solve;
        return {
          classId: o.classId,
          label: model?.labels[o.classId] ?? `class ${o.classId}`,
          confidence: o.confidence,
          trackId: o.trackId,
          ageFrames: Math.floor(this.now / 33) % 6000,
          box,
          clipped: o.clipped,
          yawDeg: yaw,
          elevationDeg: elevation,
          robot,
          distanceM: solved ? o.distanceM : null,
          rangeStdM: solved ? o.distanceM * (method === 'fused' ? 0.035 : 0.06) : null,
          method,
          field: robot ? [5.214 + robot[0] * 0.91 - robot[1] * 0.41, 3.087 + robot[0] * -0.41 + robot[1] * 0.91, robot[2]] : null,
        };
      });
    return { camera: c.id, seq: count ? this.frameSeq : 0, captureUs: Math.round(this.now * 1000), captureServerUs: Math.round(this.now * 1000) + 1_284_019_337, timeSynced: true, width: W, height: H, inferenceMs: 17.4, latencyMs: 36.1, calibrated: !!cal, objects };
  }

  private cameraJson(c: Cam): Camera {
    const config = structuredClone(c.config);
    if (!this.trackingSupported) delete config.tracking;
    if (!this.objectsSupported) delete config.objectDetection;
    if (!this.networkSupported) delete config.stream.preset;
    return { id: c.id, status: this.camStatus(c), config, configured: c.configured, modes: c.streaming || c.config.enabled ? MODES : [], controls: c.controls, device: c.device };
  }

  private updateJson(): UpdateStatus {
    if (this.update.state === 'installing' && this.now >= this.updateDoneAt) {
      const good = this.updateResult === 'succeeded';
      if (good) this.version = this.update.to!;
      this.update = { ...this.update, state: this.updateResult, message: good ? '' : 'it did not start', finishedAt: '2026-01-01T12:00:00Z' };
    }
    return { ...this.update, version: this.version };
  }

  statusJson(): Status {
    this.updateJson();
    const used = this.recording.active ? 1 : 0;
    return {
      version: this.version,
      warnings: this.warnings,
      device: { id: 'c0742bfe1a02', name: this.settings.hostname },
      otherDevices: this.otherDevices,
      gitSha: '3f9c1a7d2e',
      hostname: this.settings.hostname,
      uptimeS: this.now / 1000 + 5025,
      simdBackend: 'neon',
      nt: this.ntStatus(),
      system: {
        cpuTempC: 61,
        cpuLoad: this.cpu.map((p, i) => Math.max(0.02, Math.min(0.98, (p + Math.sin(this.now / 1500 + i) * 6) / 100))),
        cpuFreqMHz: [1800, 1800, 1800, 1800, 2400, 2400, 2400, 2400],
        memUsedMb: 412 + used * 30,
        memTotalMb: 7860,
        diskFreeMb: 48200 - Math.round(this.recMs / 1000) * 4,
        diskTotalMb: 118000,
        throttled: false,
        rssKb: 210000,
        openFds: 48,
        deviceModel: 'Orange Pi 5',
        throttleTempC: 85,
        criticalTempC: 105,
        throttledAboveC: 80,
        network: [
          { name: 'eth0', mac: 'c2:5b:3e:91:07:aa', operstate: 'up', speedMbps: 1000, ipv4: [`10.${Math.floor((this.settings.teamNumber ?? 0) / 100)}.${(this.settings.teamNumber ?? 0) % 100}.11/24`], ipv6: ['fe80::c05b:3eff:fe91:7aa/64'] },
        ],
      },
      cameras: this.cams.map((c) => this.camStatus(c)),
      recording: this.recordingState(),
      ...(this.networkSupported ? { network: this.networkStatus() } : {}),
      ...(this.objectsSupported ? { npu: this.npuStatus() } : {}),
    };
  }

  // ---------- bandwidth: field mode, budget, governor ----------

  private fieldActive(): boolean {
    const m = this.settings.network?.fieldMode ?? 'auto';
    return m === 'on' || (m === 'auto' && this.fmsAttached === true);
  }

  /** The budget in force in Mbit/s, null = unlimited. */
  budget(): number | null {
    const n = this.settings.network;
    if (!n) return null;
    return this.fieldActive() ? n.competitionBudgetMbps : n.homeBudgetMbps;
  }

  private fieldReason(): NetworkStatus['fieldMode']['reason'] {
    const m = this.settings.network?.fieldMode ?? 'auto';
    if (m === 'on') return 'forced_on';
    if (m === 'off') return 'forced_off';
    return this.fmsAttached === true ? 'fms_attached' : this.fmsAttached === false ? 'fms_not_attached' : 'no_fms_topic';
  }

  private liveCams(): number {
    return this.cams.filter((c) => c.streaming && c.config.enabled).length;
  }

  /** Radio traffic other than previews, modelled: `frame` events per camera at sseFrameHz, status at 4 Hz, a trickle of API calls. */
  private sseMbps(): number {
    const hz = this.settings.network?.sseFrameHz ?? 30;
    return ((Math.min(hz, 30) * this.liveCams() * 1600 + 4 * 3200) * 8) / 1e6;
  }
  private apiMbps(): number {
    return 0.03;
  }
  private ntMbps(): number {
    const hz = this.settings.network?.ntConvenienceHz;
    const conv = hz === 0 ? 0 : (hz == null ? 60 : Math.min(hz, 60)) * this.liveCams() * 220 * 8 / 1e6;
    return 0.24 * (this.liveCams() / 2) + conv + 0.05;
  }

  private camDims(id: string): { w: number; h: number } {
    const m = this.cam(id)?.config.mode ?? MODES[0]!;
    return { w: m.width, h: m.height };
  }
  private floorScale(id: string): number {
    return Math.ceil(this.camDims(id).w / FLOOR_W);
  }
  private radio(): MockStream[] {
    return this.streams.filter((s) => !s.loopback || this.treatLoopbackAsRadio);
  }
  private atFloor(s: MockStream): boolean {
    return s.effective.scale >= this.floorScale(s.camera) && s.effective.fps <= 2;
  }

  /**
   * A simple governor: while a budget is in force the preview share of it is split evenly over the radio streams and each
   * stream is lowered (fps down to 10, then picture size, then fps down to 2, then JPEG quality) until its modelled rate fits.
   */
  private govern() {
    for (const s of this.streams) s.effective = { ...s.requested };
    const budget = this.budget();
    if (budget == null) return;
    const radio = this.radio();
    if (radio.length === 0) return;
    const share = Math.max(0.001, (budget - this.sseMbps() - this.apiMbps()) / radio.length);
    for (const s of radio) {
      const { w, h } = this.camDims(s.camera);
      const floor = this.floorScale(s.camera);
      const e = s.effective;
      for (let guard = 0; guard < 200 && previewMbps(w, h, e) > share; guard++) {
        if (e.fps > 10) e.fps = Math.max(10, Math.floor(e.fps * 0.8));
        else if (e.scale < floor) e.scale += 1;
        else if (e.fps > 2) e.fps = Math.max(2, e.fps - 2);
        else if (e.quality > 40) e.quality = Math.max(40, e.quality - 10);
        else break;
      }
    }
  }

  private networkStatus(): NetworkStatus {
    this.govern();
    const budget = this.budget();
    const wob = Math.sin(this.now / 1300) * 0.03;
    const list = this.streams.map((s) => {
      const { w, h } = this.camDims(s.camera);
      return { camera: s.camera, client: s.client, loopback: s.loopback, requested: { ...s.requested }, effective: { ...s.effective }, mbps: Math.max(0, previewMbps(w, h, s.effective) * (1 + wob)) };
    });
    const radio = list.filter((s) => !s.loopback || this.treatLoopbackAsRadio);
    const preview = radio.reduce((a, s) => a + s.mbps, 0);
    const sse = this.sseMbps() * (1 + wob);
    const api = this.apiMbps() * (1 + wob);
    const reduced = radio.filter((s) => s.effective.fps < s.requested.fps || s.effective.scale > s.requested.scale || s.effective.quality < s.requested.quality);
    const reducedBy = reduced[0];
    const allFloor = budget != null && radio.length > 0 && this.radio().every((s) => this.atFloor(s));
    const why = this.fieldActive() ? `field mode: ${this.fmsAttached === true ? 'FMS attached' : 'forced on'}` : 'home';
    const limited = reduced.length > 0 && budget != null;
    const t = this.now / 1e3;
    return {
      fieldMode: { active: this.fieldActive(), setting: this.settings.network?.fieldMode ?? 'auto', fmsAttached: this.fmsAttached, reason: this.fieldReason() },
      budgetMbps: budget,
      usage: {
        windowS: 2,
        totalMbps: preview + sse + api,
        previewMbps: preview,
        sseMbps: sse,
        apiMbps: api,
        loopbackMbps: 0.01,
        ntMbps: this.ntMbps(),
        totalBytes: { preview: Math.round(t * preview * 125000), sse: Math.round(t * sse * 125000), api: Math.round(t * api * 125000), nt: Math.round(t * this.ntMbps() * 125000), loopback: 4096 },
      },
      limited,
      limitedReason: limited && reducedBy ? `budget ${budget!.toFixed(1)} Mbit/s (${why}): ${reduced.length} ${reduced.length === 1 ? 'preview' : 'previews'} reduced to ${reducedBy.effective.fps} fps / scale ${reducedBy.effective.scale} / quality ${reducedBy.effective.quality}${allFloor ? '; at floor: refusing new streams' : ''}` : null,
      streams: list,
    };
  }

  /**
   * GET stream.mjpg admission: the parameters clamped to the camera's preset and, while a budget is in force and even the floor
   * would no longer fit, 503 `bandwidth`. Returns the registered stream or the error response.
   */
  openStream(camera: string, query: URLSearchParams, client = '192.168.1.50', register = true): { stream: MockStream } | { error: MockResponse } {
    const c = this.cam(camera);
    if (!c) return { error: err(404, 'not_found', 'unknown camera') };
    if (!c.streaming) return { error: err(503, 'unavailable', 'camera is not streaming') };
    if (this.streams.length >= 32) return { error: err(503, 'busy', 'too many concurrent streams (32)') };
    const num = (k: string, d: number) => {
      const v = Number(query.get(k));
      return query.get(k) !== null && Number.isFinite(v) && v > 0 ? v : d;
    };
    const st = c.config.stream;
    const requested: Triple = {
      fps: Math.min(num('fps', st.maxFps), st.maxFps),
      scale: Math.max(num('scale', st.scale), st.scale),
      quality: Math.min(num('quality', st.quality), st.quality),
    };
    const budget = this.budget();
    if (this.networkSupported && budget != null) {
      const w = c.config.mode.width;
      const h = c.config.mode.height;
      const floorT: Triple = { fps: 2, scale: Math.ceil(w / FLOOR_W), quality: 40 };
      const floors = [...this.radio().map((s) => this.camDims(s.camera)), { w, h }].reduce((a, d) => a + previewMbps(d.w, d.h, floorT), 0);
      if (budget - this.sseMbps() - this.apiMbps() < floors) {
        return { error: err(503, 'bandwidth', `bandwidth budget ${budget.toFixed(1)} Mbit/s is used up: the open previews are already at the floor (160x120 @ 2 fps); close a preview or raise the budget`) };
      }
    }
    const stream: MockStream = { id: this.streamSeq++, camera, client, loopback: false, requested, effective: { ...requested } };
    if (register) this.streams.push(stream);
    return { stream };
  }

  closeStream(id: number) {
    this.streams = this.streams.filter((s) => s.id !== id);
  }

  /** The effective values of a registered stream (the HTTP wrapper paces its frames by them). */
  streamNow(id: number): Triple | undefined {
    this.govern();
    return this.streams.find((s) => s.id === id)?.effective;
  }


  /** Test/screenshot knob: false = no candidate answers (robot off or cable out). */
  robotUp = true;

  /** WPILib SetServerTeam candidate list (docs/API.md Settings.teamNumber). */
  private teamHosts(team: number): string[] {
    return [`10.${Math.floor(team / 100)}.${team % 100}.2`, '172.22.11.2', `roboRIO-${team}-FRC.local`, `roboRIO-${team}-FRC.lan`, `roboRIO-${team}-FRC.frc-field.local`, '172.26.0.1', '172.27.0.1', '172.30.0.1', 'robot.local'];
  }

  private ntStatus(): Status['nt'] {
    const st = this.settings;
    const explicit = st.ntServer ? st.ntServer : null;
    const hosts = explicit ? [explicit] : st.teamNumber ? this.teamHosts(st.teamNumber) : [];
    const up = this.robotUp;
    const first = hosts[0] ?? null;
    const errs = ['resolving (no answer yet)', 'connect timed out', 'connection refused', 'could not resolve host', 'resolving (no answer yet)', 'connect timed out', 'connect timed out', 'connect timed out'];
    const candidates: NtCandidate[] = hosts.map((h, i) => {
      const connected = up && i === 0;
      const bare = h.replace(/:\d+$/, '');
      const numeric = /^[\d.]+$/.test(bare);
      return {
        host: bare,
        port: Number(/:(\d+)$/.exec(h)?.[1] ?? 5810),
        address: connected || numeric ? bare : null,
        connected,
        lastError: connected ? null : (errs[(i - 1 + errs.length) % errs.length] ?? 'connect timed out'),
        lastAttemptAgeMs: 800 + i * 40,
      };
    });
    const connectedAddress = up && first ? `${first.replace(/:\d+$/, '')}:${candidates[0]?.port ?? 5810}` : null;
    return {
      connected: up && !!first,
      server: first ?? '',
      teamNumber: st.teamNumber,
      timeSynced: up && !!first,
      syncSource: up && first ? 'udp' : null,
      rttUs: 312,
      offsetUs: 1284019337,
      jitterUs: 38,
      lastSyncAgeMs: 400,
      syncSteps: 0,
      protocol: up && first ? 'v4.1.networktables.first.wpi.edu' : '',
      lastError: up || !first ? null : 'connect timed out',
      connects: up ? 1 : 0,
      malformed: 0,
      udpAlive: up && !!first,
      discovery: explicit ? 'explicit' : st.teamNumber ? 'team' : 'none',
      candidates,
      connectedHost: up && first ? candidates[0]?.host ?? null : null,
      connectedAddress,
      udpTarget: up && first ? connectedAddress?.replace(/:\d+$/, '') ?? null : null,
    };
  }

  private recordingState(): RecordingState {
    const r = this.recording;
    return r.active ? { ...r, durationS: Math.round(this.recMs / 100) / 10, files: r.files.map((f) => ({ ...f, frames: Math.round((this.recMs / 1000) * 59.9), bytes: Math.round((this.recMs / 1000) * 4_000_000) })) } : r;
  }

  /**
   * Search windows around the tags being followed and the rotating scan band, in full-resolution pixels (docs/API.md FrameResult).
   * Full scans have neither; a fallback full scan reports the windows that were tried; the mock moves the band every 400 ms
   * so a screenshot shows it (the real daemon advances it every tracked frame).
   */
  private trackGeometry(c: Cam, mode: TrackingMode, tags: { corners: [number, number][] }[]): Pick<FrameResult, 'trackingRois' | 'trackingBand' | 'trackingNumRois' | 'trackingBandIndex' | 'trackingTracks'> {
    const t = c.config.tracking!;
    const W = c.config.mode.width;
    const H = c.config.mode.height;
    if (!t.enabled || mode === 'full') return { trackingRois: [], trackingBand: null, trackingNumRois: 0, trackingBandIndex: null, trackingTracks: t.enabled ? tags.length : 0 };
    const rois: [number, number, number, number][] = tags.slice(0, t.maxRois).map((tag) => {
      const xs = tag.corners.map((p) => p[0] * (W / SRC_W));
      const ys = tag.corners.map((p) => p[1] * (H / SRC_H));
      const x0 = Math.min(...xs);
      const x1 = Math.max(...xs);
      const y0 = Math.min(...ys);
      const y1 = Math.max(...ys);
      const side = Math.max(x1 - x0, y1 - y0, t.minRoiPx);
      const m = side * (t.roiMargin + 0.25 * t.velocityMargin);
      const x = Math.max(0, Math.round(x0 - m));
      const y = Math.max(0, Math.round(y0 - m));
      return [x, y, Math.min(W, Math.round(x1 + m)) - x, Math.min(H, Math.round(y1 + m)) - y];
    });
    let band: [number, number, number, number] | null = null;
    let bandIndex: number | null = null;
    if (mode === 'tracked' && t.scanBands > 0) {
      bandIndex = Math.floor(this.now / 400) % t.scanBands;
      const bh = Math.ceil(H / t.scanBands);
      const y = Math.max(0, bandIndex * bh - Math.round(t.bandOverlapPx / 2));
      band = [0, y, W, Math.min(H - y, bh + t.bandOverlapPx)];
    }
    return { trackingRois: rois, trackingBand: band, trackingNumRois: rois.length, trackingBandIndex: bandIndex, trackingTracks: tags.length };
  }

  frameFor(c: Cam, loopIndex: number): FrameResult {
    const tags = sceneTags(loopIndex, c.tagOffset);
    const calibrated = !!this.currentCal(c);
    const session = c.session;
    return {
      camera: c.id,
      frameSeq: this.frameSeq++,
      captureTimeUs: Math.round(this.now * 1000),
      width: c.config.mode.width,
      height: c.config.mode.height,
      tags: tags.map((t) => ({
        id: t.id,
        hamming: 0,
        decisionMargin: 82,
        corners: t.corners.map((p) => [p[0] * (c.config.mode.width / SRC_W), p[1] * (c.config.mode.height / SRC_H)] as [number, number]),
        center: [t.corners.reduce((a, p) => a + p[0], 0) / 4, t.corners.reduce((a, p) => a + p[1], 0) / 4],
        distanceM: calibrated ? t.distanceM : null,
        ambiguity: calibrated ? 0.05 : null,
        cameraToTag: null,
        usedInPose: calibrated,
        inLayout: true,
      })),
      robotPose: calibrated && tags.length > 0 && !session ? { x: 5.214 + Math.sin(this.now / 3000) * 0.4, y: 3.087 + Math.cos(this.now / 4000) * 0.3, z: 0, rollDeg: 0, pitchDeg: 0, yawDeg: -24.3 + Math.sin(this.now / 2500) * 6, reprojErrorPx: 0.21, tagsUsed: tags.length, multiTag: tags.length > 1, stdDevs: [0.012, 0.018, 0.009], covarianceValid: true } : null,
      timingsUs: { decode: 2900, detect: this.trackingSupported && this.trackNow(c, tags.length).mode === 'tracked' ? 800 : 2400, pose: 150, total: 5500 },
      timeSynced: true,
      ...(this.trackingSupported && c.config.tracking ? (() => {
        const n = this.trackNow(c, tags.length);
        return { trackingMode: n.mode, pixelFraction: n.mode === 'tracked' ? n.pixels : n.mode === 'full' ? 1 : 1.15, ...this.trackGeometry(c, n.mode, tags) };
      })() : {}),
    };
  }

  // ---------- time ----------

  /** Advance the simulation to `nowMs` and return the events to broadcast. */
  tick(nowMs: number): ServerEvent[] {
    const dt = Math.max(0, nowMs - this.now);
    this.now = nowMs;
    const out: ServerEvent[] = this.events.splice(0);
    if (this.recording.active) this.recMs += dt;
    this.tickExport(dt);
    for (const c of this.cams) {
      if (c.session) this.tickSession(c, dt, out);
    }
    if (nowMs - this.lastStatus >= 250) {
      this.lastStatus = nowMs;
      out.push({ event: 'status', data: this.statusJson() });
    }
    if (nowMs - this.lastFrame >= 33) {
      this.lastFrame = nowMs;
      for (const c of this.cams) {
        if (!c.streaming || !c.config.enabled) continue;
        out.push({ event: 'frame', data: this.frameFor(c, (Math.floor(nowMs / 66) + c.phase) % LOOP_FRAMES) });
      }
    }
    // `objects`: latest result per camera with a running detector, at most Settings.network.sseFrameHz a second
    if (this.objectsSupported && nowMs - this.lastObjects >= 1000 / Math.min(30, Math.max(1, this.settings.network?.sseFrameHz ?? 10))) {
      this.lastObjects = nowMs;
      for (const c of this.odRunning()) {
        if (nowMs - (c.odLoadedAt ?? -1e9) < 800) continue; // still loading the model
        out.push({ event: 'objects', data: this.objectsFor(c, (Math.floor(nowMs / 66) + c.phase) % LOOP_FRAMES) });
      }
    }
    return out;
  }

  private tickSession(c: Cam, dt: number, out: ServerEvent[]) {
    const s = c.session!;
    if (s.state === 'solving' && c.solveAt !== null && this.now >= c.solveAt) {
      c.solveAt = null;
      const used = s.captures.filter((x) => !x.rejected);
      s.state = 'solved';
      s.result = {
        camera: c.id,
        width: s.mode.width,
        height: s.mode.height,
        createdAt: new Date().toISOString(),
        cameraMatrix: [1212.6, 0, s.mode.width / 2 + 2.2, 0, 1210.1, s.mode.height / 2 - 1.7, 0, 0, 1],
        distCoeffs: [-0.281, 0.092, 0.0001, -0.0002, -0.012],
        rmsErrorPx: 0.27,
        perViewErrorsPx: used.map((u, i) => u.reprojErrorPx ?? 0.2 + (i % 5) * 0.03),
        numViews: used.length,
        fovDeg: { horizontal: 66.0, vertical: 51.9, diagonal: 78.1 },
        board: s.board,
        source: 'orion',
      };
      out.push({ event: 'calibration', data: structuredClone(s) });
      return;
    }
    if (s.state !== 'collecting') return;
    const i = (Math.floor(this.now / 66) + c.phase) % LOOP_FRAMES;
    const found = i % 120 < 100;
    const steady = found && i % 20 > 6;
    s.live = { boardFound: found, corners: found ? boardCorners(i) : [], steady, novelty: steady ? 0.6 : 0.1 };
    if (s.autoCapture && steady && this.now - this.lastAutoCapture >= 1800 && s.captures.length < 25) {
      this.lastAutoCapture = this.now;
      this.addCapture(s, i);
    }
    this.lastSessionEvent += dt;
    if (this.lastSessionEvent >= 100) {
      this.lastSessionEvent = 0;
      out.push({ event: 'calibration', data: structuredClone(s) });
    }
  }
  private lastAutoCapture = 0;
  private lastSessionEvent = 0;

  private addCapture(s: CalibrationSession, i: number) {
    const id = (s.captures.at(-1)?.id ?? 0) + 1;
    const blurred = id === 4;
    s.captures.push({ id, corners: 70, reprojErrorPx: blurred ? 1.94 : 0.15 + ((id * 7) % 13) / 100, rejected: blurred });
    const cells = s.coverage.cells;
    const t = (i / LOOP_FRAMES) * 2 * Math.PI;
    for (let k = 0; k < 14; k++) {
      const cx = Math.min(s.coverage.cols - 1, Math.max(0, Math.floor(((0.5 + 0.3 * Math.sin(t + k + id)) * s.coverage.cols))));
      const cy = Math.min(s.coverage.rows - 1, Math.max(0, Math.floor(((0.5 + 0.3 * Math.cos(t * 2 + k * 2 + id * 3)) * s.coverage.rows))));
      const idx = cy * s.coverage.cols + cx;
      cells[idx] = Math.min(1, (cells[idx] ?? 0) + 0.25);
    }
  }

  // ---------- HTTP ----------

  handle(req: MockRequest): MockResponse {
    this.calls.push({ method: req.method, path: req.path, body: req.body, query: req.query.toString() });
    if (this.down) return err(503, 'down', 'the daemon is restarting');
    const fi = this.faults.findIndex((f) => req.path.includes(f.match) && (!f.method || f.method === req.method));
    if (fi >= 0) {
      const f = this.faults[fi]!;
      if (f.once) this.faults.splice(fi, 1);
      return f.res;
    }
    const m = req.method;
    const p = req.path.replace(/^\/api\/v1/, '');
    const q = req.query;
    const body = (req.body ?? {}) as Record<string, unknown>;
    let r: RegExpMatchArray | null;

    if (m === 'GET' && p === '/status') return ok(this.statusJson());
    if (m === 'GET' && p === '/settings') return ok(this.settingsJson());
    if (m === 'PUT' && p === '/settings') return this.putSettings(body);
    if (m === 'GET' && p === '/logs') return ok({ lines: this.logs.slice(-Number(q.get('limit') ?? 500)) });
    if (m === 'POST' && p === '/system/restart') {
      this.restarts++;
      this.downUntil = this.now + 3000;
      return ok({ restarting: true }, 202);
    }
    if (m === 'POST' && p === '/system/reboot') {
      if (!this.root) return err(403, 'forbidden', 'reboot not permitted: oriond is not running as root');
      this.downUntil = this.now + 8000;
      return ok({ rebooting: true }, 202);
    }
    if (p === '/system/update') {
      if (m === 'GET') return ok(this.updateJson());
      if (m === 'DELETE') {
        if (this.update.state !== 'installing') this.update = { ...this.update, state: 'idle', from: null, to: null, message: '', finishedAt: null };
        return ok(this.updateJson());
      }
      if (m === 'POST') {
        const raw = req.rawBody ?? new Uint8Array();
        if (raw[0] !== 0x1f || raw[1] !== 0x8b) return err(400, 'invalid', 'not a release archive (expected orion-vision-<version>-linux-arm64.tar.gz)');
        this.update = { ...this.update, state: 'installing', from: this.version, to: 'v1.0.0', message: '', finishedAt: null };
        this.updateDoneAt = this.now + 3000;
        this.downUntil = this.updateDoneAt;
        return ok(this.updateJson(), 202);
      }
    }
    if (p === '/system/address') {
      if (m === 'GET') return ok(this.address);
      if (m === 'PUT') {
        const team = this.settings.teamNumber;
        if (body.mode === 'dhcp') {
          this.address = { ...this.address, mode: 'dhcp', team: null, host: null };
          return ok({ address: null }, 202);
        }
        if (body.mode !== 'static') return err(400, 'invalid', 'mode must be dhcp or static');
        if (team == null) return err(400, 'invalid', 'set the team number first');
        const host = Number(body.host ?? 11);
        if (host < 6 || host > 19) return err(400, 'invalid', 'orion-set-ip: --host must be 6..19');
        this.address = { ...this.address, mode: 'static', team, host };
        return ok({ address: `10.${Math.floor(team / 100)}.${team % 100}.${host}` }, 202);
      }
    }
    if (m === 'GET' && p === '/system/logs.zip') return { status: 200, raw: { type: 'application/zip', data: new Uint8Array([0x50, 0x4b, 5, 6, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0]), filename: 'orion-logs.zip' } };
    if ((r = p.match(/^\/cameras\/([^/]+)\/focus$/)) && m === 'GET') {
      const c = this.cam(decodeURIComponent(r[1]!));
      if (!c || !c.config.enabled) return err(404, 'not_found', 'unknown or unconfigured camera');
      return ok({ seq: ++this.focusSeq, sharpness: 24 + 6 * Math.sin(this.focusSeq / 8) });
    }
    if (m === 'GET' && p === '/system/export') return { status: 200, raw: { type: 'application/zip', data: new Uint8Array([0x50, 0x4b, 5, 6, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0]), filename: 'orion-config.zip' } };
    if (m === 'POST' && p === '/system/import') return req.rawBody && req.rawBody.length > 0 ? ok({ imported: true, calibrations: 2, fields: 0 }) : err(400, 'bad_zip', 'not a valid zip: empty body');

    if (m === 'GET' && p === '/cameras') return ok(this.cams.map((c) => this.cameraJson(c)));
    if ((r = p.match(/^\/cameras\/([^/]+)$/))) {
      const c = this.cam(decodeURIComponent(r[1]!));
      if (m === 'GET') return c ? ok(this.cameraJson(c)) : err(404, 'not_found', 'unknown camera');
      if (m === 'DELETE') {
        if (!c) return err(404, 'not_found', 'unknown camera');
        c.config.enabled = false;
        c.configured = false;
        c.streaming = false;
        return { status: 204 };
      }
    }
    if ((r = p.match(/^\/cameras\/([^/]+)\/config$/)) && m === 'PUT') return this.putConfig(decodeURIComponent(r[1]!), body);
    if ((r = p.match(/^\/cameras\/([^/]+)\/controls$/)) && m === 'PUT') {
      const c = this.cam(decodeURIComponent(r[1]!));
      if (!c || !c.config.enabled) return err(404, 'not_found', 'unknown or unconfigured camera');
      for (const [k, v] of Object.entries(body)) {
        const ctl = c.controls.find((x) => x.id === k);
        if (!ctl) return err(400, 'invalid', `unknown control ${k}`);
        if (typeof v !== 'number') return err(400, 'invalid', `control ${k} must be a number`);
        if (v < ctl.min || v > ctl.max) return err(400, 'out_of_range', `control ${k} must be in [${ctl.min}, ${ctl.max}]`);
        ctl.value = v;
        c.config.controls[k] = v;
        if (k === 'auto_exposure') for (const x of c.controls) if (x.id === 'exposure_time_absolute') x.inactive = v !== 0;
      }
      return ok(c.controls);
    }
    if ((r = p.match(/^\/cameras\/([^/]+)\/(stream\.mjpg|snapshot\.jpg)$/))) {
      // The mock HTTP server serves the frames; this answers the same admission question for in-process callers (tests, probes).
      if (r[2] === 'stream.mjpg' && m === 'GET') {
        const o = this.openStream(decodeURIComponent(r[1]!), q, '192.168.1.50', false);
        return 'error' in o ? o.error : { status: 200, raw: { type: 'multipart/x-mixed-replace; boundary=orionframe', data: '' } };
      }
      return err(501, 'mock', 'binary routes are served by the mock HTTP server');
    }
    if (p === '/debug/fault' && (m === 'GET' || m === 'POST')) {
      // Demo / test hook, like the real daemon's: network.fmsAttached overrides what the robot published on /orion/robot/fms_attached.
      const net = body.network as { fmsAttached?: boolean | null; treatLoopbackAsRadio?: boolean } | undefined;
      if (m === 'POST' && net) {
        if ('fmsAttached' in net) {
          if (net.fmsAttached !== null && typeof net.fmsAttached !== 'boolean') return err(400, 'invalid', 'network.fmsAttached: must be true, false or null');
          this.fmsAttached = net.fmsAttached ?? null;
        }
        if (typeof net.treatLoopbackAsRadio === 'boolean') this.treatLoopbackAsRadio = net.treatLoopbackAsRadio;
      }
      return ok({ network: { fmsAttached: this.fmsAttached, treatLoopbackAsRadio: this.treatLoopbackAsRadio } });
    }

    if ((r = p.match(/^\/cameras\/([^/]+)\/calibration\/session(?:\/(capture|solve|accept|captures\/(\d+)))?$/))) return this.calibrationRoute(decodeURIComponent(r[1]!), m, r[2], r[3], body);
    if ((r = p.match(/^\/cameras\/([^/]+)\/calibrations(?:\/(\d+)x(\d+))?$/))) {
      const c = this.cam(decodeURIComponent(r[1]!));
      if (!c) return err(404, 'not_found', 'unknown camera');
      if (m === 'GET') return ok(c.calibrations);
      if (m === 'PUT') {
        const cal = body as unknown as Calibration;
        if (typeof cal.width !== 'number' || typeof cal.height !== 'number' || !Array.isArray(cal.cameraMatrix)) return err(400, 'invalid', 'not a calibration file');
        const full: Calibration = { ...cal, camera: c.id, source: 'import', createdAt: cal.createdAt ?? new Date().toISOString() };
        c.calibrations = [...c.calibrations.filter((x) => !(x.width === full.width && x.height === full.height)), full];
        return ok(full);
      }
      if (m === 'DELETE') {
        const before = c.calibrations.length;
        c.calibrations = c.calibrations.filter((x) => !(x.width === Number(r![2]) && x.height === Number(r![3])));
        return c.calibrations.length < before ? { status: 204 } : err(404, 'not_found', 'no calibration for that resolution');
      }
    }
    if (m === 'GET' && p === '/calibration/board.svg') {
      const type = q.get('type') ?? 'charuco';
      const cols = Number(q.get('squaresX') ?? q.get('innerCornersX') ?? 8) + (type === 'chessboard' ? 1 : 0);
      const rows = Number(q.get('squaresY') ?? q.get('innerCornersY') ?? 11) + (type === 'chessboard' ? 1 : 0);
      if (!(cols >= 2 && rows >= 2 && cols < 60 && rows < 60)) return err(400, 'invalid', 'bad board size');
      let cells = '';
      for (let y = 0; y < rows; y++) for (let x = 0; x < cols; x++) if ((x + y) % 2 === 0) cells += `<rect x="${x * 10}" y="${y * 10}" width="10" height="10" fill="#000"/>`;
      return { status: 200, raw: { type: 'image/svg+xml', data: `<svg xmlns="http://www.w3.org/2000/svg" viewBox="0 0 ${cols * 10} ${rows * 10}"><rect width="100%" height="100%" fill="#fff"/>${cells}</svg>` } };
    }

    if (m === 'GET' && p === '/fields') return ok(this.fields.map((f) => (q.get('full') === '1' ? f : { ...f, tags: [] })));
    if ((r = p.match(/^\/fields\/([^/]+)$/))) {
      const name = decodeURIComponent(r[1]!);
      const f = this.fields.find((x) => x.name === name);
      if (m === 'GET') return f ? ok(f) : err(404, 'not_found', 'unknown field layout');
      if (m === 'PUT') {
        if (f?.builtin) return err(403, 'forbidden', 'cannot overwrite a builtin layout');
        type Tags = { ID: number; pose: { translation: { x: number; y: number; z: number } } }[];
        type Size = { length: number; width: number };
        const j = body as { tags?: Tags; field?: Size; 'field-tags'?: Tags; 'field-dimensions'?: Size };
        const centered = !!j['field-dimensions'];
        const b = centered ? { tags: j['field-tags'], field: j['field-dimensions'] } : j;
        if (!Array.isArray(b.tags) || !b.field) return err(400, 'invalid', 'not an AprilTagFieldLayout: missing tags or field');
        const layout: FieldStore = { name, builtin: false, fieldLengthM: b.field.length, fieldWidthM: b.field.width, origin: centered ? 'center' : 'blue-corner', tags: b.tags.map((t) => ({ id: t.ID, pose: { x: t.pose.translation.x, y: t.pose.translation.y, z: t.pose.translation.z, rollDeg: 0, pitchDeg: 0, yawDeg: 0 } })) };
        this.fields = [...this.fields.filter((x) => x.name !== name), layout];
        return ok(layout);
      }
      if (m === 'DELETE') {
        if (!f) return err(404, 'not_found', 'unknown field layout');
        if (f.builtin) return err(403, 'forbidden', 'builtin layouts cannot be deleted');
        if (this.settings.fieldLayout === name) return err(409, 'in_use', 'layout is the active field layout');
        this.fields = this.fields.filter((x) => x.name !== name);
        return { status: 204 };
      }
    }

    if (p === '/models' || p.startsWith('/models/')) {
      if (!this.objectsSupported) return err(404, 'not_found', 'no such API endpoint');
      return this.modelsRoute(m, p, q, body, req.rawBody);
    }

    if (m === 'GET' && p === '/recording') return ok(this.recordingState());
    if (m === 'POST' && p === '/recording/start') {
      if (this.recording.active) return err(409, 'already_recording', 'a recording is already running');
      const label = body.label;
      if (label !== undefined && (typeof label !== 'string' || label.length > 64)) return err(400, 'invalid', 'label must be a string of at most 64 characters');
      const ids = Array.isArray(body.cameras) && body.cameras.length ? (body.cameras as string[]) : this.cams.filter((c) => c.config.enabled && c.streaming).map((c) => c.id);
      for (const id of ids) if (!this.cam(id)) return err(404, 'cannot_record', `unknown camera ${id}`);
      if (ids.length === 0) return err(409, 'cannot_record', 'no camera is streaming');
      this.recMs = 0;
      this.recording = { active: true, label: (label as string | undefined) || null, startedAtUs: Math.round(this.now * 1000), durationS: 0, trigger: 'manual', id: `rec-${this.recordings.length + 1}`, files: ids.map((c) => ({ camera: c, file: `${c}.mkv`, frames: 0, droppedFrames: 0, bytes: 0 })) };
      this.log('info', `recording started (${ids.join(', ')})`);
      const st = this.recordingState();
      this.events.push({ event: 'recording', data: st });
      return ok(st);
    }
    if (m === 'POST' && p === '/recording/stop') {
      if (this.recording.active) {
        const st = this.recordingState();
        this.recordings.unshift({
          id: `20261203-${String(this.recordings.length).padStart(6, '0')}`,
          label: st.label ?? '',
          match: null,
          startedAt: new Date().toISOString(),
          durationS: st.durationS,
          sizeBytes: Math.round(st.durationS * 4_000_000 * st.files.length),
          timeSynced: true,
          files: st.files.map((f) => ({ camera: f.camera, video: `${f.camera}.mkv`, index: `${f.camera}.frames.csv`, meta: `${f.camera}.json`, frames: f.frames, width: 1600, height: 1200, complete: true, startMonoUs: 4_300_000_000, startServerUs: 98_000_000, startSynced: true, videoStartServerUs: 98_016_700 })),
        });
        this.recording = { active: false, label: null, startedAtUs: null, durationS: st.durationS, trigger: null, files: [] };
        this.log('info', `recording stopped after ${st.durationS.toFixed(1)} s`);
        this.events.push({ event: 'recording', data: this.recording });
      }
      return ok(this.recording);
    }
    if (m === 'GET' && p === '/recordings') return ok(this.recordings);
    if (m === 'GET' && p === '/export') return ok(this.exportJson());
    if (m === 'POST' && p === '/export/cancel') {
      if (this.exportJob.state === 'running' || this.exportJob.state === 'paused') {
        this.exportQueue = [];
        this.exportJob = { ...this.exportJob, state: 'canceled' };
      }
      return ok(this.exportJson());
    }
    if ((r = p.match(/^\/recordings\/([^/]+)\/export$/)) && m === 'POST') {
      const rec = this.recordings.find((x) => x.id === decodeURIComponent(r![1]!));
      if (!rec) return err(404, 'not_found', 'unknown recording');
      if (!this.exportAvailable) return err(503, 'unavailable', this.exportJson().unavailableReason ?? '');
      if (this.exportJob.state === 'running' || this.exportJob.state === 'paused') return err(409, 'busy', 'an export is already running');
      const camera = (body as { camera?: string } | undefined)?.camera;
      const files = rec.files.filter((f) => (camera ? f.camera === camera : !f.mp4));
      if (!files.length) return err(404, 'not_found', 'nothing to export');
      this.exportQueue = files.map((file) => ({ rec, file }));
      const first = files[0]!;
      this.exportJob = { ...this.exportJob, state: 'running', recording: rec.id, video: first.video, outputs: [], index: 0, count: files.length, frame: 0, frames: first.frames, encoder: 'libx264', error: null };
      return ok(this.exportJson());
    }
    if ((r = p.match(/^\/recordings\/([^/]+)$/))) {
      const rec = this.recordings.find((x) => x.id === decodeURIComponent(r![1]!));
      if (m === 'GET') return rec ? ok(rec) : err(404, 'not_found', 'unknown recording');
      if (m === 'DELETE') {
        if (!rec) return err(404, 'not_found', 'unknown recording');
        this.recordings = this.recordings.filter((x) => x !== rec);
        return { status: 204 };
      }
    }
    if ((r = p.match(/^\/recordings\/([^/]+)\/files\/([^/]+)$/)) && m === 'GET') {
      const rec = this.recordings.find((x) => x.id === decodeURIComponent(r![1]!));
      const file = decodeURIComponent(r[2]!);
      const f = rec?.files.find((x) => x.meta === file || x.video === file || x.index === file || (!!x.mp4 && x.mp4 === file));
      if (!rec || !f) return err(404, 'not_found', 'no such file');
      if (file === f.meta) {
        const meta: RecordingMeta = { camera: f.camera, frames: f.frames, droppedFrames: 0, startServerUs: 31_184_000 + rec.files.indexOf(f) * 1200, startSynced: rec.timeSynced, trigger: 'auto', complete: true };
        return ok(meta);
      }
      return { status: 200, raw: { type: file.endsWith('.mkv') ? 'video/x-matroska' : file.endsWith('.mp4') ? 'video/mp4' : 'text/csv', data: 'mock' } };
    }
    if ((r = p.match(/^\/recordings\/([^/]+)\/download$/)) && m === 'GET') return { status: 200, raw: { type: 'application/zip', data: new Uint8Array([0x50, 0x4b, 5, 6, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0, 0]), filename: `${r[1]}.zip` } };

    return err(404, 'not_found', 'no such API endpoint');
  }

  private modelsRoute(m: string, p: string, q: URLSearchParams, body: Record<string, unknown>, raw: Uint8Array | undefined): MockResponse {
    if (p === '/models' && m === 'GET') return ok(this.models.map((x) => this.modelJson(x)));
    if (p === '/models' && m === 'POST') {
      const filename = q.get('filename');
      if (!filename || !/\.rknn$/i.test(filename)) return err(400, 'invalid', 'filename: required, and must end in .rknn');
      if (!raw || raw.length < 4 || String.fromCharCode(...raw.slice(0, 4)) !== 'RKNN') return err(400, 'invalid', 'the file is not an RKNN model (no RKNN header)');
      if (raw.length > MAX_MODEL_BYTES) return err(400, 'invalid', 'the model is larger than 64 MB');
      const parsed = parseModelFileName(filename);
      const version = q.get('version') ?? parsed.version;
      if (!version) return err(400, 'invalid', 'version: cannot be told from the file name; pass version=yolov5, yolov8 or yolo11');
      if (!MODEL_VERSIONS.includes(version as ModelVersion)) return err(400, 'invalid', 'version: must be yolov5, yolov8 or yolo11');
      const num = (k: 'width' | 'height') => {
        const v = q.get(k);
        return v === null ? parsed[k] : Number(v);
      };
      const width = num('width');
      const height = num('height');
      if (![width, height].every((v) => Number.isInteger(v) && v >= 0 && v <= 4096)) return err(400, 'invalid', 'width / height: must be whole numbers from 0 to 4096');
      const labels = q.get('labels') !== null ? q.get('labels')!.split(',').map((l) => l.trim()).filter(Boolean) : (parsed.labels ?? []);
      const id = modelIdFor(filename);
      const old = this.models.find((x) => x.id === id);
      if (old && q.get('replace') !== '1') return err(409, 'conflict', `a model with the id "${id}" already exists (replace=1 overwrites it)`);
      const model: MockModel = { id, name: q.get('name')?.trim() || id, family: 'rknn', version: version as ModelVersion, width, height, labels, classes: labels.map(() => ({ widthM: null, heightM: null, centerHeightM: null })), sizeBytes: raw.length };
      this.models = old ? this.models.map((x) => (x === old ? model : x)) : [...this.models, model];
      for (const c of this.cams) if (c.config.objectDetection?.model === id) c.odLoadedAt = this.now;
      this.log('info', `model ${id} ${old ? 'replaced' : 'uploaded'} (${version}, ${labels.length} labels)`);
      return ok(this.modelJson(model), 201);
    }
    const r = p.match(/^\/models\/([^/]+)(\/file)?$/);
    if (!r) return err(404, 'not_found', 'no such API endpoint');
    const model = this.models.find((x) => x.id === decodeURIComponent(r[1]!));
    if (!model) return err(404, 'not_found', 'unknown model');
    if (r[2]) return m === 'GET' ? { status: 200, raw: { type: 'application/octet-stream', data: new Uint8Array([0x52, 0x4b, 0x4e, 0x4e, 0, 0, 0, 0]), filename: `${model.id}.rknn` } } : err(405, 'method_not_allowed', 'GET only');
    if (m === 'PUT') {
      for (const k of Object.keys(body)) if (!['name', 'version', 'labels', 'classes'].includes(k)) return err(400, 'invalid', `${k}: unknown field`);
      const next = structuredClone(model);
      if ('name' in body) {
        if (typeof body.name !== 'string' || body.name.trim() === '' || body.name.length > 64) return err(400, 'invalid', 'name: must be 1 to 64 characters');
        next.name = body.name;
      }
      if ('version' in body) {
        if (!MODEL_VERSIONS.includes(body.version as ModelVersion)) return err(400, 'invalid', 'version: must be yolov5, yolov8 or yolo11');
        next.version = body.version as ModelVersion;
      }
      if ('labels' in body) {
        if (!Array.isArray(body.labels) || !body.labels.every((l) => typeof l === 'string' && l !== '')) return err(400, 'invalid', 'labels: must be a list of non-empty strings');
        next.labels = body.labels as string[];
      }
      if ('classes' in body) {
        if (!Array.isArray(body.classes)) return err(400, 'invalid', 'classes: must be a list');
        const list = body.classes as Record<string, unknown>[];
        for (let i = 0; i < list.length; i++) {
          for (const k of ['widthM', 'heightM', 'centerHeightM']) {
            const v = list[i]?.[k] ?? null;
            if (v !== null && (typeof v !== 'number' || !Number.isFinite(v) || v < 0 || v > 10)) return err(400, 'invalid', `classes[${i}].${k}: must be null or a number in [0, 10]`);
          }
        }
        next.classes = list.map((c) => ({ widthM: (c.widthM as number | null) ?? null, heightM: (c.heightM as number | null) ?? null, centerHeightM: (c.centerHeightM as number | null) ?? null }));
      }
      // one class entry per label, whatever was sent
      next.classes = next.labels.map((_, i) => next.classes[i] ?? { widthM: null, heightM: null, centerHeightM: null });
      this.models = this.models.map((x) => (x === model ? next : x));
      for (const c of this.cams) if (c.config.objectDetection?.model === next.id) c.odLoadedAt = this.now; // cameras using the model reload it
      this.log('info', `model ${next.id} updated`);
      return ok(this.modelJson(next));
    }
    if (m === 'DELETE') {
      const users = this.cams.filter((c) => c.config.objectDetection?.model === model.id);
      if (users.length) return err(409, 'in_use', `model is selected on camera ${users.map((c) => c.config.nickname).join(', ')}`);
      this.models = this.models.filter((x) => x !== model);
      this.log('info', `model ${model.id} deleted`);
      return { status: 204 };
    }
    return err(404, 'not_found', 'no such API endpoint');
  }

  private exportJson(): ExportState {
    return { ...this.exportJob, available: this.exportAvailable, unavailableReason: this.exportAvailable ? null : 'ffmpeg is not installed on the coprocessor (sudo apt install ffmpeg)' };
  }

  /** Converts 600 frames a second; held while a recording runs, like the real one. */
  private tickExport(dt: number) {
    const j = this.exportJob;
    if (j.state !== 'running' && j.state !== 'paused') return;
    if (this.recording.active) {
      this.exportJob = { ...j, state: 'paused' };
      return;
    }
    const cur = this.exportQueue[0];
    if (!cur) return;
    const frame = Math.min(j.frames, j.frame + Math.round(dt * 0.6));
    if (frame < j.frames) {
      this.exportJob = { ...j, state: 'running', frame };
      return;
    }
    cur.file.mp4 = cur.file.video.replace(/\.mkv$/, '') + '.mp4';
    this.exportQueue.shift();
    const outputs = [...j.outputs, cur.file.mp4];
    const next = this.exportQueue[0];
    this.exportJob = next
      ? { ...j, state: 'running', outputs, index: j.index + 1, video: next.file.video, frame: 0, frames: next.file.frames }
      : { ...j, state: 'done', outputs, frame: j.frames };
  }

  private settingsJson(): Settings {
    if (this.networkSupported) return this.settings;
    const { network: _network, ...rest } = this.settings;
    void _network;
    return rest;
  }

  private putSettings(patch: Record<string, unknown>): MockResponse {
    const next: Settings = { ...this.settings, recording: { ...this.settings.recording } };
    if ('teamNumber' in patch) {
      const t = patch.teamNumber;
      if (t !== null && (typeof t !== 'number' || !Number.isInteger(t) || t < 1 || t > 25599)) return err(400, 'invalid', 'teamNumber: must be in [1, 25599]');
      next.teamNumber = t as number | null;
    }
    if ('ntServer' in patch) {
      const s = patch.ntServer;
      if (s !== null && typeof s !== 'string') return err(400, 'invalid', 'ntServer: must be a string or null');
      const v = (s ?? '').trim();
      if (v === '') next.ntServer = null;
      else {
        if (!/^[A-Za-z0-9.:_[\]-]+$/.test(v)) return err(400, 'invalid', `ntServer: invalid character in "${v}"`);
        const m = /^(\[[0-9A-Fa-f:.]+\]|[^:[\]]+)(?::(\d+))?$/.exec(v);
        if (!m) return err(400, 'invalid', `ntServer: cannot parse "${v}" (use host, a.b.c.d or [v6], each with an optional :port)`);
        const port = m[2] === undefined ? 5810 : Number(m[2]);
        if (port < 1 || port > 65535) return err(400, 'invalid', `ntServer: port ${port} is out of range [1, 65535]`);
        let host = m[1]!;
        if (/^[\d.]+$/.test(host)) {
          const oct = host.split('.');
          if (oct.length !== 4 || oct.some((o) => o === '' || Number(o) > 255)) return err(400, 'invalid', `ntServer: "${host}" is not a valid IPv4 address (each part must be 0 to 255)`);
          host = oct.map((o) => String(Number(o))).join('.');
        }
        next.ntServer = port === 5810 ? host : `${host}:${port}`;
      }
    }
    if ('hostname' in patch) {
      const h = patch.hostname;
      if (typeof h !== 'string' || !/^[A-Za-z0-9-]{1,63}$/.test(h)) return err(400, 'invalid', 'hostname: must match [a-zA-Z0-9-]+');
      next.hostname = h;
    }
    if ('fieldLayout' in patch) {
      if (typeof patch.fieldLayout !== 'string' || !this.fields.some((f) => f.name === patch.fieldLayout)) return err(400, 'invalid', `unknown field layout ${String(patch.fieldLayout)}`);
      next.fieldLayout = patch.fieldLayout;
    }
    if ('network' in patch && this.networkSupported) {
      const np = patch.network;
      if (!np || typeof np !== 'object' || Array.isArray(np)) return err(400, 'invalid', 'network: must be an object');
      const raw = np as Record<string, unknown>;
      const merged: NetworkSettings = { ...(this.settings.network as NetworkSettings) };
      for (const [k, v] of Object.entries(raw)) {
        if (k === 'fieldMode') {
          if (v !== 'auto' && v !== 'on' && v !== 'off') return err(400, 'invalid', 'network.fieldMode: must be "auto", "on" or "off"');
          merged.fieldMode = v;
        } else if (NETWORK_RANGES[k]) {
          const [lo, hi, int] = NETWORK_RANGES[k]!;
          const nullable = k === 'homeBudgetMbps' || k === 'ntConvenienceHz';
          if (v === null && nullable) {
            (merged as Record<string, unknown>)[k] = null;
            continue;
          }
          if (typeof v !== 'number' || !Number.isFinite(v) || v < lo || v > hi || (int && !Number.isInteger(v))) {
            return err(400, 'invalid', `network.${k}: must be ${nullable ? 'null or ' : ''}${int ? 'an integer ' : 'a number '}in [${lo}, ${hi}]`);
          }
          (merged as Record<string, unknown>)[k] = v;
        } else {
          return err(400, 'invalid', `network.${k}: unknown field`);
        }
      }
      next.network = merged;
    }
    if (patch.recording && typeof patch.recording === 'object') {
      const r = patch.recording as Record<string, unknown>;
      if ('maxDiskUseMb' in r && (typeof r.maxDiskUseMb !== 'number' || r.maxDiskUseMb < 10)) return err(400, 'invalid', 'recording.maxDiskUseMb: must be in [10, 1e8]');
      Object.assign(next.recording, r);
    }
    this.settings = next;
    this.log('info', 'settings saved');
    return ok(this.settingsJson());
  }

  private putConfig(id: string, patch: Record<string, unknown>): MockResponse {
    const c = this.cam(id);
    if (!c) return err(404, 'not_found', 'unknown camera');
    const merged = structuredClone(c.config) as unknown as Record<string, unknown>;
    const merge = (t: Record<string, unknown>, p: Record<string, unknown>) => {
      for (const [k, v] of Object.entries(p)) {
        if (v && typeof v === 'object' && !Array.isArray(v) && t[k] && typeof t[k] === 'object') merge(t[k] as Record<string, unknown>, v as Record<string, unknown>);
        else t[k] = v;
      }
    };
    merge(merged, patch);
    const next = merged as unknown as CameraConfig;
    if (!/^[A-Za-z0-9_-]{1,32}$/.test(next.nickname)) return err(400, 'invalid', 'nickname: must match [a-zA-Z0-9_-]{1,32}');
    for (const o of this.cams) if (o !== c && o.config.enabled && o.config.nickname === next.nickname) return err(409, 'conflict', `nickname '${next.nickname}' is already used by camera ${o.id}`);
    if (next.detector.quadDecimate < 1 || next.detector.quadDecimate > 8) return err(400, 'invalid', 'detector.quadDecimate: must be in [1, 8]');
    if (next.pose.tagSizeM < 0.01 || next.pose.tagSizeM > 2) return err(400, 'invalid', 'pose.tagSizeM: must be in [0.01, 2]');
    if ('tracking' in patch) {
      const tp = patch.tracking;
      if (!tp || typeof tp !== 'object' || Array.isArray(tp)) return err(400, 'invalid', 'tracking: must be an object');
      const raw = tp as Record<string, unknown>;
      for (const k of Object.keys(raw)) {
        if (k === 'enabled') {
          if (typeof raw[k] !== 'boolean') return err(400, 'invalid', 'tracking.enabled: must be a boolean');
        } else if (k === 'strictRerun' || k === 'mapGuided' || k === 'mapTrusted') {
          if (typeof raw[k] !== 'boolean') return err(400, 'invalid', `tracking.${k}: must be a boolean`);
        } else if (TRACKING_RANGES[k]) {
          const [lo, hi, int] = TRACKING_RANGES[k]!;
          const v = raw[k];
          if (typeof v !== 'number' || !Number.isFinite(v) || v < lo || v > hi || (int && !Number.isInteger(v))) return err(400, 'invalid', `tracking.${k}: must be ${int ? 'an integer ' : ''}in [${lo}, ${hi}]`);
        } else {
          return err(400, 'invalid', `tracking.${k}: unknown field`);
        }
      }
    }
    if ('objectDetection' in patch) {
      if (!this.objectsSupported) return err(400, 'invalid', 'objectDetection: unknown field');
      const op = patch.objectDetection;
      if (!op || typeof op !== 'object' || Array.isArray(op)) return err(400, 'invalid', 'objectDetection: must be an object');
      const raw = op as Record<string, unknown>;
      for (const [k, v] of Object.entries(raw)) {
        if (k === 'enabled') {
          if (typeof v !== 'boolean') return err(400, 'invalid', 'objectDetection.enabled: must be a boolean');
        } else if (k === 'model') {
          if (typeof v !== 'string') return err(400, 'invalid', 'objectDetection.model: must be a string');
          if (v !== '' && !this.models.some((x) => x.id === v)) return err(400, 'invalid', `objectDetection.model: unknown model "${v}"`);
        } else if (k === 'color') {
          if (v !== 'auto' && v !== 'color' && v !== 'gray') return err(400, 'invalid', 'objectDetection.color: must be "auto", "color" or "gray"');
        } else if (k === 'solve') {
          if (v !== 'auto' && v !== 'ground' && v !== 'size' && v !== 'off') return err(400, 'invalid', 'objectDetection.solve: must be "auto", "ground", "size" or "off"');
        } else if (k === 'classes') {
          if (!Array.isArray(v) || !v.every((n) => Number.isInteger(n) && n >= 0)) return err(400, 'invalid', 'objectDetection.classes: must be a list of class ids');
        } else if (OBJECT_RANGES[k]) {
          const [lo, hi, int] = OBJECT_RANGES[k]!;
          if (typeof v !== 'number' || !Number.isFinite(v) || v < lo || v > hi || (int && !Number.isInteger(v))) return err(400, 'invalid', `objectDetection.${k}: must be ${int ? 'an integer ' : ''}in [${lo}, ${hi}]`);
        } else {
          return err(400, 'invalid', `objectDetection.${k}: unknown field`);
        }
      }
      const before = c.config.objectDetection;
      const after = next.objectDetection!;
      // changing the model, the parallelism or the input colour (or switching it on) reloads the workers
      if (!before || before.model !== after.model || before.parallelism !== after.parallelism || before.color !== after.color || (after.enabled && !before.enabled)) c.odLoadedAt = this.now;
    }
    if ('stream' in patch) {
      const sp = patch.stream;
      if (!sp || typeof sp !== 'object' || Array.isArray(sp)) return err(400, 'invalid', 'stream: must be an object');
      const raw = sp as Record<string, unknown>;
      const ranges: Record<string, [number, number]> = { maxFps: [1, 120], scale: [1, 8], quality: [10, 100] };
      for (const [k, v] of Object.entries(raw)) {
        if (k === 'preset') {
          if (!this.networkSupported) return err(400, 'invalid', 'stream.preset: unknown field');
          if (typeof v !== 'string' || !(v === 'custom' || PRESETS[v])) return err(400, 'invalid', 'stream.preset: must be "low", "medium", "high", "full" or "custom"');
        } else if (ranges[k]) {
          const [lo, hi] = ranges[k]!;
          if (typeof v !== 'number' || !Number.isInteger(v) || v < lo || v > hi) return err(400, 'invalid', `stream.${k}: must be an integer in [${lo}, ${hi}]`);
        } else if (k !== 'overlay') {
          return err(400, 'invalid', `stream.${k}: unknown field`);
        }
      }
      if (this.networkSupported) {
        const direct = ['maxFps', 'scale', 'quality'].some((k) => k in raw);
        const named = typeof raw.preset === 'string' && raw.preset !== 'custom';
        if (named && !direct) Object.assign(next.stream, PRESETS[raw.preset as string]!);
        else if (direct) next.stream.preset = 'custom'; // "setting any of those directly makes it custom"
      }
    }
    const wasEnabled = c.config.enabled;
    if (JSON.stringify(next.tracking) !== JSON.stringify(c.config.tracking)) {
      // tracking applies live and restarts with a full scan
      c.trackResets = (c.trackResets ?? 1) + 1;
      c.trackResetReason = 'tracking_config';
    }
    c.config = next;
    c.configured = true;
    if (next.enabled && !wasEnabled) {
      c.streaming = true;
      c.controls = defaultControls();
    }
    this.log('info', `camera ${id} configuration saved`);
    return ok(this.cameraJson(c));
  }

  private calibrationRoute(id: string, m: string, action: string | undefined, captureId: string | undefined, body: Record<string, unknown>): MockResponse {
    const c = this.cam(id);
    if (!c) return err(404, 'not_found', 'unknown camera');
    const s = c.session;
    if (m === 'POST' && !action) {
      const board = body.board as CalibrationBoard | undefined;
      if (!board || (board.type !== 'charuco' && board.type !== 'chessboard')) return err(400, 'invalid', 'board is required');
      if (board.type === 'charuco' && board.markerLengthMm >= board.squareLengthMm) return err(400, 'invalid', 'markerLengthMm must be smaller than squareLengthMm');
      if (!c.streaming) return err(409, 'not_streaming', 'camera is not streaming');
      c.session = {
        camera: c.id,
        active: true,
        board,
        mode: c.config.mode,
        state: 'collecting',
        autoCapture: body.autoCapture !== false,
        captures: [],
        coverage: { cols: 8, rows: 6, cells: new Array<number>(48).fill(0) },
        live: null,
        result: null,
        error: null,
      };
      this.lastAutoCapture = this.now;
      return ok(c.session);
    }
    if (!s) return err(404, 'not_found', 'no calibration session');
    if (m === 'GET' && !action) return ok(s);
    if (m === 'PUT' && !action) {
      if (typeof body.autoCapture !== 'boolean') return err(400, 'invalid', 'autoCapture: must be a boolean');
      if (s.state !== 'collecting') return err(409, 'not_collecting', 'the session is no longer collecting views');
      s.autoCapture = body.autoCapture;
      this.lastAutoCapture = this.now;
      this.events.push({ event: 'calibration', data: structuredClone(s) });
      return ok(s);
    }
    if (m === 'DELETE' && !action) {
      c.session = null;
      return { status: 204 };
    }
    if (m === 'POST' && action === 'capture') {
      if (!s.live?.boardFound) return err(409, 'board_not_visible', 'the board is not visible');
      this.addCapture(s, (Math.floor(this.now / 66) + c.phase) % LOOP_FRAMES);
      return ok(s);
    }
    if (m === 'DELETE' && captureId) {
      const n = s.captures.length;
      s.captures = s.captures.filter((x) => x.id !== Number(captureId));
      return s.captures.length < n ? ok(s) : err(404, 'not_found', 'unknown capture');
    }
    if (m === 'POST' && action === 'solve') {
      const usable = s.captures.filter((x) => !x.rejected).length;
      if (usable < 5) return err(409, 'cannot_solve', `need at least 5 usable views (have ${usable})`);
      s.state = 'solving';
      c.solveAt = this.now + 1500;
      this.events.push({ event: 'calibration', data: structuredClone(s) });
      return ok({ solving: true }, 202);
    }
    if (m === 'POST' && action === 'accept') {
      if (s.state !== 'solved' || !s.result) return err(409, 'cannot_accept', 'no solved calibration to accept');
      const cal = s.result;
      c.calibrations = [...c.calibrations.filter((x) => !(x.width === cal.width && x.height === cal.height)), cal];
      c.session = null;
      this.events.push({ event: 'calibration', data: { ...s, active: false } });
      return ok(cal);
    }
    return err(404, 'not_found', 'no such API endpoint');
  }

  /** Test helper: advance time and run a solve to completion. */
  settle(ms = 2000) {
    return this.tick(this.now + ms);
  }
}
