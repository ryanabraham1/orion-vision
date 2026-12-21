import { openEventStream, type StreamInfo } from '../api/events';
import { api, urls } from '../api/client';
import type { CalibrationSession, FrameResult, LogLine, ObjectsResult, RecordingState, ServerEvent, Status } from '../api/types';

export type LiveState = {
  connection: StreamInfo & { everLive: boolean; retryAt: number | null };
  status: Status | null;
  recording: RecordingState | null;
  calibration: Record<string, CalibrationSession | undefined>;
  logs: LogLine[];
  /** Wall-clock ms when `recording` last arrived (for smooth duration counting). */
  recordingAt: number;
  /** Wall-clock ms of the last `status` event (0 = none yet). Drives the "Stale · last update Ns ago" labels. */
  lastUpdateAt: number;
};

const MAX_LOGS = 1000;

/** An `objects` result older than this is no longer "what the camera sees": it is dropped (the daemon sends up to 10 a second). */
export const OBJECTS_STALE_MS = 3000;

/**
 * Client-side mirror of the daemon's live data. `frame` events (up to 30 Hz per camera) are kept
 * out of the React state: canvases subscribe imperatively, components that need a pose subscribe
 * to a throttled copy.
 */
export class LiveStore {
  private state: LiveState = {
    connection: { state: 'connecting', attempt: 0, retryInMs: null, everLive: false, retryAt: null },
    status: null,
    recording: null,
    calibration: {},
    logs: [],
    recordingAt: 0,
    lastUpdateAt: 0,
  };
  private listeners = new Set<() => void>();
  private frames = new Map<string, FrameResult>();
  private frameListeners = new Map<string, Set<(f: FrameResult) => void>>();
  private anyFrameListeners = new Set<(f: FrameResult) => void>();
  private objects = new Map<string, { result: ObjectsResult; at: number }>();
  private objectListeners = new Map<string, Set<(r: ObjectsResult | undefined) => void>>();
  private stopStream: (() => void) | null = null;
  private reconnect: (() => void) | null = null;

  constructor(private readonly eventSourceCtor?: typeof EventSource) {}

  getState = (): LiveState => this.state;

  subscribe = (cb: () => void): (() => void) => {
    this.listeners.add(cb);
    return () => this.listeners.delete(cb);
  };

  private set(patch: Partial<LiveState>) {
    this.state = { ...this.state, ...patch };
    for (const l of [...this.listeners]) l();
  }

  getFrame(camera: string): FrameResult | undefined {
    return this.frames.get(camera);
  }

  latestFrames(): FrameResult[] {
    return [...this.frames.values()];
  }

  onFrame(camera: string, cb: (f: FrameResult) => void): () => void {
    let set = this.frameListeners.get(camera);
    if (!set) this.frameListeners.set(camera, (set = new Set()));
    set.add(cb);
    return () => set.delete(cb);
  }

  onAnyFrame(cb: (f: FrameResult) => void): () => void {
    this.anyFrameListeners.add(cb);
    return () => this.anyFrameListeners.delete(cb);
  }

  /** Latest object-detection result of a camera; undefined when there is none, it is stale, or detection is off. */
  getObjects(camera: string): ObjectsResult | undefined {
    const e = this.objects.get(camera);
    return e && Date.now() - e.at <= OBJECTS_STALE_MS ? e.result : undefined;
  }

  /** Called with every new result, and with `undefined` when the held one is dropped (detection turned off, or no result for a few seconds). */
  onObjects(camera: string, cb: (r: ObjectsResult | undefined) => void): () => void {
    let set = this.objectListeners.get(camera);
    if (!set) this.objectListeners.set(camera, (set = new Set()));
    set.add(cb);
    return () => set.delete(cb);
  }

  private dropObjects(camera: string) {
    if (!this.objects.delete(camera)) return;
    this.objectListeners.get(camera)?.forEach((cb) => cb(undefined));
  }

  /**
   * Runs on every `status` (4 Hz): a result is dropped when its camera is gone, its object detection is off, unavailable
   * or failed (or the daemon no longer reports it), or nothing newer arrived for OBJECTS_STALE_MS.
   */
  private pruneObjects(status: Status, now: number) {
    for (const [camera, e] of [...this.objects]) {
      const od = status.cameras.find((c) => c.id === camera)?.objectDetection;
      // off, unavailable and error publish nothing; "starting" (a reload) keeps the last result until it goes stale
      const silent = !od || od.state === 'off' || od.state === 'unavailable' || od.state === 'error';
      if (silent || now - e.at > OBJECTS_STALE_MS) this.dropObjects(camera);
    }
  }

  start() {
    if (this.stopStream) return;
    const s = openEventStream({
      url: urls.events(),
      EventSourceCtor: this.eventSourceCtor,
      onEvent: (e) => this.handle(e),
      onState: (info) => {
        this.set({
          connection: {
            ...info,
            everLive: this.state.connection.everLive || info.state === 'live',
            retryAt: info.retryInMs != null ? Date.now() + info.retryInMs : null,
          },
        });
        // While SSE is down, a plain GET /status tells us whether the daemon is reachable at all
        // (and keeps the numbers roughly fresh if only the event stream is refused).
        if (info.state === 'reconnecting') this.probe();
      },
    });
    this.stopStream = s.close;
    this.reconnect = s.reconnectNow;
  }

  stop() {
    this.stopStream?.();
    this.stopStream = null;
    this.reconnect = null;
  }

  reconnectNow() {
    this.reconnect?.();
  }

  private probe() {
    api
      .status()
      .then((st) => {
        if (this.state.connection.state !== 'live') this.set({ status: st });
      })
      .catch(() => {
        /* still down; the banner already says so */
      });
  }

  handle(e: ServerEvent) {
    switch (e.event) {
      case 'status': {
        // `status` carries the recording state too (4 Hz), so it keeps `recording` fresh as well.
        const at = Date.now();
        this.pruneObjects(e.data, at);
        this.set({ status: e.data, recording: e.data.recording, recordingAt: at, lastUpdateAt: at });
        break;
      }
      case 'recording':
        this.set({ recording: e.data, recordingAt: Date.now() });
        break;
      case 'calibration':
        this.set({ calibration: { ...this.state.calibration, [e.data.camera]: e.data } });
        break;
      case 'log': {
        const logs = this.state.logs.length >= MAX_LOGS ? this.state.logs.slice(-(MAX_LOGS - 1)) : this.state.logs.slice();
        logs.push(e.data);
        this.set({ logs });
        break;
      }
      case 'frame': {
        this.frames.set(e.data.camera, e.data);
        this.frameListeners.get(e.data.camera)?.forEach((cb) => cb(e.data));
        this.anyFrameListeners.forEach((cb) => cb(e.data));
        break;
      }
      case 'objects': {
        if (!e.data || typeof e.data.camera !== 'string' || !Array.isArray(e.data.objects)) break; // not a result: ignore
        this.objects.set(e.data.camera, { result: e.data, at: Date.now() });
        this.objectListeners.get(e.data.camera)?.forEach((cb) => cb(e.data));
        break;
      }
    }
  }

  /** Seed (or refresh) the log buffer from GET /logs without duplicating lines already streamed. */
  seedLogs(lines: LogLine[]) {
    const seen = new Set(this.state.logs.map((l) => `${l.tsMs}|${l.msg}`));
    const merged = [...lines.filter((l) => !seen.has(`${l.tsMs}|${l.msg}`)), ...this.state.logs].sort((a, b) => a.tsMs - b.tsMs);
    this.set({ logs: merged.slice(-MAX_LOGS) });
  }

  setCalibrationSession(cam: string, s: CalibrationSession | undefined) {
    this.set({ calibration: { ...this.state.calibration, [cam]: s } });
  }

  setRecording(r: RecordingState) {
    this.set({ recording: r, recordingAt: Date.now() });
  }
}
