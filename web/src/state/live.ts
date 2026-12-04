import { openEventStream, type StreamInfo } from '../api/events';
import { api, urls } from '../api/client';
import type { CalibrationSession, FrameResult, LogLine, RecordingState, ServerEvent, Status } from '../api/types';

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
