import type {
  Calibration,
  CalibrationBoard,
  CalibrationSession,
  Camera,
  CameraConfig,
  Control,
  DeepPartial,
  FieldLayout,
  LogLine,
  ExportState,
  Model,
  ModelClass,
  ModelVersion,
  NetworkAddress,
  Recording,
  RecordingMeta,
  RecordingState,
  Settings,
  Status,
  UpdateStatus,
} from './types';

export const API_BASE = '/api/v1';

/** Error from the API (HTTP status >= 400) or the transport (status 0: network / timeout / aborted). */
export class ApiError extends Error {
  readonly status: number;
  readonly code: string;
  constructor(status: number, code: string, message: string) {
    super(message);
    this.name = 'ApiError';
    this.status = status;
    this.code = code;
  }
  get isNetwork(): boolean {
    return this.status === 0;
  }
}

export function errorMessage(e: unknown): string {
  if (e instanceof ApiError) return e.message;
  if (e instanceof Error) return e.message;
  return String(e);
}

export function isAbort(e: unknown): boolean {
  return e instanceof DOMException && e.name === 'AbortError';
}

type Opts = {
  method?: string;
  body?: unknown;
  /** Raw body (zip upload); takes precedence over `body`. */
  raw?: BodyInit;
  signal?: AbortSignal;
  timeoutMs?: number;
  query?: Record<string, string | number | boolean | undefined>;
  headers?: Record<string, string>;
};

/** The daemon wants this header on requests that change the system: another web site cannot send it. */
const FROM_DASHBOARD = { 'X-Orion-Request': '1' };

export function qs(query?: Opts['query']): string {
  if (!query) return '';
  const p = new URLSearchParams();
  for (const [k, v] of Object.entries(query)) if (v !== undefined) p.set(k, String(v));
  const s = p.toString();
  return s ? `?${s}` : '';
}

/** The daemon's `{ error: { code, message } }` body as an ApiError; any other body is shown as text. */
function errorFrom(status: number, statusText: string, text: string): ApiError {
  let code = 'http_' + status;
  let message = statusText || `HTTP ${status}`;
  if (text) {
    try {
      const j = JSON.parse(text) as { error?: { code?: string; message?: string } };
      if (j.error) {
        code = j.error.code ?? code;
        message = j.error.message ?? message;
      } else {
        message = text.slice(0, 200);
      }
    } catch {
      message = text.slice(0, 200);
    }
  }
  return new ApiError(status, code, message);
}

async function readError(res: Response): Promise<ApiError> {
  let text = '';
  try {
    text = await res.text();
  } catch {
    /* body unreadable: keep the status text */
  }
  return errorFrom(res.status, res.statusText, text);
}

/** Core request. Resolves with the parsed JSON (undefined for 204/empty). Never throws anything but ApiError / AbortError. */
export async function request<T>(path: string, opts: Opts = {}): Promise<T> {
  const ctl = new AbortController();
  const timeoutMs = opts.timeoutMs ?? 10_000;
  let timedOut = false;
  const timer = setTimeout(() => {
    timedOut = true;
    ctl.abort();
  }, timeoutMs);
  const onAbort = () => ctl.abort();
  opts.signal?.addEventListener('abort', onAbort);
  if (opts.signal?.aborted) ctl.abort();
  try {
    const headers: Record<string, string> = { Accept: 'application/json', ...opts.headers };
    let body: BodyInit | undefined;
    if (opts.raw !== undefined) {
      body = opts.raw;
    } else if (opts.body !== undefined) {
      headers['Content-Type'] = 'application/json';
      body = JSON.stringify(opts.body);
    }
    let res: Response;
    try {
      res = await fetch(API_BASE + path + qs(opts.query), {
        method: opts.method ?? 'GET',
        headers,
        body,
        signal: ctl.signal,
        cache: 'no-store',
      });
    } catch (e) {
      if (opts.signal?.aborted) throw e; // caller cancelled: let the AbortError through
      if (timedOut) throw new ApiError(0, 'timeout', 'The coprocessor did not respond in time');
      throw new ApiError(0, 'network', 'Cannot reach the coprocessor');
    }
    if (!res.ok) throw await readError(res);
    if (res.status === 204) return undefined as T;
    const text = await res.text();
    if (!text) return undefined as T;
    try {
      return JSON.parse(text) as T;
    } catch {
      throw new ApiError(res.status, 'bad_response', 'The coprocessor sent an unreadable response');
    }
  } finally {
    clearTimeout(timer);
    opts.signal?.removeEventListener('abort', onAbort);
  }
}

const enc = encodeURIComponent;

type Sig = { signal?: AbortSignal };

export type UploadOpts = Sig & {
  /** Fraction of the body sent so far, 0..1. Not called when the browser cannot tell. */
  onProgress?: (fraction: number) => void;
  timeoutMs?: number;
  headers?: Record<string, string>;
};

/**
 * POST a file as the raw request body (`application/octet-stream`). Uses XMLHttpRequest because `fetch` cannot report
 * upload progress, and a 64 MB model over a robot radio takes a while. Rejects with ApiError / AbortError like `request`.
 */
export function uploadRaw<T>(path: string, body: Blob, query: Opts['query'], opts: UploadOpts = {}): Promise<T> {
  const timeoutMs = opts.timeoutMs ?? 600_000;
  if (typeof XMLHttpRequest === 'undefined') return request<T>(path, { method: 'POST', raw: body, query, signal: opts.signal, timeoutMs, headers: opts.headers });
  return new Promise<T>((resolve, reject) => {
    const xhr = new XMLHttpRequest();
    const onAbort = () => xhr.abort();
    const done = () => opts.signal?.removeEventListener('abort', onAbort);
    xhr.open('POST', API_BASE + path + qs(query));
    xhr.setRequestHeader('Content-Type', 'application/octet-stream');
    xhr.setRequestHeader('Accept', 'application/json');
    for (const [k, v] of Object.entries(opts.headers ?? {})) xhr.setRequestHeader(k, v);
    xhr.timeout = timeoutMs;
    xhr.upload.onprogress = (e) => {
      if (e.lengthComputable && e.total > 0) opts.onProgress?.(Math.min(1, e.loaded / e.total));
    };
    xhr.onload = () => {
      done();
      const text = typeof xhr.responseText === 'string' ? xhr.responseText : '';
      if (xhr.status < 200 || xhr.status >= 300) return reject(errorFrom(xhr.status, xhr.statusText, text));
      if (!text) return resolve(undefined as T);
      try {
        resolve(JSON.parse(text) as T);
      } catch {
        reject(new ApiError(xhr.status, 'bad_response', 'The coprocessor sent an unreadable response'));
      }
    };
    xhr.onerror = () => {
      done();
      reject(new ApiError(0, 'network', 'Cannot reach the coprocessor'));
    };
    xhr.ontimeout = () => {
      done();
      reject(new ApiError(0, 'timeout', 'The coprocessor did not respond in time'));
    };
    xhr.onabort = () => {
      done();
      reject(new DOMException('The upload was cancelled', 'AbortError'));
    };
    opts.signal?.addEventListener('abort', onAbort);
    if (opts.signal?.aborted) {
      done();
      return reject(new DOMException('The upload was cancelled', 'AbortError'));
    }
    xhr.send(body);
  });
}

/** What `POST /models` takes beside the file. Version, labels and size the daemon reads from a PhotonVision file name; anything given here overrides it. */
export type ModelUpload = {
  file: Blob;
  /** `<name>.rknn`; the model id is derived from it by the daemon. */
  filename: string;
  name?: string;
  version?: ModelVersion;
  labels?: string[];
  width?: number;
  height?: number;
  /** Overwrite a model with the same id (otherwise 409 `conflict`). */
  replace?: boolean;
};

export function modelUploadQuery(u: Omit<ModelUpload, 'file'>): Record<string, string | number | undefined> {
  return {
    filename: u.filename,
    name: u.name?.trim() || undefined,
    version: u.version,
    labels: u.labels && u.labels.length ? u.labels.join(',') : undefined,
    width: u.width && u.width > 0 ? u.width : undefined,
    height: u.height && u.height > 0 ? u.height : undefined,
    replace: u.replace ? 1 : undefined,
  };
}

export type ModelPatch = { name?: string; version?: ModelVersion; labels?: string[]; classes?: ModelClass[] };

export const api = {
  status: (o?: Sig) => request<Status>('/status', o),
  settings: (o?: Sig) => request<Settings>('/settings', o),
  saveSettings: (patch: DeepPartial<Settings>) => request<Settings>('/settings', { method: 'PUT', body: patch }),
  logs: (limit = 500, o?: Sig) => request<{ lines: LogLine[] }>('/logs', { ...o, query: { limit } }),
  restart: () => request<{ restarting: boolean }>('/system/restart', { method: 'POST' }),
  reboot: () => request<{ rebooting: boolean }>('/system/reboot', { method: 'POST' }),
  importConfig: (zip: Blob) =>
    request<{ imported: boolean; calibrations: number; fields: number }>('/system/import', { method: 'POST', raw: zip, timeoutMs: 60_000 }),

  updateStatus: (o?: Sig) => request<UpdateStatus>('/system/update', o),
  installUpdate: (archive: Blob, o?: UploadOpts) => uploadRaw<UpdateStatus>('/system/update', archive, undefined, { ...o, headers: FROM_DASHBOARD }),
  dismissUpdate: () => request<UpdateStatus>('/system/update', { method: 'DELETE' }),
  address: (o?: Sig) => request<NetworkAddress>('/system/address', o),
  saveAddress: (body: { mode: 'dhcp' } | { mode: 'static'; host: number }) =>
    request<{ address: string | null }>('/system/address', { method: 'PUT', body, headers: FROM_DASHBOARD }),

  cameras: (o?: Sig) => request<Camera[]>('/cameras', o),
  camera: (id: string, o?: Sig) => request<Camera>(`/cameras/${enc(id)}`, o),
  saveCameraConfig: (id: string, patch: DeepPartial<CameraConfig>) =>
    request<Camera>(`/cameras/${enc(id)}/config`, { method: 'PUT', body: patch, timeoutMs: 20_000 }),
  saveControls: (id: string, values: Record<string, number>) =>
    request<Control[]>(`/cameras/${enc(id)}/controls`, { method: 'PUT', body: values }),
  focus: (id: string, o?: Sig) => request<{ seq: number; sharpness: number }>(`/cameras/${enc(id)}/focus`, { ...o, timeoutMs: 4000 }),
  forgetCamera: (id: string) => request<void>(`/cameras/${enc(id)}`, { method: 'DELETE' }),

  startCalibration: (id: string, board: CalibrationBoard, autoCapture: boolean) =>
    request<CalibrationSession>(`/cameras/${enc(id)}/calibration/session`, { method: 'POST', body: { board, autoCapture } }),
  calibrationSession: (id: string, o?: Sig) => request<CalibrationSession>(`/cameras/${enc(id)}/calibration/session`, o),
  setAutoCapture: (id: string, autoCapture: boolean) =>
    request<CalibrationSession>(`/cameras/${enc(id)}/calibration/session`, { method: 'PUT', body: { autoCapture } }),
  captureCalibration: (id: string) =>
    request<CalibrationSession>(`/cameras/${enc(id)}/calibration/session/capture`, { method: 'POST' }),
  removeCapture: (id: string, captureId: number) =>
    request<CalibrationSession>(`/cameras/${enc(id)}/calibration/session/captures/${captureId}`, { method: 'DELETE' }),
  solveCalibration: (id: string) =>
    request<{ solving: boolean }>(`/cameras/${enc(id)}/calibration/session/solve`, { method: 'POST' }),
  acceptCalibration: (id: string) =>
    request<Calibration>(`/cameras/${enc(id)}/calibration/session/accept`, { method: 'POST', timeoutMs: 20_000 }),
  cancelCalibration: (id: string) => request<void>(`/cameras/${enc(id)}/calibration/session`, { method: 'DELETE' }),
  calibrations: (id: string, o?: Sig) => request<Calibration[]>(`/cameras/${enc(id)}/calibrations`, o),
  importCalibration: (id: string, body: unknown) =>
    request<Calibration>(`/cameras/${enc(id)}/calibrations`, { method: 'PUT', body, timeoutMs: 20_000 }),
  deleteCalibration: (id: string, width: number, height: number) =>
    request<void>(`/cameras/${enc(id)}/calibrations/${width}x${height}`, { method: 'DELETE' }),

  fields: (full = false, o?: Sig) => request<FieldLayout[]>('/fields', { ...o, query: full ? { full: 1 } : undefined }),
  field: (name: string, o?: Sig) => request<FieldLayout>(`/fields/${enc(name)}`, o),
  uploadField: (name: string, json: unknown) =>
    request<FieldLayout>(`/fields/${enc(name)}`, { method: 'PUT', body: json, timeoutMs: 30_000 }),
  deleteField: (name: string) => request<void>(`/fields/${enc(name)}`, { method: 'DELETE' }),

  models: (o?: Sig) => request<Model[]>('/models', o),
  uploadModel: ({ file, ...meta }: ModelUpload, o?: UploadOpts) => uploadRaw<Model>('/models', file, modelUploadQuery(meta), o),
  saveModel: (id: string, patch: ModelPatch) => request<Model>(`/models/${enc(id)}`, { method: 'PUT', body: patch, timeoutMs: 20_000 }),
  deleteModel: (id: string) => request<void>(`/models/${enc(id)}`, { method: 'DELETE', timeoutMs: 20_000 }),

  recording: (o?: Sig) => request<RecordingState>('/recording', o),
  startRecording: (label?: string, cameras?: string[]) =>
    request<RecordingState>('/recording/start', { method: 'POST', body: { label: label || undefined, cameras: cameras?.length ? cameras : undefined } }),
  stopRecording: () => request<RecordingState>('/recording/stop', { method: 'POST', timeoutMs: 20_000 }),
  recordings: (o?: Sig) => request<Recording[]>('/recordings', o),
  recordingMeta: (id: string, file: string, o?: Sig) => request<RecordingMeta>(`/recordings/${enc(id)}/files/${enc(file)}`, o),
  deleteRecording: (id: string) => request<void>(`/recordings/${enc(id)}`, { method: 'DELETE', timeoutMs: 30_000 }),
  exportState: (o?: Sig) => request<ExportState>('/export', o),
  startExport: (id: string, camera?: string) => request<ExportState>(`/recordings/${enc(id)}/export`, { method: 'POST', body: { camera: camera || undefined } }),
  cancelExport: () => request<ExportState>('/export/cancel', { method: 'POST', timeoutMs: 15_000 }),
};

/** URLs that the browser fetches itself (images, downloads); never fetched through `request`. */
export const urls = {
  events: (cameras?: string[]) => `${API_BASE}/events${cameras?.length ? `?cameras=${cameras.map(enc).join(',')}` : ''}`,
  stream: (id: string, o: { overlay?: boolean; scale?: number; fps?: number; quality?: number; nonce?: number } = {}) =>
    `${API_BASE}/cameras/${enc(id)}/stream.mjpg${qs({ overlay: o.overlay ? 1 : 0, scale: o.scale, fps: o.fps, quality: o.quality, t: o.nonce })}`,
  snapshot: (id: string, full = false) => `${API_BASE}/cameras/${enc(id)}/snapshot.jpg${full ? '?full=1' : ''}`,
  boardSvg: (b: CalibrationBoard) => `${API_BASE}/calibration/board.svg${qs(boardParams(b))}`,
  logs: () => `${API_BASE}/system/logs.zip`,
  exportConfig: () => `${API_BASE}/system/export`,
  modelFile: (id: string) => `${API_BASE}/models/${enc(id)}/file`,
  recordingDownload: (id: string) => `${API_BASE}/recordings/${enc(id)}/download`,
  recordingFile: (id: string, file: string) => `${API_BASE}/recordings/${enc(id)}/files/${enc(file)}`,
};

export function boardParams(b: CalibrationBoard): Record<string, string | number | boolean> {
  if (b.type === 'charuco') {
    return {
      type: 'charuco',
      squaresX: b.squaresX,
      squaresY: b.squaresY,
      squareLengthMm: b.squareLengthMm,
      markerLengthMm: b.markerLengthMm,
      dictionary: b.dictionary,
      legacyPattern: b.legacyPattern ? 1 : 0,
    };
  }
  return { type: 'chessboard', innerCornersX: b.innerCornersX, innerCornersY: b.innerCornersY, squareLengthMm: b.squareLengthMm };
}
