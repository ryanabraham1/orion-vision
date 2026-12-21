import { useCallback, useEffect, useRef, useState, type ReactNode } from 'react';
import { urls } from '../api/client';
import type { CalibrationSession, FrameResult, PoseModel, Rect4 } from '../api/types';
import { useDocumentVisible } from '../lib/hooks';
import { reducedCaption, refusalText, streamFor, type StreamRefusal } from '../lib/network';
import { drawObjects, objectsOn, type Placed } from '../lib/objects';
import { setObjectOverlay, setOverlayMode, useObjectOverlay, useOverlayMode } from '../lib/overlayMode';
import { isAmbiguous, projectTag, projectionRadius, usableModel, type Pt } from '../lib/pose3d';
import { isOffline, useLive, useLiveStore } from '../state/context';
import type { LiveState } from '../state/live';
import { Button } from './primitives';

const BLANK = 'data:image/gif;base64,R0lGODlhAQABAIAAAAAAAP///yH5BAEAAAAALAAAAAABAAEAAAIBRAA7';

/** True while the element intersects the viewport. Defaults to true where IntersectionObserver is missing. */
export function useInView<T extends Element>(): [React.RefObject<T | null>, boolean] {
  const ref = useRef<T | null>(null);
  const [inView, setInView] = useState(() => typeof IntersectionObserver === 'undefined');
  useEffect(() => {
    const el = ref.current;
    if (!el || typeof IntersectionObserver === 'undefined') return;
    const io = new IntersectionObserver((entries) => {
      for (const e of entries) setInView(e.isIntersecting);
    });
    io.observe(el);
    return () => io.disconnect();
  }, []);
  return [ref, inView];
}

export type PreviewProps = {
  camera: string;
  /** The camera is delivering frames (status.streaming). Streams are only opened then. */
  streaming: boolean;
  /** Message to show when not streaming (e.g. status.error). */
  offlineReason?: string | null;
  scale?: number;
  fps?: number;
  /** JPEG quality asked for (1..100); the daemon clamps it to the camera's setting. Omitted = the camera's own. */
  quality?: number;
  className?: string;
  label?: string;
  overlay?: 'tags' | 'calibration' | 'none';
  /** Show the tag labels with distance. */
  tagDistance?: boolean;
  /** Draw the tracking search windows and scan band (needs overlay="tags"). */
  searchWindows?: boolean;
  children?: ReactNode;
};

/** Stream parameters follow edits with a delay, so typing "12" in a field does not open a connection for "1" first. */
function useSettled<T extends Record<string, number | undefined>>(wanted: T, ms = 400): T {
  const [held, setHeld] = useState(wanted);
  const key = JSON.stringify(wanted);
  useEffect(() => {
    if (JSON.stringify(held) === key) return;
    const t = setTimeout(() => setHeld(wanted), ms);
    return () => clearTimeout(t);
    // eslint-disable-next-line react-hooks/exhaustive-deps -- `key` stands for `wanted`
  }, [key, ms]);
  return held;
}

/** "Showing 480×360 at 8 fps, reduced to fit the budget" while the governor has this camera's preview below its setting. */
function StreamNote({ camera }: { camera: string }) {
  const net = useLive((s) => s.status?.network);
  const mode = useLive((s) => s.status?.cameras.find((c) => c.id === camera)?.mode);
  const text = reducedCaption(streamFor(net, camera), mode);
  if (!text) return null;
  return (
    <div className="stream-note" role="status">
      {text}
    </div>
  );
}

/** What the outlines on a preview mean. Drawn on the dark video surface, in the same strokes as the canvas. */
function SearchLegend() {
  return (
    <ul className="stream-legend" aria-label="Overlay legend">
      <li>
        <span className="lg lg-win" aria-hidden="true" />
        Search window
      </li>
      <li>
        <span className="lg lg-band" aria-hidden="true" />
        Scan band
      </li>
      <li>
        <span className="lg lg-hint" aria-hidden="true" />
        Predicted from map
      </li>
      <li>
        <span className="lg lg-tag" aria-hidden="true" />
        Tag
      </li>
    </ul>
  );
}

/**
 * Live MJPEG preview. The multipart stream is expensive on the Pi, so the connection exists only
 * while the element is on screen, the tab is visible and the camera is streaming; otherwise the
 * <img> is pointed at a 1×1 gif, which makes the browser cancel the request.
 */
type PoseAvail = 'ok' | 'uncalibrated' | 'unsupported' | 'unknown';

/** Whether this camera's per-tag poses can be drawn in 3D (a primitive, so the preview re-renders only when it changes). */
function poseAvailability(s: LiveState, camera: string): PoseAvail {
  const c = s.status?.cameras.find((x) => x.id === camera);
  if (!c) return 'unknown';
  if (!('poseModel' in c)) return 'unsupported'; // a daemon from before the 3D overlay
  return c.poseModel ? 'ok' : 'uncalibrated';
}

/** Whether this camera has object detection switched on: only then is there anything for the "Objects" switch to show. */
function hasObjectDetection(s: LiveState, camera: string): boolean {
  return objectsOn(s.status?.cameras.find((x) => x.id === camera)?.objectDetection);
}

/** Top right of a live preview: the tag overlay as 2D / 3D and, on a camera that detects objects, the object boxes on / off. */
function OverlayModeSwitch({ avail, objects }: { avail: PoseAvail; objects: boolean }) {
  const mode = useOverlayMode();
  const showObjects = useObjectOverlay();
  const hint = mode !== '3d' ? null : avail === 'uncalibrated' ? '3D needs a calibration for this resolution' : avail === 'unsupported' ? '3D needs a newer coprocessor version' : null;
  return (
    <div className="overlay-mode">
      <div role="group" aria-label="Tag overlay" className="overlay-seg">
        <button type="button" aria-pressed={mode === '2d'} onClick={() => setOverlayMode('2d')} title="Tag outlines and IDs">
          <span>2D</span>
        </button>
        <button type="button" aria-pressed={mode === '3d'} onClick={() => setOverlayMode('3d')} title="Also each tag's estimated pose: a cube on the tag and its x (red), y (green), z (blue) axes; dashed when ambiguous">
          <span>3D</span>
        </button>
      </div>
      {objects && (
        <div role="group" aria-label="Object overlay" className="overlay-seg">
          <button type="button" aria-pressed={showObjects} onClick={() => setObjectOverlay(!showObjects)} title="Boxes around detected objects, with the label, the confidence and, when known, the distance">
            <span>Objects</span>
          </button>
        </div>
      )}
      {hint && <p className="overlay-hint">{hint}</p>}
    </div>
  );
}

/** Unique per connection for the life of the page: the same address would let the browser reuse a cancelled stream's image when a preview is mounted again (Overview, then back). */
let connectionSeq = 0;

export function Preview({ camera, streaming, offlineReason, scale = 2, fps = 15, quality, className = '', label, overlay = 'tags', tagDistance = false, searchWindows = false, children }: PreviewProps) {
  const [box, inView] = useInView<HTMLDivElement>();
  const docVisible = useDocumentVisible();
  const store = useLiveStore();
  const offline = useLive(isOffline);
  const overlayMode = useOverlayMode();
  const poseAvail = useLive((s) => poseAvailability(s, camera));
  const detectsObjects = useLive((s) => hasObjectDetection(s, camera));
  const showObjects = useObjectOverlay();
  const imgRef = useRef<HTMLImageElement>(null);
  // While the daemon is unreachable the stream is closed and the last frame stays on screen, frozen, under a "No connection" overlay.
  const [frozen, setFrozen] = useState<string | null>(null);
  useEffect(() => {
    // Runs inside the store notification, i.e. before React swaps the <img> to the blank gif.
    return store.subscribe(() => {
      const img = imgRef.current;
      if (!img || !isOffline(store.getState()) || !img.naturalWidth || img.dataset.streaming !== 'true') return;
      try {
        const c = document.createElement('canvas');
        c.width = img.naturalWidth;
        c.height = img.naturalHeight;
        c.getContext('2d')?.drawImage(img, 0, 0);
        setFrozen(c.toDataURL('image/jpeg', 0.8));
      } catch {
        /* tainted or unsupported: the overlay alone says it */
      }
    });
  }, [store]);
  useEffect(() => {
    if (!offline) setFrozen(null);
  }, [offline]);
  // Close the stream when the preview unmounts (switching tabs). Removing an <img> from the page
  // does not cancel its multipart request in Chromium until the element is garbage collected, so
  // each tab switch could leave a stream open. The browser allows 6 connections per host; leaked
  // streams plus the event stream used them up and every API call of the next tab queued behind
  // them. Pointing the (captured) element at the blank gif cancels the request at once.
  useEffect(() => {
    const img = imgRef.current;
    return () => {
      if (img) img.src = BLANK;
    };
  }, []);
  const want = inView && docVisible && streaming && !offline;
  const [nonce, setNonce] = useState(0);
  const [phase, setPhase] = useState<'idle' | 'loading' | 'live' | 'error' | 'refused'>('idle');
  const [refusal, setRefusal] = useState<StreamRefusal | null>(null);
  const params = useSettled({ scale, fps, quality });

  // A fresh connection (new nonce) each time we go from "not wanted" to "wanted".
  const wasWanted = useRef(false);
  useEffect(() => {
    if (want && !wasWanted.current) {
      setNonce(++connectionSeq);
      setPhase('loading');
    }
    if (!want) {
      setPhase('idle');
      setRefusal(null);
    }
    wasWanted.current = want;
  }, [want]);

  // Retry with backoff when the stream errors while still wanted.
  const retries = useRef(0);
  useEffect(() => {
    if (phase !== 'error' || !want) return;
    const delay = Math.min(10_000, 1000 * 2 ** retries.current);
    retries.current += 1;
    const t = setTimeout(() => {
      setNonce((n) => n + 1);
      setPhase('loading');
    }, delay);
    return () => clearTimeout(t);
  }, [phase, want]);

  const probeCtl = useRef<AbortController | null>(null);
  const nonceAtError = useRef(0);
  useEffect(() => {
    nonceAtError.current = nonce;
    return () => probeCtl.current?.abort();
  }, [nonce]);
  const retryNow = useCallback(() => {
    retries.current = 0;
    setRefusal(null);
    setNonce((n) => n + 1);
    setPhase('loading');
  }, []);
  // The daemon refuses a preview with 503 `bandwidth` (budget used up) or `busy`: an <img> only reports "error", so ask once
  // what the answer was and show it in words. A refused stream is retried slowly, not hammered.
  useEffect(() => {
    if (phase !== 'refused' || !want) return;
    const t = setTimeout(retryNow, 15_000);
    return () => clearTimeout(t);
  }, [phase, want, retryNow]);
  const streamUrl = urls.stream(camera, { overlay: false, scale: params.scale, fps: params.fps, quality: params.quality, nonce });
  const failed = useCallback(() => {
    setPhase('error');
    const ctl = new AbortController();
    probeCtl.current?.abort();
    probeCtl.current = ctl;
    const at = nonceAtError.current;
    fetch(streamUrl, { signal: ctl.signal, cache: 'no-store' })
      .then(async (res) => {
        if (res.status !== 503 || nonceAtError.current !== at) {
          ctl.abort(); // an open stream has no end: only the status mattered
          return;
        }
        let code = 'unavailable';
        let message = '';
        try {
          const j = (await res.json()) as { error?: { code?: string; message?: string } };
          code = j.error?.code ?? code;
          message = j.error?.message ?? '';
        } catch {
          /* no body: the status alone */
        }
        if (code === 'bandwidth' || code === 'busy') {
          setRefusal({ code, message });
          setPhase('refused');
        }
      })
      .catch(() => {
        /* unreachable or aborted: the ordinary retry takes over */
      });
  }, [streamUrl]);
  const src = want && phase !== 'idle' ? streamUrl : BLANK;
  const onLoad = useCallback(() => {
    retries.current = 0;
    setPhase('live');
  }, []);

  let message: ReactNode = null;
  if (offline) {
    message = (
      <>
        <strong>No connection</strong>
        <span>{frozen ? 'Showing the last frame' : 'Live video is paused'}</span>
      </>
    );
  } else if (!streaming) {
    message = (
      <>
        <strong>Camera not streaming</strong>
        {offlineReason && <span>{offlineReason}</span>}
      </>
    );
  } else if (phase === 'refused' && refusal) {
    const t = refusalText(refusal);
    message = (
      <>
        <strong>{t.title}</strong>
        <span>{t.detail}</span>
        <Button size="sm" onClick={retryNow}>
          Try again
        </Button>
      </>
    );
  } else if (phase === 'error') {
    message = <strong>Preview unavailable, retrying…</strong>;
  } else if (phase === 'loading') {
    message = <span>Waiting for video…</span>;
  }

  return (
    <div ref={box} className={`video ${offline ? 'frozen' : ''} ${className}`}>
      {offline && frozen && <img src={frozen} alt="" aria-hidden="true" draggable={false} className="freeze" />}
      <img ref={imgRef} src={src} alt="" aria-hidden="true" draggable={false} onLoad={want ? onLoad : undefined} onError={want ? failed : undefined} style={{ visibility: phase === 'live' && streaming && !offline ? 'visible' : 'hidden' }} data-testid={`preview-${camera}`} data-streaming={want ? 'true' : 'false'} />
      {streaming && !offline && overlay === 'tags' && phase !== 'refused' && <TagOverlay camera={camera} showDistance={tagDistance} searchWindows={searchWindows} pose3d={overlayMode === '3d'} objects={detectsObjects && showObjects} />}
      {streaming && !offline && overlay === 'calibration' && <CalibrationOverlay camera={camera} />}
      {message && <div className="msg" role="status">{message}</div>}
      {label && streaming && !offline && <div className="corner tl">{label}</div>}
      {streaming && !offline && phase !== 'refused' && <StreamNote camera={camera} />}
      {streaming && !offline && overlay === 'tags' && searchWindows && <SearchLegend />}
      {streaming && !offline && overlay === 'tags' && phase !== 'refused' && <OverlayModeSwitch avail={poseAvail} objects={detectsObjects} />}
      {!offline && children}
    </div>
  );
}

// ---------- canvas overlays ----------

type Rect = { x: number; y: number; w: number; h: number; scale: number };

/** Where the image content sits inside the element (object-fit: contain). */
export function containRect(cw: number, ch: number, iw: number, ih: number): Rect {
  const scale = Math.min(cw / iw, ch / ih);
  const w = iw * scale;
  const h = ih * scale;
  return { x: (cw - w) / 2, y: (ch - h) / 2, w, h, scale };
}

function useCanvas() {
  const ref = useRef<HTMLCanvasElement | null>(null);
  const size = useRef({ w: 0, h: 0, dpr: 1 });
  useEffect(() => {
    const c = ref.current;
    if (!c) return;
    const resize = () => {
      const dpr = Math.min(2, window.devicePixelRatio || 1);
      const r = c.getBoundingClientRect();
      size.current = { w: r.width, h: r.height, dpr };
      c.width = Math.max(1, Math.round(r.width * dpr));
      c.height = Math.max(1, Math.round(r.height * dpr));
    };
    resize();
    if (typeof ResizeObserver === 'undefined') return;
    const ro = new ResizeObserver(resize);
    ro.observe(c);
    return () => ro.disconnect();
  }, []);
  return { ref, size };
}

function cssVar(el: Element, name: string, fallback: string): string {
  return getComputedStyle(el).getPropertyValue(name).trim() || fallback;
}

const isRect = (r: unknown): r is Rect4 => Array.isArray(r) && r.length === 4 && r.every((v) => typeof v === 'number' && Number.isFinite(v));

/** How long a scan band stays visible after it was searched: the real daemon moves it every tracked frame, which would flicker. */
const BAND_TRAIL_MS = 450;

/**
 * Thin neutral outlines: search windows solid, the scan band dashed on a faint wash, each with a dark halo so they read on any
 * picture and in both themes; distinct from the amber 2 px tag outlines. Nothing is drawn when the frame carries no geometry.
 */
export function drawSearch(ctx: CanvasRenderingContext2D, f: FrameResult, r: { x: number; y: number; scale: number }, trail: Map<number, { rect: Rect4; at: number }>, nowMs: number) {
  const outline = (rect: Rect4, dash: number[], alpha: number) => {
    const x = Math.round(r.x + rect[0] * r.scale) + 0.5;
    const y = Math.round(r.y + rect[1] * r.scale) + 0.5;
    const w = Math.max(1, Math.round(rect[2] * r.scale));
    const h = Math.max(1, Math.round(rect[3] * r.scale));
    ctx.globalAlpha = alpha;
    ctx.setLineDash(dash);
    ctx.lineWidth = 3;
    ctx.strokeStyle = 'rgba(0, 0, 0, 0.55)';
    ctx.strokeRect(x, y, w, h);
    ctx.lineWidth = 1;
    ctx.strokeStyle = '#f5f5f5';
    ctx.strokeRect(x, y, w, h);
  };
  ctx.save();
  ctx.lineJoin = 'miter';
  const band = f.trackingBand;
  if (isRect(band)) {
    const idx = typeof f.trackingBandIndex === 'number' ? f.trackingBandIndex : -1;
    trail.set(idx, { rect: band, at: nowMs });
  }
  for (const [idx, e] of trail) {
    const age = nowMs - e.at;
    if (age > BAND_TRAIL_MS) {
      trail.delete(idx);
      continue;
    }
    const a = 1 - age / BAND_TRAIL_MS;
    ctx.globalAlpha = 0.07 * a;
    ctx.fillStyle = '#ffffff';
    ctx.fillRect(r.x + e.rect[0] * r.scale, r.y + e.rect[1] * r.scale, e.rect[2] * r.scale, e.rect[3] * r.scale);
    outline(e.rect, [6, 4], 0.35 + 0.65 * a);
  }
  for (const rect of Array.isArray(f.trackingRois) ? f.trackingRois : []) if (isRect(rect)) outline(rect, [], 1);
  // Map-guided hints: where the field layout and the robot pose predict each tag (may be partly outside the image).
  const hints = Array.isArray(f.mapGuided?.hints) ? f.mapGuided.hints : [];
  ctx.globalAlpha = 1;
  ctx.setLineDash([2, 3]);
  for (const hq of hints) {
    if (!Array.isArray(hq.corners) || hq.corners.length !== 4 || !hq.corners.every((c) => Array.isArray(c) && c.length === 2 && c.every(Number.isFinite))) continue;
    const path = () => {
      ctx.beginPath();
      hq.corners.forEach(([x, y], i) => (i === 0 ? ctx.moveTo(r.x + x * r.scale, r.y + y * r.scale) : ctx.lineTo(r.x + x * r.scale, r.y + y * r.scale)));
      ctx.closePath();
    };
    path();
    ctx.lineWidth = 3;
    ctx.strokeStyle = 'rgba(0, 0, 0, 0.55)';
    ctx.stroke();
    ctx.lineWidth = 1.5;
    ctx.strokeStyle = '#7dd3fc';
    ctx.stroke();
  }
  ctx.restore();
}

const AXIS_COLOURS = { x: '#ef4444', y: '#22c55e', z: '#3b82f6' } as const;

/**
 * Each tag's estimated pose (TagObservation.cameraToTag) as a wireframe cube standing on the tag and
 * its axes, projected with the daemon's own camera model (status.poseModel). Ambiguous poses (the
 * daemon would not trust them alone) are dimmed and dashed rather than hidden. Draws nothing for a
 * tag without a pose, so the 2D outline drawn after it is all that shows then.
 */
export function drawPose3d(ctx: CanvasRenderingContext2D, f: FrameResult, model: PoseModel, r: { x: number; y: number; scale: number }, cubeColour: string) {
  const rMax = projectionRadius(model);
  const line = (pts: Pt[]) => {
    ctx.beginPath();
    pts.forEach(([x, y], i) => (i === 0 ? ctx.moveTo(r.x + x * r.scale, r.y + y * r.scale) : ctx.lineTo(r.x + x * r.scale, r.y + y * r.scale)));
  };
  const stroke = (lines: Pt[][], colour: string, width: number) => {
    for (const l of lines) {
      line(l);
      ctx.lineWidth = width + 2;
      ctx.strokeStyle = 'rgba(0, 0, 0, 0.5)';
      ctx.stroke();
      ctx.lineWidth = width;
      ctx.strokeStyle = colour;
      ctx.stroke();
    }
  };
  ctx.save();
  ctx.lineJoin = 'round';
  ctx.lineCap = 'round';
  for (const t of f.tags) {
    if (!t.cameraToTag) continue;
    const p = projectTag(model, t.cameraToTag, rMax);
    const ambiguous = isAmbiguous(t.ambiguity, model);
    ctx.globalAlpha = ambiguous ? 0.55 : 1;
    ctx.setLineDash(ambiguous ? [5, 4] : []);
    stroke(p.cube, cubeColour, 1.5);
    stroke(p.axes.x, AXIS_COLOURS.x, 2.5);
    stroke(p.axes.y, AXIS_COLOURS.y, 2.5);
    stroke(p.axes.z, AXIS_COLOURS.z, 2.5);
  }
  ctx.restore();
}

/**
 * The canvas over a live preview: tag outlines (2D or 3D), the tracking search windows and, with `objects`, the boxes of the
 * latest object-detection result. Tags and objects arrive as separate events; each is placed with the size of the image it
 * refers to, and their captions share one list so they never cover each other.
 */
export function TagOverlay({ camera, showDistance, searchWindows = false, pose3d = false, objects = false }: { camera: string; showDistance: boolean; searchWindows?: boolean; pose3d?: boolean; objects?: boolean }) {
  const store = useLiveStore();
  const { ref, size } = useCanvas();
  useEffect(() => {
    const canvas = ref.current;
    if (!canvas) return;
    let raf = 0;
    let latest = store.getFrame(camera);
    let lastAt = latest ? performance.now() : 0;
    const bandTrail = new Map<number, { rect: Rect4; at: number }>();
    const draw = () => {
      raf = 0;
      const ctx = canvas.getContext('2d');
      if (!ctx) return;
      const { w, h, dpr } = size.current;
      ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
      ctx.clearRect(0, 0, w, h);
      const placed: Placed[] = [];
      // Objects first, so tag outlines and their IDs stay on top. The store drops a result that is stale or whose detector is off.
      const found = objects ? store.getObjects(camera) : undefined;
      if (found && found.width > 0 && found.height > 0) drawObjects(ctx, found, containRect(w, h, found.width, found.height), { w, h }, placed);
      if (!latest || performance.now() - lastAt > 1500) return;
      const r = containRect(w, h, latest.width, latest.height);
      if (searchWindows) drawSearch(ctx, latest, r, bandTrail, performance.now());
      const stroke = cssVar(canvas, '--tag', '#b45309');
      const text = cssVar(canvas, '--on-tag', '#ffffff');
      if (pose3d) {
        const model = store.getState().status?.cameras.find((c) => c.id === camera)?.poseModel;
        if (usableModel(model, latest.width, latest.height)) drawPose3d(ctx, latest, model, r, cssVar(canvas, '--tag-3d', '#fbbf24'));
      }
      ctx.lineWidth = 2;
      ctx.lineJoin = 'round';
      ctx.font = '600 11px "Geist Mono", ui-monospace, monospace';
      ctx.textBaseline = 'middle';
      for (const t of latest.tags) {
        if (t.corners.length < 4) continue;
        ctx.strokeStyle = stroke;
        ctx.beginPath();
        t.corners.forEach(([x, y], i) => {
          const px = r.x + x * r.scale;
          const py = r.y + y * r.scale;
          if (i === 0) ctx.moveTo(px, py);
          else ctx.lineTo(px, py);
        });
        ctx.closePath();
        ctx.stroke();
        const label = showDistance && t.distanceM != null ? `ID ${t.id} · ${t.distanceM.toFixed(2)} m` : `ID ${t.id}`;
        const tw = ctx.measureText(label).width + 12;
        let top = Infinity;
        let left = Infinity;
        for (const [x, y] of t.corners) {
          top = Math.min(top, y);
          left = Math.min(left, x);
        }
        const lx = Math.max(2, Math.min(w - tw - 2, r.x + left * r.scale - 1));
        let ly = Math.max(2, r.y + top * r.scale - 22);
        // Two tags close together must not draw their labels over each other ("ID ID 32"): stack the later one below.
        for (let tries = 0; tries < 8 && placed.some((p) => Math.abs(p.y - ly) < 20 && lx < p.x + p.w + 2 && p.x < lx + tw + 2); tries++) ly += 20;
        ly = Math.min(ly, h - 20);
        placed.push({ x: lx, y: ly, w: tw });
        ctx.fillStyle = stroke;
        ctx.beginPath();
        ctx.roundRect(lx, ly, tw, 18, 4);
        ctx.fill();
        ctx.fillStyle = text;
        ctx.fillText(label, lx + 6, ly + 9.5);
      }
    };
    const schedule = () => {
      if (!raf) raf = requestAnimationFrame(draw);
    };
    const off = store.onFrame(camera, (f) => {
      latest = f;
      lastAt = performance.now();
      schedule();
    });
    const offObjects = objects ? store.onObjects(camera, schedule) : () => {};
    const clear = setInterval(schedule, 1000); // lets stale overlays disappear
    schedule();
    return () => {
      off();
      offObjects();
      clearInterval(clear);
      if (raf) cancelAnimationFrame(raf);
    };
  }, [store, camera, showDistance, searchWindows, pose3d, objects, ref, size]);
  return <canvas ref={ref} aria-hidden="true" data-overlay={pose3d ? '3d' : '2d'} data-objects={objects ? 'on' : 'off'} />;
}

export function CalibrationOverlay({ camera }: { camera: string }) {
  const store = useLiveStore();
  const { ref, size } = useCanvas();
  useEffect(() => {
    const canvas = ref.current;
    if (!canvas) return;
    let raf = 0;
    let unsub = () => {};
    const draw = () => {
      raf = 0;
      const ctx = canvas.getContext('2d');
      const s: CalibrationSession | undefined = store.getState().calibration[camera];
      if (!ctx) return;
      const { w, h, dpr } = size.current;
      ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
      ctx.clearRect(0, 0, w, h);
      const live = s?.live;
      const mode = s?.mode;
      if (!live || !live.boardFound || !mode) return;
      const r = containRect(w, h, mode.width, mode.height);
      ctx.fillStyle = live.steady ? cssVar(canvas, '--video-ok', '#4ade80') : '#ffffff';
      for (const [x, y] of live.corners) {
        ctx.beginPath();
        ctx.arc(r.x + x * r.scale, r.y + y * r.scale, 3, 0, Math.PI * 2);
        ctx.fill();
      }
    };
    const schedule = () => {
      if (!raf) raf = requestAnimationFrame(draw);
    };
    unsub = store.subscribe(schedule);
    schedule();
    return () => {
      unsub();
      if (raf) cancelAnimationFrame(raf);
    };
  }, [store, camera, ref, size]);
  return <canvas ref={ref} aria-hidden="true" />;
}
