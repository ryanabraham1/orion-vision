import { useCallback, useEffect, useRef, useState, type ReactNode } from 'react';
import { urls } from '../api/client';
import type { CalibrationSession } from '../api/types';
import { useDocumentVisible } from '../lib/hooks';
import { isOffline, useLive, useLiveStore } from '../state/context';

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
  className?: string;
  label?: string;
  overlay?: 'tags' | 'calibration' | 'none';
  /** Show the tag labels with distance. */
  tagDistance?: boolean;
  children?: ReactNode;
};

/**
 * Live MJPEG preview. The multipart stream is expensive on the Pi, so the connection exists only
 * while the element is on screen, the tab is visible and the camera is streaming; otherwise the
 * <img> is pointed at a 1×1 gif, which makes the browser cancel the request.
 */
export function Preview({ camera, streaming, offlineReason, scale = 2, fps = 15, className = '', label, overlay = 'tags', tagDistance = false, children }: PreviewProps) {
  const [box, inView] = useInView<HTMLDivElement>();
  const docVisible = useDocumentVisible();
  const store = useLiveStore();
  const offline = useLive(isOffline);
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
  const want = inView && docVisible && streaming && !offline;
  const [nonce, setNonce] = useState(0);
  const [phase, setPhase] = useState<'idle' | 'loading' | 'live' | 'error'>('idle');

  // A fresh connection (new nonce) each time we go from "not wanted" to "wanted".
  const wasWanted = useRef(false);
  useEffect(() => {
    if (want && !wasWanted.current) {
      setNonce((n) => n + 1);
      setPhase('loading');
    }
    if (!want) setPhase('idle');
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

  const src = want && phase !== 'idle' ? urls.stream(camera, { overlay: false, scale, fps, nonce }) : BLANK;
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
  } else if (phase === 'error') {
    message = <strong>Preview unavailable, retrying…</strong>;
  } else if (phase === 'loading') {
    message = <span>Waiting for video…</span>;
  }

  return (
    <div ref={box} className={`video ${offline ? 'frozen' : ''} ${className}`}>
      {offline && frozen && <img src={frozen} alt="" aria-hidden="true" draggable={false} className="freeze" />}
      <img ref={imgRef} src={src} alt="" aria-hidden="true" draggable={false} onLoad={want ? onLoad : undefined} onError={want ? () => setPhase('error') : undefined} style={{ visibility: phase === 'live' && streaming && !offline ? 'visible' : 'hidden' }} data-testid={`preview-${camera}`} data-streaming={want ? 'true' : 'false'} />
      {streaming && !offline && overlay === 'tags' && <TagOverlay camera={camera} showDistance={tagDistance} />}
      {streaming && !offline && overlay === 'calibration' && <CalibrationOverlay camera={camera} />}
      {message && <div className="msg" role="status">{message}</div>}
      {label && streaming && !offline && <div className="corner tl">{label}</div>}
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

export function TagOverlay({ camera, showDistance }: { camera: string; showDistance: boolean }) {
  const store = useLiveStore();
  const { ref, size } = useCanvas();
  useEffect(() => {
    const canvas = ref.current;
    if (!canvas) return;
    let raf = 0;
    let latest = store.getFrame(camera);
    let lastAt = latest ? performance.now() : 0;
    const draw = () => {
      raf = 0;
      const ctx = canvas.getContext('2d');
      if (!ctx) return;
      const { w, h, dpr } = size.current;
      ctx.setTransform(dpr, 0, 0, dpr, 0, 0);
      ctx.clearRect(0, 0, w, h);
      if (!latest || performance.now() - lastAt > 1500) return;
      const r = containRect(w, h, latest.width, latest.height);
      const stroke = cssVar(canvas, '--tag', '#b45309');
      const text = cssVar(canvas, '--on-tag', '#ffffff');
      ctx.lineWidth = 2;
      ctx.lineJoin = 'round';
      ctx.font = '600 11px "Geist Mono", ui-monospace, monospace';
      ctx.textBaseline = 'middle';
      const placed: { x: number; y: number; w: number }[] = [];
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
    const clear = setInterval(schedule, 1000); // lets stale overlays disappear
    schedule();
    return () => {
      off();
      clearInterval(clear);
      if (raf) cancelAnimationFrame(raf);
    };
  }, [store, camera, showDistance, ref, size]);
  return <canvas ref={ref} aria-hidden="true" />;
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
