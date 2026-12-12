import jpeg from 'jpeg-js';

// Synthetic camera scene shared by the MJPEG stream and the `frame` events, so the dashboard's
// overlay lines up with the picture exactly like it does with the real daemon.

export const SRC_W = 1600;
export const SRC_H = 1200;
export const LOOP_FRAMES = 150; // 10 s at 15 fps
export const PREVIEW_W = 640;
export const PREVIEW_H = 480;

export type Pt = [number, number];
export type SceneTag = { id: number; corners: [Pt, Pt, Pt, Pt]; distanceM: number };

const TAGS = [
  { id: 7, cx: 0.28, cy: 0.42, size: 0.15, phase: 0, skew: -0.06, dist: 2.31 },
  { id: 8, cx: 0.55, cy: 0.38, size: 0.11, phase: 1.3, skew: 0.04, dist: 3.74 },
  { id: 4, cx: 0.78, cy: 0.5, size: 0.075, phase: 2.6, skew: 0.09, dist: 5.2 },
];

/** Tags visible in a camera at loop position `i` (0..LOOP_FRAMES). `offset` makes the rear camera different. */
export function sceneTags(i: number, offset = 0): SceneTag[] {
  const t = (i / LOOP_FRAMES) * Math.PI * 2;
  const out: SceneTag[] = [];
  TAGS.forEach((g, k) => {
    if (offset && k === 1) return;
    const cx = (g.cx + 0.04 * Math.sin(t + g.phase + offset)) * SRC_W;
    const cy = (g.cy + 0.03 * Math.cos(t * 2 + g.phase)) * SRC_H;
    const s = g.size * SRC_W * (1 + 0.05 * Math.sin(t + k));
    const sk = g.skew * s * Math.sin(t + k);
    out.push({
      id: g.id + offset,
      distanceM: g.dist + 0.2 * Math.sin(t + k),
      corners: [
        [cx - s / 2, cy - s / 2 + sk],
        [cx + s / 2, cy - s / 2 - sk],
        [cx + s / 2, cy + s / 2 - sk],
        [cx - s / 2, cy + s / 2 + sk],
      ],
    });
  });
  return out;
}

export type SceneObject = { classId: number; trackId: number; box: [number, number, number, number]; clipped: boolean; distanceM: number; confidence: number };

// Things for the object detector: a ball (class 0), a short tube (class 1) and a second ball that drifts in and out at the
// right edge (so it is clipped for part of the loop and gone for the rest). They sit below the tags.
const OBJECTS = [
  { classId: 0, track: 3, cx: 0.24, sway: 0.05, cy: 0.8, size: 0.12, aspect: 1, phase: 0.4, dist: 1.9, conf: 0.91 },
  { classId: 1, track: 5, cx: 0.6, sway: 0.06, cy: 0.85, size: 0.17, aspect: 0.36, phase: 2.1, dist: 2.6, conf: 0.84 },
  { classId: 0, track: 8, cx: 0.99, sway: 0.09, cy: 0.71, size: 0.08, aspect: 1, phase: 4.0, dist: 3.8, conf: 0.67 },
];

/** Objects visible in a camera at loop position `i`, boxes in source pixels (clamped to the image). The rear camera (`offset`) has no tube. */
export function sceneObjects(i: number, offset = 0): SceneObject[] {
  const t = (i / LOOP_FRAMES) * Math.PI * 2;
  const out: SceneObject[] = [];
  OBJECTS.forEach((g, k) => {
    if (offset && k === 1) return;
    const cx = (g.cx + g.sway * Math.sin(t + g.phase + offset)) * SRC_W;
    const cy = (g.cy + 0.015 * Math.cos(t * 2 + g.phase)) * SRC_H;
    const w = g.size * SRC_W * (1 + 0.04 * Math.sin(t + k));
    const h = w * g.aspect;
    const x1 = Math.max(0, cx - w / 2);
    const y1 = Math.max(0, cy - h / 2);
    const x2 = Math.min(SRC_W, cx + w / 2);
    const y2 = Math.min(SRC_H, cy + h / 2);
    if (x2 - x1 < 0.3 * w || y2 - y1 < 0.3 * h) return; // mostly outside the picture: not detected
    const clipped = x1 <= 0 || y1 <= 0 || x2 >= SRC_W || y2 >= SRC_H;
    out.push({ classId: g.classId, trackId: g.track + offset, box: [x1, y1, x2, y2], clipped, distanceM: g.dist + 0.15 * Math.sin(t + k), confidence: Math.max(0.05, g.conf + 0.04 * Math.sin(t * 3 + k) - (clipped ? 0.12 : 0)) });
  });
  return out;
}

/** The unclipped ellipse of a scene object in preview pixels (the picture shows the whole thing sliding past the edge). */
function drawObjects(buf: Uint8Array, w: number, h: number, i: number, offset: number, k: number) {
  const t = (i / LOOP_FRAMES) * Math.PI * 2;
  OBJECTS.forEach((g, n) => {
    if (offset && n === 1) return;
    const cx = (g.cx + g.sway * Math.sin(t + g.phase + offset)) * SRC_W * k;
    const cy = (g.cy + 0.015 * Math.cos(t * 2 + g.phase)) * SRC_H * k;
    const rx = (g.size * SRC_W * (1 + 0.04 * Math.sin(t + n)) * k) / 2;
    const ry = rx * g.aspect;
    fillEllipse(buf, w, h, cx, cy, rx, ry, 40);
    fillEllipse(buf, w, h, cx, cy, Math.max(1, rx - 2), Math.max(1, ry - 2), g.classId === 0 ? 176 : 226);
    if (g.classId === 0) fillEllipse(buf, w, h, cx - rx * 0.3, cy - ry * 0.3, rx * 0.28, ry * 0.28, 214); // a highlight: reads as a ball
  });
}

function fillEllipse(buf: Uint8Array, w: number, h: number, cx: number, cy: number, rx: number, ry: number, v: number) {
  for (let y = Math.max(0, Math.floor(cy - ry)); y <= Math.min(h - 1, Math.ceil(cy + ry)); y++) {
    const dy = (y - cy) / ry;
    if (dy * dy > 1) continue;
    const half = rx * Math.sqrt(1 - dy * dy);
    for (let x = Math.max(0, Math.ceil(cx - half)); x <= Math.min(w - 1, Math.floor(cx + half)); x++) buf[y * w + x] = v;
  }
}

function fillQuad(buf: Uint8Array, w: number, h: number, q: Pt[], v: number) {
  let minY = Infinity;
  let maxY = -Infinity;
  for (const p of q) {
    minY = Math.min(minY, p[1]);
    maxY = Math.max(maxY, p[1]);
  }
  for (let y = Math.max(0, Math.floor(minY)); y <= Math.min(h - 1, Math.ceil(maxY)); y++) {
    let xl = Infinity;
    let xr = -Infinity;
    for (let k = 0; k < q.length; k++) {
      const a = q[k]!;
      const b = q[(k + 1) % q.length]!;
      if ((a[1] <= y && b[1] > y) || (b[1] <= y && a[1] > y)) {
        const x = a[0] + ((y - a[1]) / (b[1] - a[1])) * (b[0] - a[0]);
        xl = Math.min(xl, x);
        xr = Math.max(xr, x);
      }
    }
    for (let x = Math.max(0, Math.ceil(xl)); x <= Math.min(w - 1, Math.floor(xr)); x++) buf[y * w + x] = v;
  }
}

function lerp(a: Pt, b: Pt, t: number): Pt {
  return [a[0] + (b[0] - a[0]) * t, a[1] + (b[1] - a[1]) * t];
}

function drawTag(buf: Uint8Array, w: number, h: number, tag: SceneTag, k: number) {
  const [c0, c1, c2, c3] = tag.corners.map((p) => [p[0] * k, p[1] * k] as Pt) as [Pt, Pt, Pt, Pt];
  fillQuad(buf, w, h, [c0, c1, c2, c3], 12);
  const N = 6;
  for (let j = 1; j < N - 1; j++) {
    for (let i = 1; i < N - 1; i++) {
      const bit = ((tag.id * 2654435761 + i * 40503 + j * 9973) >>> 7) & 1;
      const at = (u: number, v: number) => lerp(lerp(c0, c1, u / N), lerp(c3, c2, u / N), v / N);
      fillQuad(buf, w, h, [at(i, j), at(i + 1, j), at(i + 1, j + 1), at(i, j + 1)], bit ? 235 : 12);
    }
  }
}

const cache = new Map<string, Buffer>();

/** JPEG for loop position `i` of a camera (gray, 640×480), cached. */
export function previewJpeg(i: number, offset = 0): Buffer {
  const key = `${offset}:${i % LOOP_FRAMES}`;
  const hit = cache.get(key);
  if (hit) return hit;
  const w = PREVIEW_W;
  const h = PREVIEW_H;
  const gray = new Uint8Array(w * h);
  for (let y = 0; y < h; y++) {
    for (let x = 0; x < w; x++) gray[y * w + x] = 70 + Math.round(60 * (x / w) * (1 - y / h)) + ((x * 7 + y * 13) % 5);
  }
  drawObjects(gray, w, h, i % LOOP_FRAMES, offset, w / SRC_W);
  for (const t of sceneTags(i % LOOP_FRAMES, offset)) drawTag(gray, w, h, t, w / SRC_W);
  const rgba = Buffer.alloc(w * h * 4);
  for (let p = 0; p < w * h; p++) {
    const g = gray[p]!;
    rgba[p * 4] = g;
    rgba[p * 4 + 1] = g;
    rgba[p * 4 + 2] = g;
    rgba[p * 4 + 3] = 255;
  }
  const out = jpeg.encode({ data: rgba, width: w, height: h }, 70).data;
  cache.set(key, out);
  return out;
}

/** Calibration-board-like picture for the calibration preview (checker grid that sways). */
export function boardJpeg(i: number): Buffer {
  const key = `board:${i % LOOP_FRAMES}`;
  const hit = cache.get(key);
  if (hit) return hit;
  const w = PREVIEW_W;
  const h = PREVIEW_H;
  const gray = new Uint8Array(w * h).fill(90);
  const t = (i / LOOP_FRAMES) * Math.PI * 2;
  const cx = w * (0.5 + 0.06 * Math.sin(t));
  const cy = h * (0.5 + 0.04 * Math.cos(t));
  const rows = 11;
  const cols = 8;
  const sq = 28;
  const ang = 0.12 * Math.sin(t);
  const ca = Math.cos(ang);
  const sa = Math.sin(ang);
  const P = (u: number, v: number): Pt => {
    const x = (u - cols / 2) * sq;
    const y = (v - rows / 2) * sq;
    return [cx + x * ca - y * sa, cy + x * sa + y * ca];
  };
  for (let v = 0; v < rows; v++)
    for (let u = 0; u < cols; u++)
      fillQuad(gray, w, h, [P(u, v), P(u + 1, v), P(u + 1, v + 1), P(u, v + 1)], (u + v) % 2 ? 235 : 20);
  const rgba = Buffer.alloc(w * h * 4);
  for (let p = 0; p < w * h; p++) {
    const g = gray[p]!;
    rgba[p * 4] = g;
    rgba[p * 4 + 1] = g;
    rgba[p * 4 + 2] = g;
    rgba[p * 4 + 3] = 255;
  }
  const out = jpeg.encode({ data: rgba, width: w, height: h }, 70).data;
  cache.set(key, out);
  return out;
}

export function boardCorners(i: number): Pt[] {
  const t = (i / LOOP_FRAMES) * Math.PI * 2;
  const k = SRC_W / PREVIEW_W;
  const cx = PREVIEW_W * (0.5 + 0.06 * Math.sin(t));
  const cy = PREVIEW_H * (0.5 + 0.04 * Math.cos(t));
  const ang = 0.12 * Math.sin(t);
  const out: Pt[] = [];
  for (let v = 1; v < 11; v++)
    for (let u = 1; u < 8; u++) {
      const x = (u - 4) * 28;
      const y = (v - 5.5) * 28;
      out.push([(cx + x * Math.cos(ang) - y * Math.sin(ang)) * k, (cy + x * Math.sin(ang) + y * Math.cos(ang)) * k]);
    }
  return out;
}
