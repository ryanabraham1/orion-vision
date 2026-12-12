// Object detection on the NPU: defaults, ranges, wording and the overlay geometry. See docs/OBJECT_DETECTION.md.
import type { CameraConfig, DetectedObject, NpuStatus, ObjectColor, ObjectDetectionConfig, ObjectDetectionStatus, ObjectSolve, ObjectsResult } from '../api/types';
import { fmtNum } from './format';

/** oriond's defaults (docs/API.md ObjectDetectionConfig). */
export const OBJECT_DEFAULTS: ObjectDetectionConfig = { enabled: false, model: '', confidence: 0.5, nms: 0.45, maxDetections: 20, maxFps: 0, parallelism: 0, color: 'auto', classes: [], solve: 'auto' };

export const OBJECT_RANGES = {
  confidence: { min: 0.01, max: 1, step: 0.01 },
  nms: { min: 0, max: 1, step: 0.01 },
  maxDetections: { min: 1, max: 64 },
  maxFps: { min: 0, max: 1000 },
  parallelism: { min: 0, max: 3 },
} as const;

/** The camera's object-detection settings with every field present (a daemon may omit ones it added later). */
export function objectsOf(config: CameraConfig): ObjectDetectionConfig {
  return { ...OBJECT_DEFAULTS, ...config.objectDetection };
}

export const COLOR_OPTIONS: { value: ObjectColor; label: string; hint: string }[] = [
  { value: 'auto', label: 'Auto', hint: 'Colour when the camera mode has colour (MJPEG, YUYV, UYVY, NV12), gray for GREY modes.' },
  { value: 'color', label: 'Colour', hint: 'The frame is decoded again in colour. Costs a few milliseconds on an A55 core, not on the tag pipeline.' },
  { value: 'gray', label: 'Gray', hint: 'The grayscale frame the tag detector already decoded, copied to all three channels. No extra decode.' },
];

export const SOLVE_OPTIONS: { value: ObjectSolve; label: string; hint: string }[] = [
  { value: 'auto', label: 'Auto', hint: 'Uses the ground plane and the known size together when both are valid, otherwise the one that is.' },
  { value: 'ground', label: 'Ground plane', hint: "Intersects the ray to the object's centre with its height above the floor. Accurate when the camera looks down at the object." },
  { value: 'size', label: 'Known size', hint: "Distance from the object's real size and how large it appears. Works at any height; about 6 % of the distance at best." },
  { value: 'off', label: 'Off', hint: 'No position is solved: only bearings are published.' },
];

export const PARALLEL_OPTIONS: { value: string; label: string }[] = [
  { value: '0', label: 'Auto' },
  { value: '1', label: '1' },
  { value: '2', label: '2' },
  { value: '3', label: '3' },
];

/** The settings under "Advanced": counted and reset against the defaults like the other advanced sections. */
export const OBJECT_ADVANCED_KEYS = ['maxDetections', 'maxFps', 'parallelism', 'color', 'solve'] as const;
export type ObjectAdvancedKey = (typeof OBJECT_ADVANCED_KEYS)[number];

export type Tone = 'ok' | 'warn' | 'bad' | 'neutral';

const METHOD_LABEL: Record<string, string> = { fused: 'Ground plane + size', ground: 'Ground plane', size: 'Known size', floor: 'Floor contact' };

/** How a position was solved, in words. Unknown strings (a newer daemon) are shown raw. */
export function methodLabel(m: string | null | undefined): string | null {
  if (!m) return null;
  return METHOD_LABEL[m] ?? m;
}

export const INPUT_LABEL: Record<string, string> = { color: 'Colour', gray: 'Gray' };

/**
 * The state of object detection on a camera in words, and why when it is not running. `unavailable` covers two cases
 * (no usable NPU, no model selected); `configuredModel` (the saved setting) tells them apart when the status alone does not.
 */
export function objectState(od: ObjectDetectionStatus | undefined, npu: NpuStatus | undefined, configuredModel?: string): { tone: Tone; text: string; detail: string | null } {
  if (!od) return { tone: 'neutral', text: 'Not supported', detail: null };
  switch (od.state) {
    case 'off':
      return { tone: 'neutral', text: 'Off', detail: null };
    case 'starting':
      return { tone: 'neutral', text: 'Starting', detail: 'Loading the model.' };
    case 'running':
      return { tone: 'ok', text: 'Running', detail: null };
    case 'error':
      return { tone: 'bad', text: 'Error', detail: od.error ?? 'The model could not be loaded.' };
    case 'unavailable': {
      const noModel = configuredModel !== undefined ? configuredModel === '' : !od.model;
      const detail = npu && !npu.available ? (npu.reason ?? 'No usable NPU was found.') : noModel ? 'No model is selected.' : (od.error ?? npu?.reason ?? null);
      return { tone: 'warn', text: 'Unavailable', detail };
    }
    default:
      return { tone: 'neutral', text: od.state, detail: od.error };
  }
}

/** True when the camera has object detection switched on (whatever state it is in). */
export function objectsOn(od: ObjectDetectionStatus | undefined): od is ObjectDetectionStatus {
  return !!od && od.state !== 'off';
}

export function fmtPercent(v: number | null | undefined): string {
  return v == null || !Number.isFinite(v) ? '—' : `${Math.round(v * 100)}%`;
}

/** "2.31 m ± 0.14" (the ± part only when the daemon sent a standard deviation). */
export function fmtDistance(o: Pick<DetectedObject, 'distanceM' | 'rangeStdM'>): string | null {
  if (o.distanceM == null || !Number.isFinite(o.distanceM)) return null;
  return o.rangeStdM != null && Number.isFinite(o.rangeStdM) ? `${fmtNum(o.distanceM, 2)} m ± ${fmtNum(o.rangeStdM, 2)}` : `${fmtNum(o.distanceM, 2)} m`;
}

// ---------- overlay ----------

/**
 * One colour per class, assigned by class id so a class keeps its colour from frame to frame and between cameras. Light
 * tints that read on a dark or bright picture under a dark halo; none is the amber of the tag outlines, the red / green / blue
 * of the 3D axes, the white of the search windows or the sky blue of the map hints. The label always names the class too.
 */
export const OBJECT_COLOURS = ['#c4b5fd', '#bef264', '#f9a8d4', '#5eead4'] as const;
/** Text on a class colour. */
export const ON_OBJECT_COLOUR = '#0a0a0a';

export function objectColour(classId: number): string {
  const n = OBJECT_COLOURS.length;
  const i = Number.isFinite(classId) ? ((Math.trunc(classId) % n) + n) % n : 0;
  return OBJECT_COLOURS[i]!;
}

export type ViewRect = { x: number; y: number; scale: number };
export type BoxRect = { x: number; y: number; w: number; h: number };

const isBox = (b: unknown): b is [number, number, number, number] => Array.isArray(b) && b.length === 4 && b.every((v) => typeof v === 'number' && Number.isFinite(v));

/**
 * A bounding box (x1, y1, x2, y2 in image pixels) in the preview's CSS pixels. `r` is where the picture sits inside the
 * element (`containRect`: scaled, and offset when letterboxed), exactly as for the tag outlines.
 */
export function boxRect(box: readonly [number, number, number, number], r: ViewRect): BoxRect {
  const x1 = Math.min(box[0], box[2]);
  const y1 = Math.min(box[1], box[3]);
  return { x: r.x + x1 * r.scale, y: r.y + y1 * r.scale, w: Math.abs(box[2] - box[0]) * r.scale, h: Math.abs(box[3] - box[1]) * r.scale };
}

/** "algae 91% · 1.90 m": label, confidence and, when a position was solved, the distance. */
export function objectCaption(o: DetectedObject): string {
  const base = `${o.label || `class ${o.classId}`} ${fmtPercent(o.confidence)}`;
  return o.distanceM != null && Number.isFinite(o.distanceM) ? `${base} · ${o.distanceM.toFixed(2)} m` : base;
}

export type Placed = { x: number; y: number; w: number };

/**
 * Draws every object of a result: a 2 px box in the class colour over a dark halo, and a caption chip above it (inside the
 * top edge when there is no room above). `placed` holds the chips already on the canvas so captions never cover each other.
 */
export function drawObjects(ctx: CanvasRenderingContext2D, result: ObjectsResult, r: ViewRect, view: { w: number; h: number }, placed: Placed[] = []) {
  const list = Array.isArray(result.objects) ? result.objects.filter((o) => o && isBox(o.box)) : [];
  ctx.save();
  ctx.lineJoin = 'miter';
  ctx.setLineDash([]);
  ctx.font = '600 11px "Geist Mono", ui-monospace, monospace';
  ctx.textBaseline = 'middle';
  // weakest first, so the most confident box and caption end up on top
  for (const o of [...list].sort((a, b) => a.confidence - b.confidence)) {
    const b = boxRect(o.box, r);
    const x = Math.round(b.x) + 0.5;
    const y = Math.round(b.y) + 0.5;
    const w = Math.max(1, Math.round(b.w));
    const h = Math.max(1, Math.round(b.h));
    const colour = objectColour(o.classId);
    ctx.lineWidth = 4;
    ctx.strokeStyle = 'rgba(0, 0, 0, 0.55)';
    ctx.strokeRect(x, y, w, h);
    ctx.lineWidth = 2;
    ctx.strokeStyle = colour;
    ctx.strokeRect(x, y, w, h);
    const text = objectCaption(o);
    const tw = ctx.measureText(text).width + 12;
    const lx = Math.max(2, Math.min(view.w - tw - 2, x - 1));
    let ly = y - 21 >= 2 ? y - 21 : y + 3;
    for (let tries = 0; tries < 8 && placed.some((p) => Math.abs(p.y - ly) < 20 && lx < p.x + p.w + 2 && p.x < lx + tw + 2); tries++) ly += 20;
    ly = Math.max(2, Math.min(ly, view.h - 20));
    placed.push({ x: lx, y: ly, w: tw });
    ctx.fillStyle = colour;
    ctx.beginPath();
    ctx.roundRect(lx, ly, tw, 18, 4);
    ctx.fill();
    ctx.fillStyle = ON_OBJECT_COLOUR;
    ctx.fillText(text, lx + 6, ly + 9.5);
  }
  ctx.restore();
}

/** Ticked class ids as a sorted list; ticking nothing means "every class". */
export function toggleClass(classes: number[], id: number, on: boolean): number[] {
  const set = new Set(classes);
  if (on) set.add(id);
  else set.delete(id);
  return [...set].sort((a, b) => a - b);
}
