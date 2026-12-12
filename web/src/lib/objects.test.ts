import { describe, expect, it } from 'vitest';
import type { DetectedObject, NpuStatus, ObjectDetectionStatus, ObjectsResult } from '../api/types';
import { containRect } from '../ui/Preview';
import { OBJECT_COLOURS, boxRect, drawObjects, fmtDistance, objectCaption, objectColour, objectState, objectsOf, objectsOn, toggleClass, type Placed } from './objects';

const obj = (o: Partial<DetectedObject>): DetectedObject => ({ classId: 0, label: 'algae', confidence: 0.91, trackId: 3, ageFrames: 10, box: [400, 300, 800, 600], clipped: false, yawDeg: 4, elevationDeg: -12, robot: [1.9, 0.1, 0.2], distanceM: 1.9, rangeStdM: 0.07, method: 'fused', field: null, ...o });
const result = (objects: DetectedObject[], width = 1600, height = 1200): ObjectsResult => ({ camera: 'c', seq: 1, captureUs: 0, captureServerUs: 0, timeSynced: false, width, height, inferenceMs: 17, latencyMs: 30, calibrated: true, objects });

/** Records what a canvas would be asked to draw. */
function recorder() {
  const rects: { x: number; y: number; w: number; h: number; stroke: string; width: number }[] = [];
  const texts: { text: string; x: number; y: number }[] = [];
  const chips: { x: number; y: number; w: number; h: number }[] = [];
  const ctx = {
    lineWidth: 1,
    strokeStyle: '',
    fillStyle: '',
    font: '',
    lineJoin: '',
    textBaseline: '',
    save() {},
    restore() {},
    setLineDash() {},
    beginPath() {},
    fill() {},
    measureText: (t: string) => ({ width: t.length * 7 }),
    strokeRect(x: number, y: number, w: number, h: number) {
      rects.push({ x, y, w, h, stroke: this.strokeStyle, width: this.lineWidth });
    },
    roundRect(x: number, y: number, w: number, h: number) {
      chips.push({ x, y, w, h });
    },
    fillText(text: string, x: number, y: number) {
      texts.push({ text, x, y });
    },
  };
  return { ctx: ctx as unknown as CanvasRenderingContext2D, rects, texts, chips };
}

describe('object overlay scaling', () => {
  it('scales a box by the same factor as the picture', () => {
    // 1600 × 1200 in an 800 × 600 element: exactly half, no bars
    const r = containRect(800, 600, 1600, 1200);
    expect(r).toMatchObject({ x: 0, y: 0, scale: 0.5 });
    expect(boxRect([400, 300, 800, 600], r)).toEqual({ x: 200, y: 150, w: 200, h: 150 });
  });

  it('offsets a box by the bars of a letterboxed picture (object-fit: contain)', () => {
    // a 4:3 picture in a 16:9 element: bars left and right
    const side = containRect(1280, 720, 1600, 1200);
    expect(side.scale).toBeCloseTo(0.6);
    expect(side.x).toBeCloseTo(160);
    expect(side.y).toBeCloseTo(0);
    const a = boxRect([0, 0, 1600, 1200], side);
    expect(a.x).toBeCloseTo(160);
    expect(a.w).toBeCloseTo(960);
    expect(a.h).toBeCloseTo(720);
    // a 16:9 picture in a square element: bars above and below
    const top = containRect(400, 400, 1280, 720);
    expect(top.scale).toBeCloseTo(0.3125);
    const b = boxRect([640, 360, 1280, 720], top);
    expect(b.x).toBeCloseTo(200);
    expect(b.y).toBeCloseTo(87.5 + 112.5);
    expect(b.w).toBeCloseTo(200);
    expect(b.h).toBeCloseTo(112.5);
  });

  it('uses the size the result was detected at, not the size of the preview stream', () => {
    // the result says 1600 × 1200 while the preview stream is scaled to 800 × 600: the box still lands on the object
    const r = containRect(400, 300, 1600, 1200);
    expect(boxRect([800, 600, 1600, 1200], r)).toEqual({ x: 200, y: 150, w: 200, h: 150 });
  });

  it('accepts corners in either order', () => {
    expect(boxRect([800, 600, 400, 300], { x: 10, y: 20, scale: 0.5 })).toEqual({ x: 210, y: 170, w: 200, h: 150 });
  });

  it('draws each box where the scaled picture puts it, with the caption above', () => {
    const { ctx, rects, texts, chips } = recorder();
    const r = containRect(1280, 720, 1600, 1200); // scale 0.6, 160 px bars
    drawObjects(ctx, result([obj({})]), r, { w: 1280, h: 720 });
    // halo, then the class colour, on the same rectangle
    expect(rects).toHaveLength(2);
    expect(rects[1]).toMatchObject({ x: 400.5, y: 180.5, w: 240, h: 180, stroke: OBJECT_COLOURS[0], width: 2 });
    expect(rects[0]).toMatchObject({ x: 400.5, y: 180.5, w: 240, h: 180, width: 4 });
    expect(texts).toEqual([{ text: 'algae 91% · 1.90 m', x: expect.any(Number), y: expect.any(Number) }]);
    expect(chips[0]!.y).toBeLessThan(180); // above the box
    expect(chips[0]!.x).toBeCloseTo(399.5);
  });

  it('keeps captions inside the view and off each other', () => {
    const { ctx, chips } = recorder();
    const placed: Placed[] = [];
    const same = obj({ box: [0, 0, 300, 200], label: 'coral', classId: 1, confidence: 0.5 });
    drawObjects(ctx, result([obj({ box: [0, 0, 300, 200] }), same, obj({ box: [1500, 1100, 1600, 1200], distanceM: null })]), containRect(800, 600, 1600, 1200), { w: 800, h: 600 }, placed);
    expect(chips).toHaveLength(3);
    for (const c of chips) {
      expect(c.x).toBeGreaterThanOrEqual(2);
      expect(c.x + c.w).toBeLessThanOrEqual(800 - 2);
      expect(c.y).toBeGreaterThanOrEqual(2);
      expect(c.y + c.h).toBeLessThanOrEqual(600);
    }
    // the two boxes at the top-left corner share a position: their captions are stacked, not overlaid
    const [a, b] = chips.filter((c) => c.x < 100);
    expect(Math.abs(a!.y - b!.y)).toBeGreaterThanOrEqual(20);
    expect(placed).toHaveLength(3);
  });

  it('skips objects without a usable box instead of throwing', () => {
    const { ctx, rects } = recorder();
    const broken = [obj({ box: [1, 2, 3] as unknown as DetectedObject['box'] }), obj({ box: [0, 0, NaN, 5] }), null as unknown as DetectedObject];
    expect(() => drawObjects(ctx, result(broken), { x: 0, y: 0, scale: 1 }, { w: 100, h: 100 })).not.toThrow();
    expect(rects).toHaveLength(0);
    expect(() => drawObjects(ctx, { ...result([]), objects: undefined as unknown as DetectedObject[] }, { x: 0, y: 0, scale: 1 }, { w: 100, h: 100 })).not.toThrow();
  });
});

describe('object labels and colours', () => {
  it('captions name the class, the confidence and the distance when there is one', () => {
    expect(objectCaption(obj({}))).toBe('algae 91% · 1.90 m');
    expect(objectCaption(obj({ distanceM: null }))).toBe('algae 91%');
    expect(objectCaption(obj({ label: '', classId: 7, confidence: 0.5, distanceM: null }))).toBe('class 7 50%');
    expect(fmtDistance({ distanceM: 2.314, rangeStdM: 0.14 })).toBe('2.31 m ± 0.14');
    expect(fmtDistance({ distanceM: 2.314, rangeStdM: null })).toBe('2.31 m');
    expect(fmtDistance({ distanceM: null, rangeStdM: null })).toBeNull();
  });

  it('a class keeps its colour, and no class colour is a tag overlay colour', () => {
    expect(objectColour(0)).toBe(objectColour(0));
    expect(objectColour(1)).not.toBe(objectColour(0));
    expect(objectColour(OBJECT_COLOURS.length)).toBe(objectColour(0));
    expect(objectColour(-1)).toBe(OBJECT_COLOURS.at(-1));
    expect(objectColour(NaN)).toBe(OBJECT_COLOURS[0]);
    // tag outline amber (light and dark), axis red / green / blue, search-window white
    for (const taken of ['#f59e0b', '#fbbf24', '#ef4444', '#22c55e', '#3b82f6', '#ffffff']) expect(OBJECT_COLOURS).not.toContain(taken);
  });

  it('class filter: ticking keeps a sorted list, unticking everything means all classes', () => {
    expect(toggleClass([], 2, true)).toEqual([2]);
    expect(toggleClass([2], 0, true)).toEqual([0, 2]);
    expect(toggleClass([0, 2], 2, true)).toEqual([0, 2]);
    expect(toggleClass([0, 2], 0, false)).toEqual([2]);
    expect(toggleClass([2], 2, false)).toEqual([]);
  });
});

const NPU: NpuStatus = { available: true, reason: null, worker: '/opt/orion/bin/orion-npu', library: '/opt/orion/lib/librknnrt.so', runtime: null, driver: null, cores: 3, loadPercent: null, mock: false };
const OD: ObjectDetectionStatus = { state: 'running', error: null, model: 'm', layout: 'yolov8', inputWidth: 640, inputHeight: 640, quantized: true, numClasses: 2, input: 'color', workers: 3, cores: [0, 1, 2], fps: 58, objects: 2, preprocessMs: 1, inferenceMs: 17, postprocessMs: 0.4, latencyMs: 30, latencyP99Ms: 40, counters: { results: 1, stale: 0, errors: 0, restarts: 0 }, warnings: [] };

describe('object detection state', () => {
  it('says why it is unavailable: the NPU first, then a missing model', () => {
    expect(objectState(undefined, NPU)).toMatchObject({ text: 'Not supported', tone: 'neutral' });
    expect(objectState(OD, NPU)).toEqual({ tone: 'ok', text: 'Running', detail: null });
    expect(objectState({ ...OD, state: 'off' }, NPU)).toMatchObject({ text: 'Off', tone: 'neutral' });
    expect(objectState({ ...OD, state: 'starting' }, NPU)).toMatchObject({ text: 'Starting' });
    expect(objectState({ ...OD, state: 'error', error: 'rknn_init failed (-6)' }, NPU)).toEqual({ tone: 'bad', text: 'Error', detail: 'rknn_init failed (-6)' });
    const down = { ...NPU, available: false, reason: 'librknnrt.so not found' };
    expect(objectState({ ...OD, state: 'unavailable', model: 'm' }, down, 'm')).toEqual({ tone: 'warn', text: 'Unavailable', detail: 'librknnrt.so not found' });
    expect(objectState({ ...OD, state: 'unavailable', model: null }, NPU, '')).toEqual({ tone: 'warn', text: 'Unavailable', detail: 'No model is selected.' });
    expect(objectState({ ...OD, state: 'unavailable', model: null }, undefined)).toMatchObject({ detail: 'No model is selected.' });
    // a state this dashboard does not know is shown as sent
    expect(objectState({ ...OD, state: 'paused' as ObjectDetectionStatus['state'] }, NPU)).toMatchObject({ text: 'paused', tone: 'neutral' });
  });

  it('treats a camera without the field as off, and fills defaults for a config without it', () => {
    expect(objectsOn(undefined)).toBe(false);
    expect(objectsOn({ ...OD, state: 'off' })).toBe(false);
    expect(objectsOn({ ...OD, state: 'error' })).toBe(true);
    expect(objectsOf({} as never)).toMatchObject({ enabled: false, model: '', confidence: 0.5, nms: 0.45, maxDetections: 20, maxFps: 0, parallelism: 0, color: 'auto', classes: [], solve: 'auto' });
  });
});
