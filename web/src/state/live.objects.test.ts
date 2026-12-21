import { afterEach, beforeEach, describe, expect, it, vi } from 'vitest';
import type { ObjectsResult } from '../api/types';
import { MockDaemon } from '../../mock/daemon';
import { FakeEventSource, installFakeApi } from '../test/harness';
import { LiveStore, OBJECTS_STALE_MS } from './live';

const FRONT = 'usb-0:1.2';
const REAR = 'usb-0:1.3';

function boot(before?: (d: MockDaemon) => void) {
  FakeEventSource.instances = [];
  const daemon = new MockDaemon();
  before?.(daemon);
  installFakeApi(daemon);
  const store = new LiveStore(FakeEventSource as unknown as typeof EventSource);
  store.start();
  const es = FakeEventSource.latest;
  es.open();
  /** Advances the daemon and the browser clock together; `keep` chooses which events reach the page. */
  const pump = (ms: number, keep: (event: string) => boolean = () => true) => {
    vi.advanceTimersByTime(ms);
    for (const e of daemon.tick(daemon.now + ms)) if (keep(e.event)) es.emit(e.event, e.data);
  };
  const put = (camera: string, patch: unknown) => daemon.handle({ method: 'PUT', path: `/api/v1/cameras/${encodeURIComponent(camera)}/config`, query: new URLSearchParams(), body: patch });
  return { daemon, store, es, pump, put };
}

describe('objects events in the live store', () => {
  beforeEach(() => {
    vi.useFakeTimers();
    vi.setSystemTime(new Date('2026-03-01T12:00:00Z'));
  });
  afterEach(() => {
    vi.useRealTimers();
    vi.unstubAllGlobals();
  });

  it('keeps the latest result of each camera and tells that camera’s listeners', () => {
    const { store, pump, put } = boot();
    const front: (ObjectsResult | undefined)[] = [];
    const rear: (ObjectsResult | undefined)[] = [];
    store.onObjects(FRONT, (r) => front.push(r));
    store.onObjects(REAR, (r) => rear.push(r));
    expect(store.getObjects(FRONT)).toBeUndefined();
    pump(1500);
    const first = store.getObjects(FRONT)!;
    expect(first.camera).toBe(FRONT);
    expect(first.objects.length).toBeGreaterThan(0);
    expect(first.objects[0]).toMatchObject({ label: expect.any(String), box: expect.any(Array) });
    expect(front.at(-1)).toBe(first);
    expect(store.getObjects(REAR)).toBeUndefined(); // object detection is off on the rear camera
    expect(rear).toEqual([]);
    pump(300);
    const second = store.getObjects(FRONT)!;
    expect(second).not.toBe(first);
    expect(second.seq).toBeGreaterThan(first.seq);
    // a second camera gets its own entry
    put(REAR, { objectDetection: { enabled: true, model: 'notes-640-640-yolov8n' } });
    pump(2000);
    expect(store.getObjects(REAR)?.camera).toBe(REAR);
    expect(store.getObjects(FRONT)?.camera).toBe(FRONT);
    expect(rear.length).toBeGreaterThan(0);
  });

  it('results do not go through React state', () => {
    const { store, pump } = boot();
    pump(1500);
    let renders = 0;
    const off = store.subscribe(() => renders++);
    const es = FakeEventSource.latest;
    es.emit('objects', { ...store.getObjects(FRONT)!, seq: 9999 });
    expect(store.getObjects(FRONT)!.seq).toBe(9999);
    expect(renders).toBe(0);
    off();
  });

  it('drops the result when the camera’s object detection is switched off', () => {
    const { store, pump, put } = boot();
    const seen: (ObjectsResult | undefined)[] = [];
    store.onObjects(FRONT, (r) => seen.push(r));
    pump(1500);
    expect(store.getObjects(FRONT)).toBeDefined();
    put(FRONT, { objectDetection: { enabled: false } });
    pump(300);
    expect(store.getObjects(FRONT)).toBeUndefined();
    expect(seen.at(-1)).toBeUndefined(); // listeners are told, so the overlay and the list clear at once
  });

  it('drops the result when the detector becomes unavailable or fails', () => {
    for (const mode of ['unavailable', 'error'] as const) {
      const { daemon, store, pump } = boot();
      pump(1500);
      expect(store.getObjects(FRONT)).toBeDefined();
      daemon.npuMode = mode;
      pump(300);
      expect(store.getObjects(FRONT)).toBeUndefined();
    }
  });

  it('drops a result that is a few seconds old when nothing newer arrives', () => {
    const { store, pump } = boot();
    const seen: (ObjectsResult | undefined)[] = [];
    store.onObjects(FRONT, (r) => seen.push(r));
    pump(1500);
    const held = store.getObjects(FRONT);
    expect(held).toBeDefined();
    const noObjects = (e: string) => e !== 'objects';
    pump(OBJECTS_STALE_MS - 500, noObjects); // status still arrives, the detector still says "running"
    expect(store.getObjects(FRONT)).toBe(held);
    expect(seen.at(-1)).toBe(held);
    pump(1000, noObjects);
    expect(store.getObjects(FRONT)).toBeUndefined();
    expect(seen.at(-1)).toBeUndefined();
    // and it comes back with the next result
    pump(300);
    expect(store.getObjects(FRONT)).toBeDefined();
  });

  it('does not hand out a stale result even before the next status arrives', () => {
    const { store, pump } = boot();
    pump(1500);
    expect(store.getObjects(FRONT)).toBeDefined();
    vi.advanceTimersByTime(OBJECTS_STALE_MS + 1); // the event stream went quiet altogether
    expect(store.getObjects(FRONT)).toBeUndefined();
  });

  it('ignores malformed events and results for a camera that reports no object detection', () => {
    const { store, es, pump } = boot((d) => {
      d.objectsSupported = false; // an older daemon: no objectDetection in the status, no objects events
    });
    pump(1500);
    expect(store.getObjects(FRONT)).toBeUndefined();
    expect(() => es.emit('objects', {})).not.toThrow();
    expect(() => es.emit('objects', { camera: 5, objects: 'x' })).not.toThrow();
    expect(() => es.emit('objects', 'not json')).not.toThrow();
    expect(store.getObjects('5')).toBeUndefined();
    // a stray result is kept only until the status says this camera has no object detection
    es.emit('objects', { camera: FRONT, seq: 1, width: 1600, height: 1200, objects: [] });
    pump(300);
    expect(store.getObjects(FRONT)).toBeUndefined();
  });
});
