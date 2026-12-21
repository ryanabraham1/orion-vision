import { act, fireEvent, render, screen } from '@testing-library/react';
import { afterEach, beforeEach, describe, expect, it, vi } from 'vitest';
import type { FrameResult, PoseModel, ServerEvent } from '../api/types';
import fixture from '../lib/__fixtures__/pose3d-frame.json';
import { resetOverlayModeCache } from '../lib/overlayMode';
import { LiveProvider } from '../state/context';
import { LiveStore } from '../state/live';
import { FakeEventSource } from '../test/harness';
import { Preview, containRect, drawPose3d } from './Preview';

// IntersectionObserver double the test can flip.
let setIntersecting: (v: boolean) => void = () => {};
class IO {
  constructor(private cb: IntersectionObserverCallback) {
    setIntersecting = (v) => act(() => this.cb([{ isIntersecting: v } as IntersectionObserverEntry], this as unknown as IntersectionObserver));
  }
  observe() {}
  unobserve() {}
  disconnect() {}
}

const setHidden = (hidden: boolean) => {
  Object.defineProperty(document, 'visibilityState', { configurable: true, get: () => (hidden ? 'hidden' : 'visible') });
  act(() => void document.dispatchEvent(new Event('visibilitychange')));
};

function mount(streaming = true) {
  const store = new LiveStore(FakeEventSource as unknown as typeof EventSource);
  return render(
    <LiveProvider store={store}>
      <Preview camera="usb-0:1.2" streaming={streaming} scale={2} fps={15} />
    </LiveProvider>,
  );
}
const img = () => screen.getByTestId('preview-usb-0:1.2') as HTMLImageElement;

describe('MJPEG preview', () => {
  beforeEach(() => vi.stubGlobal('IntersectionObserver', IO));
  afterEach(() => {
    vi.unstubAllGlobals();
    setHidden(false);
  });

  it('opens the stream only while visible and closes it when scrolled away or the tab is hidden', () => {
    mount();
    // not intersecting yet: no connection
    setIntersecting(false);
    expect(img().dataset.streaming).toBe('false');
    expect(img().src).toMatch(/^data:image\/gif/);
    setIntersecting(true);
    expect(img().dataset.streaming).toBe('true');
    expect(img().src).toContain('/api/v1/cameras/usb-0%3A1.2/stream.mjpg');
    expect(img().src).toContain('overlay=0'); // the dashboard draws its own overlay
    const first = img().src;
    setHidden(true);
    expect(img().src).toMatch(/^data:image\/gif/); // browser aborts the request
    setHidden(false);
    expect(img().src).toContain('stream.mjpg');
    expect(img().src).not.toBe(first); // fresh connection (new nonce), not a stale one
    setIntersecting(false);
    expect(img().src).toMatch(/^data:image\/gif/);
  });

  it('cancels the stream when the preview unmounts (tab switch), not when the element is collected', () => {
    const r = mount();
    setIntersecting(true);
    const el = img();
    expect(el.src).toContain('stream.mjpg');
    r.unmount();
    // Removed from the page AND pointed away from the stream, so the browser aborts the request now.
    expect(el.isConnected).toBe(false);
    expect(el.src).toMatch(/^data:image\/gif/);
  });

  it('a preview mounted again (leave the page and come back) asks for a new connection, not the old address', () => {
    const a = mount();
    setIntersecting(true);
    const first = img().src;
    a.unmount();
    mount();
    setIntersecting(true);
    expect(img().src).toContain('stream.mjpg');
    expect(img().src).not.toBe(first);
  });

  it('never opens a stream for a camera that is not streaming and says why', () => {
    mount(false);
    setIntersecting(true);
    expect(img().src).toMatch(/^data:image\/gif/);
    expect(screen.getByText('Camera not streaming')).toBeInTheDocument();
  });

  it('retries with a new connection after a stream error', () => {
    vi.useFakeTimers();
    try {
      mount();
      setIntersecting(true);
      const first = img().src;
      act(() => void img().dispatchEvent(new Event('error')));
      expect(screen.getByText(/Preview unavailable/)).toBeInTheDocument();
      act(() => void vi.advanceTimersByTime(1100));
      expect(img().src).toContain('stream.mjpg');
      expect(img().src).not.toBe(first);
    } finally {
      vi.useRealTimers();
    }
  });

  it('maps image coordinates into a letterboxed element', () => {
    const r = containRect(800, 400, 1600, 1200);
    expect(r.scale).toBeCloseTo(1 / 3, 5);
    expect(r.w).toBeCloseTo(533.33, 1);
    expect(r.x).toBeCloseTo(133.33, 1);
    expect(r.y).toBe(0);
  });
});

describe('3D tag overlay switch', () => {
  const CAM = 'usb-0:1.2';
  beforeEach(() => {
    vi.stubGlobal('IntersectionObserver', IO);
    window.localStorage.clear();
    resetOverlayModeCache();
  });
  afterEach(() => {
    vi.unstubAllGlobals();
    vi.restoreAllMocks();
    window.localStorage.clear();
    resetOverlayModeCache();
  });

  function mountWith(poseModel: PoseModel | null | 'absent', streaming = true) {
    const store = new LiveStore(FakeEventSource as unknown as typeof EventSource);
    const r = render(
      <LiveProvider store={store}>
        <Preview camera={CAM} streaming={streaming} scale={2} fps={15} />
      </LiveProvider>,
    );
    const cam: Record<string, unknown> = { id: CAM, nickname: 'front', connected: true, streaming, calibrated: poseModel !== null };
    if (poseModel !== 'absent') cam.poseModel = poseModel;
    act(() => store.handle({ event: 'status', data: { cameras: [cam], recording: null } } as unknown as ServerEvent));
    return r;
  }
  const button = (name: '2D' | '3D') => screen.getByRole('button', { name });
  const canvas = (c: HTMLElement) => c.querySelector('canvas') as HTMLCanvasElement;
  const model = fixture.poseModel as PoseModel;

  it('starts in 2D; 3D is remembered for this browser and applies after a reload', () => {
    const a = mountWith(model);
    expect(screen.getByRole('group', { name: 'Tag overlay' })).toBeInTheDocument();
    expect(button('2D')).toHaveAttribute('aria-pressed', 'true');
    expect(canvas(a.container).dataset.overlay).toBe('2d');
    fireEvent.click(button('3D'));
    expect(button('3D')).toHaveAttribute('aria-pressed', 'true');
    expect(canvas(a.container).dataset.overlay).toBe('3d');
    expect(window.localStorage.getItem('orion.preview.tagOverlay')).toBe('3d');
    expect(screen.queryByText(/3D needs/)).toBeNull(); // calibrated: nothing to explain
    a.unmount();
    resetOverlayModeCache(); // as after a page reload
    const b = mountWith(model);
    expect(button('3D')).toHaveAttribute('aria-pressed', 'true');
    expect(canvas(b.container).dataset.overlay).toBe('3d');
  });

  it('without a calibration for the mode keeps the 2D overlay and says 3D needs one', () => {
    mountWith(null);
    expect(screen.queryByText(/3D needs/)).toBeNull(); // only once 3D is asked for
    fireEvent.click(button('3D'));
    expect(screen.getByText('3D needs a calibration for this resolution')).toBeInTheDocument();
    fireEvent.click(button('2D'));
    expect(screen.queryByText(/3D needs/)).toBeNull();
  });

  it('an older daemon (no poseModel in its status) falls back to 2D and says why', () => {
    mountWith('absent');
    fireEvent.click(button('3D'));
    expect(screen.getByText('3D needs a newer coprocessor version')).toBeInTheDocument();
  });

  it('still works when the browser refuses storage (private window, blocked site data)', () => {
    vi.spyOn(Storage.prototype, 'getItem').mockImplementation(() => {
      throw new DOMException('denied', 'SecurityError');
    });
    vi.spyOn(Storage.prototype, 'setItem').mockImplementation(() => {
      throw new DOMException('denied', 'SecurityError');
    });
    const r = mountWith(model);
    expect(button('2D')).toHaveAttribute('aria-pressed', 'true');
    fireEvent.click(button('3D'));
    expect(canvas(r.container).dataset.overlay).toBe('3d');
  });

  it('is not offered when the camera is not streaming', () => {
    mountWith(model, false);
    expect(screen.queryByRole('group', { name: 'Tag overlay' })).toBeNull();
  });
});

describe('3D tag overlay drawing', () => {
  /** Records strokes as (alpha, dash, colour, points) so the drawing can be checked without a real canvas. */
  function recorder() {
    const strokes: { alpha: number; dashed: boolean; colour: string; pts: [number, number][] }[] = [];
    let path: [number, number][] = [];
    let dash: number[] = [];
    const ctx = {
      globalAlpha: 1,
      strokeStyle: '',
      lineWidth: 1,
      lineJoin: 'miter',
      lineCap: 'butt',
      save() {},
      restore() {},
      setLineDash(d: number[]) {
        dash = d;
      },
      beginPath() {
        path = [];
      },
      moveTo(x: number, y: number) {
        path.push([x, y]);
      },
      lineTo(x: number, y: number) {
        path.push([x, y]);
      },
      stroke() {
        if (ctx.strokeStyle !== 'rgba(0, 0, 0, 0.5)') strokes.push({ alpha: ctx.globalAlpha, dashed: dash.length > 0, colour: String(ctx.strokeStyle), pts: [...path] });
      },
    };
    return { ctx: ctx as unknown as CanvasRenderingContext2D, strokes };
  }
  const frame = fixture.frame as unknown as FrameResult;
  const model = fixture.poseModel as PoseModel;

  it('draws a cube and RGB axes per posed tag, ambiguous ones dimmed and dashed, in element coordinates', () => {
    const { ctx, strokes } = recorder();
    const r = { x: 10, y: 20, scale: 0.5 };
    drawPose3d(ctx, frame, model, r, '#fbbf24');
    const posed = frame.tags.filter((t) => t.cameraToTag);
    const ambiguous = posed.filter((t) => (t.ambiguity ?? 0) > model.maxAmbiguity).length;
    expect(ambiguous).toBeGreaterThan(0);
    for (const c of ['#ef4444', '#22c55e', '#3b82f6']) expect(strokes.filter((s) => s.colour === c)).toHaveLength(posed.length);
    expect(strokes.filter((s) => s.colour === '#fbbf24').length).toBeGreaterThanOrEqual(12 * posed.length);
    const dimmed = strokes.filter((s) => s.colour === '#ef4444' && s.alpha < 1 && s.dashed);
    expect(dimmed).toHaveLength(ambiguous);
    // Every x axis starts at its tag's centre (about the mean of the detected corners), mapped into the element.
    const starts = strokes.filter((s) => s.colour === '#ef4444').map((s) => s.pts[0]!);
    for (const t of posed) {
      const [cx, cy] = t.corners.reduce(([sx, sy], [x, y]) => [sx + x / 4, sy + y / 4], [0, 0]);
      const near = starts.some(([x, y]) => Math.hypot(x - (r.x + cx * r.scale), y - (r.y + cy * r.scale)) < 2);
      expect(near, `tag ${t.id}`).toBe(true);
    }
  });

  it('draws nothing for tags without a pose', () => {
    const { ctx, strokes } = recorder();
    drawPose3d(ctx, { ...frame, tags: frame.tags.map((t) => ({ ...t, cameraToTag: null })) }, model, { x: 0, y: 0, scale: 1 }, '#fbbf24');
    expect(strokes).toHaveLength(0);
  });
});
