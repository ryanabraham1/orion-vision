import { act, render, screen } from '@testing-library/react';
import { afterEach, beforeEach, describe, expect, it, vi } from 'vitest';
import { LiveProvider } from '../state/context';
import { LiveStore } from '../state/live';
import { FakeEventSource } from '../test/harness';
import { Preview, containRect } from './Preview';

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
