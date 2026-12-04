import { createContext, useContext, useEffect, useMemo, useState, useSyncExternalStore, type ReactNode } from 'react';
import { LiveStore, type LiveState } from './live';
import type { FrameResult } from '../api/types';

const Ctx = createContext<LiveStore | null>(null);

export function LiveProvider({ store, children }: { store?: LiveStore; children: ReactNode }) {
  const s = useMemo(() => store ?? new LiveStore(), [store]);
  useEffect(() => {
    s.start();
    return () => s.stop();
  }, [s]);
  return <Ctx.Provider value={s}>{children}</Ctx.Provider>;
}

export function useLiveStore(): LiveStore {
  const s = useContext(Ctx);
  if (!s) throw new Error('LiveProvider missing');
  return s;
}

export function useLive<T>(selector: (s: LiveState) => T): T {
  const store = useLiveStore();
  return useSyncExternalStore(
    store.subscribe,
    () => selector(store.getState()),
    () => selector(store.getState()),
  );
}

/** Latest frame result of a camera, re-rendered at most `hz` times per second. */
export function useThrottledFrame(camera: string | undefined, hz = 5): FrameResult | undefined {
  const store = useLiveStore();
  const [held, setHeld] = useState<FrameResult | undefined>(() => (camera ? store.getFrame(camera) : undefined));
  useEffect(() => {
    if (!camera) return;
    let last = 0;
    let timer: ReturnType<typeof setTimeout> | null = null;
    let pending: FrameResult | undefined;
    const flush = () => {
      timer = null;
      last = performance.now();
      setHeld(pending);
    };
    const off = store.onFrame(camera, (f) => {
      pending = f;
      const since = performance.now() - last;
      if (since >= 1000 / hz) flush();
      else if (!timer) timer = setTimeout(flush, 1000 / hz - since);
    });
    const cur = store.getFrame(camera);
    if (cur) {
      pending = cur;
      flush();
    }
    return () => {
      off();
      if (timer) clearTimeout(timer);
    };
  }, [store, camera, hz]);
  return held && held.camera === camera ? held : undefined;
}

export type LatestPose = { pose: NonNullable<FrameResult['robotPose']>; camera: string; at: number };

/** Most recent valid robot pose over all cameras; becomes null when none arrived for `staleMs`. */
export function useLatestPose(hz = 5, staleMs = 2000): LatestPose | null {
  const store = useLiveStore();
  const [held, setHeld] = useState<LatestPose | null>(null);
  useEffect(() => {
    let last = 0;
    let timer: ReturnType<typeof setTimeout> | null = null;
    let pending: LatestPose | null = null;
    const flush = () => {
      timer = null;
      last = performance.now();
      setHeld(pending);
    };
    const off = store.onAnyFrame((f) => {
      if (!f.robotPose) return;
      pending = { pose: f.robotPose, camera: f.camera, at: performance.now() };
      const since = performance.now() - last;
      if (since >= 1000 / hz) flush();
      else if (!timer) timer = setTimeout(flush, 1000 / hz - since);
    });
    const expire = setInterval(() => {
      setHeld((h) => (h && performance.now() - h.at > staleMs ? null : h));
    }, 500);
    return () => {
      off();
      clearInterval(expire);
      if (timer) clearTimeout(timer);
    };
  }, [store, hz, staleMs]);
  return held;
}
