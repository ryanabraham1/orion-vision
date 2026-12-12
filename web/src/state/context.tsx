import { createContext, useContext, useEffect, useMemo, useState, useSyncExternalStore, type ReactNode } from 'react';
import { LiveStore, type LiveState } from './live';
import { useNow } from '../lib/hooks';
import type { FrameResult, ObjectsResult } from '../api/types';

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

/**
 * Latest object-detection result of a camera, re-rendered at most `hz` times per second. Becomes undefined when the
 * store drops the result (detection turned off, nothing new for a few seconds).
 */
export function useThrottledObjects(camera: string | undefined, hz = 5): ObjectsResult | undefined {
  const store = useLiveStore();
  const [held, setHeld] = useState<ObjectsResult | undefined>(() => (camera ? store.getObjects(camera) : undefined));
  useEffect(() => {
    if (!camera) return;
    let last = 0;
    let timer: ReturnType<typeof setTimeout> | null = null;
    let pending: ObjectsResult | undefined;
    const flush = () => {
      timer = null;
      last = performance.now();
      setHeld(pending);
    };
    const off = store.onObjects(camera, (r) => {
      pending = r;
      const since = performance.now() - last;
      if (r === undefined || since >= 1000 / hz) {
        if (timer) clearTimeout(timer);
        flush(); // a dropped result clears the list at once
      } else if (!timer) timer = setTimeout(flush, 1000 / hz - since);
    });
    pending = store.getObjects(camera);
    flush();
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

/** True while the daemon is unreachable after having been seen (or while retrying a first connection that failed). */
export function isOffline(s: LiveState): boolean {
  const c = s.connection;
  return c.state === 'reconnecting' || (c.state === 'connecting' && c.everLive);
}

/** Cheap flag for components that only need to grey things out or disable daemon actions (no ticking). */
export function useOffline(): boolean {
  return useLive(isOffline);
}

/** "Stale · last update 12 s ago", counting up once a second while the connection is down. */
export function staleText(agoS: number | null): string {
  if (agoS == null) return 'Stale · no data received yet';
  if (agoS < 60) return `Stale · last update ${agoS} s ago`;
  const m = Math.floor(agoS / 60);
  return agoS < 3600 ? `Stale · last update ${m} min ${agoS % 60} s ago` : `Stale · last update ${Math.floor(agoS / 3600)} h ${m % 60} min ago`;
}

export function useStale(): { stale: boolean; agoS: number | null; text: string } {
  const stale = useLive(isOffline);
  const at = useLive((s) => s.lastUpdateAt);
  const now = useNow(1000, stale);
  const agoS = at > 0 ? Math.max(0, Math.round((now - at) / 1000)) : null;
  return { stale, agoS, text: staleText(agoS) };
}
