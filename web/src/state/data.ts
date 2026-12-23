import { useEffect, useMemo, useRef } from 'react';
import { ApiError, api } from '../api/client';
import type { Camera } from '../api/types';
import { useAsync } from '../lib/hooks';
import { useLive } from './context';

/** GET /cameras (config, modes, controls, device) merged with the live per-camera status from SSE. */
export function useCameras() {
  const liveStatus = useLive((s) => s.status);
  const a = useAsync((signal) => api.cameras({ signal }), 'cameras');
  const liveIds = liveStatus ? liveStatus.cameras.map((c) => c.id).sort().join(',') : null;
  const loadedIds = a.data ? a.data.map((c) => c.id).sort().join(',') : null;
  const { reload } = a;
  const lastReloadFor = useRef<string | null>(null);
  useEffect(() => {
    // A camera appeared or disappeared since the list was loaded: fetch it again (once per change).
    if (liveIds !== null && loadedIds !== null && liveIds !== loadedIds && lastReloadFor.current !== liveIds) {
      lastReloadFor.current = liveIds;
      reload();
    }
  }, [liveIds, loadedIds, reload]);

  // The daemon knows a camera's modes and controls only once it is open. One that was not streaming when
  // the list was loaded and is now (just set up, plugged in later, enabled) is loaded again.
  const started = (a.data ?? []).some((c) => !c.status.streaming && liveStatus?.cameras.some((s) => s.id === c.id && s.streaming));
  useEffect(() => {
    if (started) reload();
  }, [started, reload]);

  // The list failed to load (coprocessor restarting, or the request timed out in the browser's
  // connection queue) but the live event stream is delivering status, so the daemon is reachable:
  // load it again by itself instead of leaving "Cannot reach the coprocessor" up until the user
  // presses Try again. Backs off 1, 2, 4 ... 10 s; counts from zero after a success.
  const live = liveStatus !== null && liveStatus !== undefined;
  const transient = a.error instanceof ApiError && a.error.status === 0;
  const retries = useRef(0);
  useEffect(() => {
    if (a.data && !a.error) retries.current = 0;
  }, [a.data, a.error]);
  useEffect(() => {
    // Also when an older list is still shown: a reload after a camera appeared can fail the same
    // way, and the change-triggered reload above fires only once per change.
    if (!transient || a.loading || !live) return;
    const t = setTimeout(reload, Math.min(10_000, 1000 * 2 ** retries.current));
    retries.current += 1;
    return () => clearTimeout(t);
  }, [transient, a.data, a.loading, live, reload]);

  const cameras = useMemo<Camera[] | undefined>(() => {
    if (!a.data) return undefined;
    return a.data.map((c) => {
      const live = liveStatus?.cameras.find((s) => s.id === c.id);
      return live ? { ...c, status: live } : c;
    });
  }, [a.data, liveStatus]);

  return { ...a, cameras };
}

export function useSettings() {
  return useAsync((signal) => api.settings({ signal }), 'settings');
}
