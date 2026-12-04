import { useEffect, useMemo, useRef } from 'react';
import { api } from '../api/client';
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
