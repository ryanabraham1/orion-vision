import { api } from '../api/client';
import type { RecordingState } from '../api/types';
import { useAction, useNow } from '../lib/hooks';
import { useLive, useLiveStore } from './context';

/** Camera nickname lookup from the live status (falls back to the id). */
export function useCameraNames(): (id: string) => string {
  const cams = useLive((s) => s.status?.cameras);
  return (id) => cams?.find((c) => c.id === id)?.nickname || id;
}

/** Read-only view of the recording state with a ticking elapsed time; cheap enough for the app shell. */
export function useRecordingTimer(): { rec: RecordingState | null; elapsed: number } {
  const rec = useLive((s) => s.recording);
  const at = useLive((s) => s.recordingAt);
  const now = useNow(250, !!rec?.active);
  const elapsed = rec?.active ? rec.durationS + Math.max(0, (now - at) / 1000) : (rec?.durationS ?? 0);
  return { rec, elapsed };
}

export function useRecording() {
  const store = useLiveStore();
  const rec = useLive((s) => s.recording);
  const at = useLive((s) => s.recordingAt);
  const now = useNow(100, !!rec?.active);
  const [start, startState] = useAction(async (label?: string, cameras?: string[]) => {
    const r = await api.startRecording(label, cameras);
    store.setRecording(r);
    return r;
  });
  const [stop, stopState] = useAction(async () => {
    const r = await api.stopRecording();
    store.setRecording(r);
    return r;
  });
  // Server reports whole-second-ish durations at 1 Hz; interpolate between events.
  const elapsed = rec?.active ? rec.durationS + Math.max(0, (now - at) / 1000) : (rec?.durationS ?? 0);
  return {
    rec: rec as RecordingState | null,
    elapsed,
    start,
    stop,
    pending: startState.pending || stopState.pending,
    error: startState.error ?? stopState.error,
    clearError: () => {
      startState.clear();
      stopState.clear();
    },
  };
}

export function triggerText(t: RecordingState['trigger']): string {
  switch (t) {
    case 'auto':
      return 'Started automatically when the robot was enabled';
    case 'nt':
      return 'Started by robot code';
    case 'manual':
      return 'Started from the dashboard';
    default:
      return '';
  }
}
