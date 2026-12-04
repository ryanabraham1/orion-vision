import { useEffect, useState, useSyncExternalStore } from 'react';

/**
 * Unsaved-changes guard. Pages with an edit form call `useUnsavedGuard(dirty)`. While any of them
 * is dirty, the browser asks before the tab is closed or reloaded (`beforeunload`), and in-app
 * navigation (sidebar links, camera tiles, back/forward) is held until the user decides.
 */

type Pending = { go: () => void };

const dirtyKeys = new Set<string>();
const listeners = new Set<() => void>();
let pending: Pending | null = null;
let seq = 0;

function emit() {
  for (const l of [...listeners]) l();
}

export function isDirty(): boolean {
  return dirtyKeys.size > 0;
}

export function useUnsavedGuard(dirty: boolean) {
  const [key] = useState(() => `guard-${++seq}`);
  useEffect(() => {
    if (!dirty) return;
    dirtyKeys.add(key);
    emit();
    return () => {
      dirtyKeys.delete(key);
      emit();
    };
  }, [dirty, key]);
}

/** Runs `go` now when nothing is unsaved, otherwise asks first (see `LeaveGuard`). */
export function requestLeave(go: () => void) {
  if (!isDirty()) {
    go();
    return;
  }
  pending = { go };
  emit();
}

export function confirmLeave() {
  const p = pending;
  pending = null;
  dirtyKeys.clear(); // the page that held the edits is about to go away
  emit();
  p?.go();
}

export function cancelLeave() {
  pending = null;
  emit();
}

export function usePendingLeave(): boolean {
  return useSyncExternalStore(
    (cb) => {
      listeners.add(cb);
      return () => listeners.delete(cb);
    },
    () => pending !== null,
    () => false,
  );
}

/** Test helper. */
export function resetGuard() {
  dirtyKeys.clear();
  pending = null;
  emit();
}

/** Tab close / reload. Mounted once by the app shell. */
export function useBeforeUnloadGuard() {
  useEffect(() => {
    const onBeforeUnload = (e: BeforeUnloadEvent) => {
      if (!isDirty()) return;
      e.preventDefault();
      e.returnValue = ''; // legacy browsers need a value; the text itself is never shown
    };
    window.addEventListener('beforeunload', onBeforeUnload);
    return () => window.removeEventListener('beforeunload', onBeforeUnload);
  }, []);
}
