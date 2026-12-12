import { useSyncExternalStore } from 'react';

/** Tag overlay in the live previews: outlines only, or with each tag's pose drawn as a cube and axes. */
export type OverlayMode = '2d' | '3d';

const KEY = 'orion.preview.tagOverlay';
let mode: OverlayMode | null = null;
const listeners = new Set<() => void>();

function stored(): OverlayMode {
  try {
    return window.localStorage.getItem(KEY) === '3d' ? '3d' : '2d';
  } catch {
    return '2d'; // storage blocked (private window, policy): just the default
  }
}

export function getOverlayMode(): OverlayMode {
  if (mode === null) mode = stored();
  return mode;
}

/** Applies to every preview on the page and is remembered in this browser. */
export function setOverlayMode(m: OverlayMode) {
  mode = m;
  try {
    window.localStorage.setItem(KEY, m);
  } catch {
    /* not remembered, still applied */
  }
  for (const l of [...listeners]) l();
}

function subscribe(cb: () => void) {
  listeners.add(cb);
  return () => listeners.delete(cb);
}

export function useOverlayMode(): OverlayMode {
  return useSyncExternalStore(subscribe, getOverlayMode, getOverlayMode);
}

/** Tests: forget the cached value so the next read comes from storage again. */
export function resetOverlayModeCache() {
  mode = null;
  objects = null;
}

// ---- object boxes: on / off, beside the 2D / 3D tag switch ----

const OBJ_KEY = 'orion.preview.objectOverlay';
let objects: boolean | null = null;

function storedObjects(): boolean {
  try {
    return window.localStorage.getItem(OBJ_KEY) !== '0'; // on unless switched off
  } catch {
    return true;
  }
}

export function getObjectOverlay(): boolean {
  if (objects === null) objects = storedObjects();
  return objects;
}

/** Applies to every preview on the page and is remembered in this browser. */
export function setObjectOverlay(on: boolean) {
  objects = on;
  try {
    window.localStorage.setItem(OBJ_KEY, on ? '1' : '0');
  } catch {
    /* not remembered, still applied */
  }
  for (const l of [...listeners]) l();
}

/** Whether detected objects are drawn on the previews. */
export function useObjectOverlay(): boolean {
  return useSyncExternalStore(subscribe, getObjectOverlay, getObjectOverlay);
}
