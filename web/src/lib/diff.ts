export type Json = null | boolean | number | string | Json[] | { [k: string]: Json };

export function deepEqual(a: unknown, b: unknown): boolean {
  if (Object.is(a, b)) return true;
  if (typeof a !== typeof b || a === null || b === null || typeof a !== 'object') return false;
  if (Array.isArray(a) !== Array.isArray(b)) return false;
  if (Array.isArray(a) && Array.isArray(b)) return a.length === b.length && a.every((v, i) => deepEqual(v, b[i]));
  const ao = a as Record<string, unknown>;
  const bo = b as Record<string, unknown>;
  const ka = Object.keys(ao);
  if (ka.length !== Object.keys(bo).length) return false;
  return ka.every((k) => k in bo && deepEqual(ao[k], bo[k]));
}

/** Minimal patch turning `base` into `next` (objects recurse, arrays/scalars replace). */
export function diffPatch(base: unknown, next: unknown): Record<string, unknown> | undefined {
  if (!next || typeof next !== 'object' || Array.isArray(next)) return undefined;
  const out: Record<string, unknown> = {};
  const b = (base && typeof base === 'object' ? base : {}) as Record<string, unknown>;
  for (const [k, v] of Object.entries(next as Record<string, unknown>)) {
    if (deepEqual(b[k], v)) continue;
    if (v && typeof v === 'object' && !Array.isArray(v) && b[k] && typeof b[k] === 'object' && !Array.isArray(b[k])) {
      const sub = diffPatch(b[k], v);
      if (sub && Object.keys(sub).length > 0) out[k] = sub;
    } else {
      out[k] = v;
    }
  }
  return out;
}

export function setPath<T>(obj: T, path: string[], value: unknown): T {
  if (path.length === 0) return value as T;
  const [head, ...rest] = path as [string, ...string[]];
  const src = (obj ?? {}) as Record<string, unknown>;
  return { ...src, [head]: setPath(src[head], rest, value) } as T;
}

const isObject = (v: unknown): v is Record<string, unknown> => !!v && typeof v === 'object' && !Array.isArray(v);

/** The changes that turned `from` into `edited`, made to `onto` instead (objects recurse, arrays/scalars replace). */
export function rebase<T>(from: T, edited: T, onto: T): T {
  if (deepEqual(from, edited)) return onto;
  if (!isObject(from) || !isObject(edited) || !isObject(onto)) return edited;
  const out: Record<string, unknown> = { ...onto };
  for (const k of Object.keys(edited)) if (!deepEqual(from[k], edited[k])) out[k] = rebase(from[k], edited[k], out[k]);
  return out as T;
}
