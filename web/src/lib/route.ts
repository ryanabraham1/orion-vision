import { useEffect, useState } from 'react';
import { isDirty, requestLeave } from './guard';

export type Page = 'overview' | 'cameras' | 'calibration' | 'recordings' | 'settings';
export type Route = { page: Page; id?: string };

export const PAGES: Page[] = ['overview', 'cameras', 'calibration', 'recordings', 'settings'];

/** Hash routing works from any base path (the daemon serves the SPA from "/"). */
export function parseHash(hash: string): Route {
  const path = hash.replace(/^#\/?/, '').split('?')[0] ?? '';
  const [p, id] = path.split('/');
  const page = (PAGES as string[]).includes(p ?? '') ? (p as Page) : 'overview';
  return { page, id: id ? decode(id) : undefined };
}

/** A typed or cut-off address can hold a bare "%", which decodeURIComponent throws on. */
function decode(s: string): string {
  try {
    return decodeURIComponent(s);
  } catch {
    return s;
  }
}

export function href(page: Page, id?: string, query?: Record<string, string>): string {
  const q = query && Object.keys(query).length ? `?${new URLSearchParams(query).toString()}` : '';
  if (page === 'overview') return `#/${q}`;
  return `#/${page}${id ? `/${encodeURIComponent(id)}` : ''}${q}`;
}

/** A `?name=value` parameter of the current hash (page-local state such as the open tab). */
export function hashParam(name: string): string | undefined {
  const q = window.location.hash.split('?')[1];
  return q ? (new URLSearchParams(q).get(name) ?? undefined) : undefined;
}

/**
 * The open tab of a page, kept in the address (`#/settings?tab=device`) so a reload, the back button after a
 * "leave without saving?" prompt, or a shared link lands on the same tab. Changing tabs replaces the address
 * (no history entry per click) and never counts as leaving the page.
 */
export function useHashTab<T extends string>(ids: readonly T[], fallback: T): [T, (t: T) => void] {
  const read = (): T => {
    const v = hashParam('tab');
    return v && (ids as readonly string[]).includes(v) ? (v as T) : fallback;
  };
  const [tab, setTab] = useState<T>(read);
  useEffect(() => {
    const f = () => setTab(read());
    window.addEventListener('hashchange', f);
    return () => window.removeEventListener('hashchange', f);
    // eslint-disable-next-line react-hooks/exhaustive-deps
  }, []);
  const set = (t: T) => {
    setTab(t);
    const [path, q] = window.location.hash.split('?');
    const params = new URLSearchParams(q ?? '');
    if (t === fallback) params.delete('tab');
    else params.set('tab', t);
    const qs = params.toString();
    history.replaceState(history.state, '', `${path || '#/'}${qs ? `?${qs}` : ''}`);
  };
  return [tab, set];
}

export function sameRoute(a: string, b: string): boolean {
  const x = parseHash(a);
  const y = parseHash(b);
  return x.page === y.page && x.id === y.id;
}

/** Goes to a page; asks first when something on the current page is unsaved. */
export function navigate(page: Page, id?: string, query?: Record<string, string>) {
  const target = href(page, id, query);
  if (isDirty() && !sameRoute(window.location.hash, target)) {
    requestLeave(() => {
      window.location.hash = target;
    });
  } else {
    window.location.hash = target;
  }
}

export function useRoute(): Route {
  const [route, setRoute] = useState<Route>(() => parseHash(window.location.hash));
  useEffect(() => {
    let shown = window.location.hash;
    const f = () => {
      const next = window.location.hash;
      if (next === shown) return;
      if (isDirty() && !sameRoute(shown, next)) {
        // Back/forward or a typed address: put the old address back and ask first.
        history.replaceState(history.state, '', shown || '#/');
        requestLeave(() => {
          shown = next;
          history.replaceState(history.state, '', next);
          setRoute(parseHash(next));
        });
        return;
      }
      shown = next;
      setRoute(parseHash(next));
    };
    window.addEventListener('hashchange', f);
    return () => window.removeEventListener('hashchange', f);
  }, []);
  return route;
}
