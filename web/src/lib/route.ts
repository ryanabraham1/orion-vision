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
  return { page, id: id ? decodeURIComponent(id) : undefined };
}

export function href(page: Page, id?: string): string {
  if (page === 'overview') return '#/';
  return `#/${page}${id ? `/${encodeURIComponent(id)}` : ''}`;
}

export function sameRoute(a: string, b: string): boolean {
  const x = parseHash(a);
  const y = parseHash(b);
  return x.page === y.page && x.id === y.id;
}

/** Goes to a page; asks first when something on the current page is unsaved. */
export function navigate(page: Page, id?: string) {
  const target = href(page, id);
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
