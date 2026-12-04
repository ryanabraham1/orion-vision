import { useEffect, useState } from 'react';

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

export function navigate(page: Page, id?: string) {
  window.location.hash = href(page, id);
}

export function useRoute(): Route {
  const [route, setRoute] = useState<Route>(() => parseHash(window.location.hash));
  useEffect(() => {
    const f = () => setRoute(parseHash(window.location.hash));
    window.addEventListener('hashchange', f);
    return () => window.removeEventListener('hashchange', f);
  }, []);
  return route;
}
