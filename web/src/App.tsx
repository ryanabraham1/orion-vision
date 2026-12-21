import { lazy, Suspense, useEffect, useRef } from 'react';
import { ConnectionBanner, LeaveGuard, Sidebar } from './Layout';
import { useRoute } from './lib/route';
import { useMedia } from './lib/hooks';
import { LiveProvider, useOffline } from './state/context';
import type { LiveStore } from './state/live';
import { ErrorBoundary } from './ui/ErrorBoundary';
import { Loading } from './ui/primitives';
import { VersionReload } from './ui/VersionReload';
import { ToastProvider } from './ui/Toasts';
import Overview from './pages/Overview';
import Cameras from './pages/Cameras';

const CalibrationPage = lazy(() => import('./pages/Calibration'));
const Recordings = lazy(() => import('./pages/Recordings'));
const SettingsPage = lazy(() => import('./pages/Settings'));

function Shell() {
  const route = useRoute();
  const mainRef = useRef<HTMLElement>(null);
  const key = `${route.page}/${route.id ?? ''}`;
  const shownKey = useRef(key);
  const offline = useOffline();
  const phone = useMedia('(max-width: 899px)');
  useEffect(() => {
    // Move focus to the page on route changes so keyboard and screen reader users land on the new content.
    // The first render keeps focus on <body>, so the first Tab reaches the skip link (comparing keys, not a
    // "first run" flag, also survives React StrictMode running effects twice in development).
    if (shownKey.current === key) return;
    shownKey.current = key;
    mainRef.current?.focus({ preventScroll: true });
    window.scrollTo(0, 0);
  }, [key]);
  return (
    <>
      <a className="skip-link" href="#main" onClick={(e) => { e.preventDefault(); mainRef.current?.focus(); }}>
        Skip to content
      </a>
      <LeaveGuard />
      <div className="shell" data-stale={offline || undefined}>
        <Sidebar page={route.page} />
        <div className="content">
          {!phone && <ConnectionBanner />}
          <main id="main" ref={mainRef} tabIndex={-1} className="main" style={{ outline: 'none' }}>
            <div className="main-inner">
              <VersionReload />
              <ErrorBoundary key={route.page + (route.id ?? '')}>
                <Suspense fallback={<Loading />}>
                  {route.page === 'overview' && <Overview />}
                  {route.page === 'cameras' && <Cameras routeId={route.id} />}
                  {route.page === 'calibration' && <CalibrationPage routeId={route.id} />}
                  {route.page === 'recordings' && <Recordings />}
                  {route.page === 'settings' && <SettingsPage />}
                </Suspense>
              </ErrorBoundary>
            </div>
          </main>
          {/* bottom dock: on phones the disconnected banner sits just above the unsaved-changes bar, never over the page heading */}
          <div className="dock">
            {phone && <ConnectionBanner />}
            <div id="dirty-slot" className="dirty-slot" />
          </div>
        </div>
      </div>
    </>
  );
}

export default function App({ store }: { store?: LiveStore }) {
  return (
    <ToastProvider>
      <LiveProvider store={store}>
        <Shell />
      </LiveProvider>
    </ToastProvider>
  );
}
