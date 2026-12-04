import { lazy, Suspense, useEffect, useRef } from 'react';
import { ConnectionBanner, Sidebar } from './Layout';
import { useRoute } from './lib/route';
import { LiveProvider } from './state/context';
import type { LiveStore } from './state/live';
import { ErrorBoundary } from './ui/ErrorBoundary';
import { Loading } from './ui/primitives';
import { ToastProvider } from './ui/Toasts';
import Overview from './pages/Overview';
import Cameras from './pages/Cameras';

const CalibrationPage = lazy(() => import('./pages/Calibration'));
const Recordings = lazy(() => import('./pages/Recordings'));
const SettingsPage = lazy(() => import('./pages/Settings'));

function Shell() {
  const route = useRoute();
  const mainRef = useRef<HTMLElement>(null);
  const first = useRef(true);
  useEffect(() => {
    // Move focus to the page on navigation so keyboard and screen reader users land on the new content.
    if (first.current) {
      first.current = false;
      return;
    }
    mainRef.current?.focus({ preventScroll: true });
    window.scrollTo(0, 0);
  }, [route.page, route.id]);
  return (
    <>
      <a className="skip-link" href="#main" onClick={(e) => { e.preventDefault(); mainRef.current?.focus(); }}>
        Skip to content
      </a>
      <ConnectionBanner />
      <div className="shell">
        <Sidebar page={route.page} />
        <main id="main" ref={mainRef} tabIndex={-1} className="main" style={{ outline: 'none' }}>
          <div className="main-inner">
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
