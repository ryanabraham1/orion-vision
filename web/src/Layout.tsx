import { useEffect, useRef, useState, type ReactNode } from 'react';
import { href, sameRoute, type Page } from './lib/route';
import { cancelLeave, confirmLeave, isDirty, requestLeave, useBeforeUnloadGuard, usePendingLeave } from './lib/guard';
import { useLive, useLiveStore } from './state/context';
import { useTheme, type ThemeChoice } from './lib/theme';
import { IconCalibrate, IconCamera, IconClose, IconMenu, IconOverview, IconRecord, IconSettings, Logo } from './ui/icons';
import { ConfirmDialog } from './ui/Modal';
import { Status } from './ui/primitives';
import { fmtDuration, fmtNum } from './lib/format';
import { useNow, useMedia } from './lib/hooks';
import { useFocusTrap } from './lib/focus';
import { useRecordingTimer } from './state/recording';

const NAV: { page: Page; label: string; icon: ReactNode }[] = [
  { page: 'overview', label: 'Overview', icon: <IconOverview /> },
  { page: 'cameras', label: 'Cameras', icon: <IconCamera /> },
  { page: 'calibration', label: 'Calibration', icon: <IconCalibrate /> },
  { page: 'recordings', label: 'Recordings', icon: <IconRecord /> },
  { page: 'settings', label: 'Settings', icon: <IconSettings /> },
];

export function ConnectionBanner() {
  const conn = useLive((s) => s.connection);
  const store = useLiveStore();
  const now = useNow(500, conn.state === 'reconnecting');
  if (conn.state === 'live') return null;
  if (conn.state === 'connecting' && !conn.everLive && conn.attempt === 0) return null; // first connect: no banner flash
  const left = conn.retryAt != null ? Math.max(0, Math.ceil((conn.retryAt - now) / 1000)) : null;
  return (
    <div className="banner" role="alert">
      <strong>Disconnected from coprocessor.</strong>
      <span className="banner-text">
        {conn.state === 'connecting' ? 'Reconnecting…' : left != null && left > 0 ? `Live data is paused. Retrying in ${left} s.` : 'Live data is paused. Retrying…'}
      </span>
      <button type="button" className="btn" onClick={() => store.reconnectNow()}>
        Retry now
      </button>
    </div>
  );
}

function ThemeToggle() {
  const { choice, setChoice } = useTheme();
  const opts: { v: ThemeChoice; label: string }[] = [
    { v: 'system', label: 'System' },
    { v: 'light', label: 'Light' },
    { v: 'dark', label: 'Dark' },
  ];
  return (
    <div role="group" aria-label="Theme" className="theme-seg">
      {opts.map((o) => (
        <button key={o.v} type="button" aria-pressed={choice === o.v} onClick={() => setChoice(o.v)}>
          {o.label}
        </button>
      ))}
    </div>
  );
}

/** Robot and clock state: compact panel under the logo (desktop) or in the top bar (phone). */
function SideStatus() {
  const status = useLive((s) => s.status);
  const conn = useLive((s) => s.connection.state);
  const offline = conn !== 'live';
  const nt = status?.nt;
  return (
    <div className="side-status" role="group" aria-label="Robot and clock status">
      <div className="ss-row">
        {offline ? (
          <Status tone="bad">Coprocessor offline</Status>
        ) : !status ? (
          <Status tone="neutral">Connecting…</Status>
        ) : nt?.connected ? (
          <Status tone="ok">Robot connected</Status>
        ) : (
          <Status tone="warn">Robot not connected</Status>
        )}
        {status && nt && <div className="sub mono">{nt.server || (nt.teamNumber ? `Team ${nt.teamNumber}` : 'No robot address')}</div>}
      </div>
      <div className="ss-row">
        {status && nt && !offline ? nt.timeSynced ? <Status tone="ok">Clock synced</Status> : <Status tone="warn">Clock not synced</Status> : <Status tone="neutral">Clock unknown</Status>}
        {status && !offline && nt?.timeSynced && <div className="sub mono">±{fmtNum(nt.jitterUs, 0)} µs</div>}
      </div>
    </div>
  );
}

/** "● REC 0:04": visible on every page while a recording runs. */
export function RecPill() {
  const { rec, elapsed } = useRecordingTimer();
  if (!rec?.active) return null;
  const t = fmtDuration(elapsed);
  return (
    <a className="rec-pill" href={href('recordings')} aria-label={`Recording in progress, ${t}. Open recordings`}>
      <span aria-hidden="true" className="rec-dot live" />
      <span aria-hidden="true">REC</span>
      <span aria-hidden="true" className="mono">
        {t}
      </span>
    </a>
  );
}

/** Asks before leaving a page with unsaved changes (the page holds the edits; see lib/guard). */
export function LeaveGuard() {
  useBeforeUnloadGuard();
  const pending = usePendingLeave();
  // Sidebar links and every other in-page `#/…` link: hold the navigation until the user decides.
  useEffect(() => {
    const onClick = (e: MouseEvent) => {
      if (e.defaultPrevented || e.button !== 0 || e.metaKey || e.ctrlKey || e.shiftKey || e.altKey) return;
      const a = (e.target as Element | null)?.closest?.('a[href^="#/"]') as HTMLAnchorElement | null;
      if (!a || a.hasAttribute('download') || !isDirty()) return;
      const target = a.getAttribute('href') ?? '';
      if (sameRoute(window.location.hash, target)) return;
      e.preventDefault();
      requestLeave(() => {
        window.location.hash = target;
      });
    };
    document.addEventListener('click', onClick);
    return () => document.removeEventListener('click', onClick);
  }, []);
  if (!pending) return null;
  return (
    <ConfirmDialog
      title="Leave without saving?"
      body="You have unsaved changes on this page. If you leave now they are lost."
      confirmLabel="Discard and leave"
      cancelLabel="Keep editing"
      destructive
      onCancel={cancelLeave}
      onConfirm={confirmLeave}
    />
  );
}

export function Sidebar({ page }: { page: Page }) {
  const phone = useMedia('(max-width: 899px)');
  const [open, setOpen] = useState(false);
  const sheet = phone && open;
  const sheetRef = useRef<HTMLDivElement>(null);
  useEffect(() => setOpen(false), [page]);
  useEffect(() => {
    if (!phone) setOpen(false);
  }, [phone]);
  const leaving = usePendingLeave();
  useEffect(() => {
    if (leaving) setOpen(false); // the "leave without saving?" dialog takes over
  }, [leaving]);
  useFocusTrap(sheetRef, sheet, () => setOpen(false));
  return (
    <aside className="sidebar" data-sheet={sheet || undefined}>
      <div className="side-top">
        <div className="brand">
          <Logo />
          <span className="brand-name">Hyperion</span>
        </div>
        <SideStatus />
        <RecPill />
        <button type="button" className="icon-btn nav-toggle" aria-label="Menu" aria-expanded={sheet} aria-controls="side-menu" onClick={() => setOpen((o) => !o)}>
          <IconMenu />
        </button>
      </div>
      {sheet && <div className="sheet-scrim" role="presentation" onClick={() => setOpen(false)} />}
      <div id="side-menu" ref={sheetRef} className="side-menu" data-open={sheet} {...(sheet ? { role: 'dialog', 'aria-modal': true, 'aria-label': 'Menu' } : {})}>
        <div className="sheet-head">
          <span className="card-title">Menu</span>
          <button type="button" className="icon-btn" aria-label="Close menu" onClick={() => setOpen(false)}>
            <IconClose />
          </button>
        </div>
        <nav aria-label="Main" className="nav">
          {NAV.map((n) => (
            <a key={n.page} href={href(n.page)} aria-current={page === n.page ? 'page' : undefined} onClick={() => setOpen(false)}>
              {n.icon}
              {n.label}
            </a>
          ))}
        </nav>
        <SideFoot />
      </div>
    </aside>
  );
}

function SideFoot() {
  const status = useLive((s) => s.status);
  return (
    <div className="side-foot">
      <div className="muted small">{status ? `Version ${status.version}` : 'Version —'}</div>
      <ThemeToggle />
    </div>
  );
}
