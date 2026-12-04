import { useEffect, useRef, useState, type ReactNode } from 'react';
import { href, sameRoute, type Page } from './lib/route';
import { cancelLeave, confirmLeave, isDirty, requestLeave, useBeforeUnloadGuard, usePendingLeave } from './lib/guard';
import { useLive, useLiveStore, useOffline, useStale } from './state/context';
import { useTheme, type ThemeChoice } from './lib/theme';
import { IconCalibrate, IconCamera, IconClose, IconMenu, IconOverview, IconRecord, IconSettings, Logo } from './ui/icons';
import { ConfirmDialog } from './ui/Modal';
import { Status } from './ui/primitives';
import { fmtDuration, fmtNum } from './lib/format';
import { fieldModeIndicator } from './lib/network';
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
  const phone = useMedia('(max-width: 899px)');
  const conn = useLive((s) => s.connection);
  const store = useLiveStore();
  const now = useNow(500, conn.state === 'reconnecting');
  const shown = !(conn.state === 'live' || (conn.state === 'connecting' && !conn.everLive && conn.attempt === 0)); // first connect: no banner flash
  // The slot is zero-height and sticky: the banner floats over the page edge, so showing or hiding it never moves the layout.
  return (
    <div className="banner-slot">
      {shown && (
        <div className="banner" role="alert">
          <strong>
            Disconnected<span className="b-long"> from coprocessor</span>.
          </strong>
          <span className="banner-text">
            {conn.state === 'connecting'
              ? 'Reconnecting…'
              : conn.retryAt != null && Math.ceil((conn.retryAt - now) / 1000) > 0
                ? `${phone ? '' : 'Live data is paused. '}Retrying in ${Math.ceil((conn.retryAt - now) / 1000)} s.`
                : `${phone ? '' : 'Live data is paused. '}Retrying…`}
          </span>
          <button type="button" className="btn" aria-label="Retry now" onClick={() => store.reconnectNow()}>
            Retry<span className="b-long"> now</span>
          </button>
        </div>
      )}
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
  const offline = useOffline();
  const { agoS } = useStale();
  const nt = status?.nt;
  // Only while the competition budget is in force. While disconnected the last known state stays, in neutral tones.
  const field = fieldModeIndicator(status?.network);
  return (
    <div className="side-status" role="group" aria-label="Robot and clock status">
      <div className="ss-row">
        {offline ? (
          <Status tone="bad">Disconnected</Status>
        ) : !status ? (
          <Status tone="neutral">Connecting…</Status>
        ) : nt?.connected ? (
          <Status tone="ok">Robot connected</Status>
        ) : (
          <Status tone="warn">Robot not connected</Status>
        )}
        {/* every row keeps its second line (a placeholder when empty) so the panel never changes height */}
        {offline ? (
          <div className="sub">{agoS == null ? 'No data received' : `Last update ${agoS} s ago`}</div>
        ) : status && nt ? (
          <div className="sub mono">{(nt.connected && nt.connectedAddress) || nt.server || (nt.teamNumber ? `Team ${nt.teamNumber}` : 'No robot address')}</div>
        ) : (
          <div className="sub">{'\u00a0'}</div>
        )}
      </div>
      <div className="ss-row">
        {status && nt && !offline ? nt.timeSynced ? <Status tone="ok">Clock synced</Status> : <Status tone="warn">Clock not synced</Status> : <Status tone="neutral">Clock unknown</Status>}
        {status && !offline && nt?.timeSynced ? <div className="sub mono">±{fmtNum(nt.jitterUs, 0)} µs</div> : <div className="sub">{'\u00a0'}</div>}
      </div>
      {field && (
        <div className="ss-row" data-testid="field-mode-indicator">
          <Status tone={offline ? 'neutral' : field.tone}>{field.text}</Status>
          <div className="sub">{status?.network?.limited && !offline ? 'Previews are being limited' : 'Bandwidth budget in force'}</div>
        </div>
      )}
    </div>
  );
}

/**
 * "● REC 0:04": visible on every page while a recording runs. The anchor is the 44 px tap target and
 * the bordered pill sits inside it. While the connection is down the state is unknown: neutral colours, frozen timer.
 */
export function RecPill() {
  const { rec, elapsed } = useRecordingTimer();
  const offline = useOffline();
  if (!rec?.active) return null;
  const t = fmtDuration(elapsed);
  return (
    <a className="rec-pill" data-stale={offline || undefined} href={href('recordings')} aria-label={`${offline ? 'Recording, last known state' : 'Recording in progress'}, ${t}. Open recordings`}>
      <span className="rec-pill-body" aria-hidden="true">
        <span className={`rec-dot ${offline ? '' : 'live'}`} />
        <span>REC</span>
        <span className="mono">{t}</span>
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
      local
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
          <span className="brand-name">Orion</span>
        </div>
        <SideStatus />
        <div className="rec-slot">
          <RecPill />
        </div>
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
