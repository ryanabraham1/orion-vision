import { useEffect, useState, type ReactNode } from 'react';
import { href, type Page } from './lib/route';
import { useLive, useLiveStore } from './state/context';
import { useTheme, type ThemeChoice } from './lib/theme';
import { IconCalibrate, IconCamera, IconMenu, IconOverview, IconRecord, IconSettings, Logo } from './ui/icons';
import { Status } from './ui/primitives';
import { fmtNum } from './lib/format';
import { useNow } from './lib/hooks';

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
      <span style={{ flex: 1 }}>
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

function SideStatus() {
  const status = useLive((s) => s.status);
  const conn = useLive((s) => s.connection.state);
  const offline = conn !== 'live';
  const nt = status?.nt;
  return (
    <div className="side-status" aria-label="Robot and clock status">
      <div>
        {offline ? (
          <Status tone="bad">Coprocessor offline</Status>
        ) : !status ? (
          <Status tone="neutral">Connecting…</Status>
        ) : nt?.connected ? (
          <Status tone="ok">Robot connected</Status>
        ) : (
          <Status tone="warn">Robot not connected</Status>
        )}
        {status && nt && (
          <div className="sub mono">{nt.server || (nt.teamNumber ? `Team ${nt.teamNumber}` : 'No robot address')}</div>
        )}
      </div>
      <div>
        {status && nt ? (
          nt.timeSynced ? (
            <Status tone="ok">Clock synced</Status>
          ) : (
            <Status tone="warn">Clock not synced</Status>
          )
        ) : (
          <Status tone="neutral">Clock unknown</Status>
        )}
        {status && nt?.timeSynced && <div className="sub mono">±{fmtNum(nt.jitterUs, 0)} µs</div>}
      </div>
      <div className="muted">{status ? `Version ${status.version}` : 'Version —'}</div>
    </div>
  );
}

export function Sidebar({ page }: { page: Page }) {
  const [open, setOpen] = useState(false);
  useEffect(() => setOpen(false), [page]);
  return (
    <aside className="sidebar">
      <div className="brand">
        <Logo />
        <span>Hyperion</span>
      </div>
      <button type="button" className="btn nav-toggle" aria-expanded={open} aria-controls="side-menu" onClick={() => setOpen((o) => !o)}>
        <IconMenu />
        Menu
      </button>
      <div id="side-menu" className="side-menu" data-open={open}>
        <nav aria-label="Main" className="nav">
          {NAV.map((n) => (
            <a key={n.page} href={href(n.page)} aria-current={page === n.page ? 'page' : undefined}>
              {n.icon}
              {n.label}
            </a>
          ))}
        </nav>
        <SideStatus />
        <div style={{ padding: '0 10px' }}>
          <ThemeToggle />
        </div>
      </div>
    </aside>
  );
}
