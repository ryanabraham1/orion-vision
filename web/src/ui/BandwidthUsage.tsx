import type { NetworkStatus } from '../api/types';
import { budgetWording, fmtMbps, limitingText, usageLevel, usageRows } from '../lib/network';
import { useLive, useOffline } from '../state/context';
import { Disclosure, Status, StaleTag } from './primitives';

const FILL: Record<string, string> = { ok: 'var(--text)', neutral: 'var(--text)', warn: 'var(--warn)', bad: 'var(--bad)' };

/** Share of a full meter as a CSS width. */
const pct = (v: number, scale: number) => `${Math.max(0, Math.min(100, scale > 0 ? (v / scale) * 100 : 0))}%`;

function Breakdown({ net, scale }: { net: NetworkStatus; scale: number }) {
  const rows = usageRows(net);
  return (
    <div className="bw-rows" role="group" aria-label="Bandwidth by kind, Mbit/s">
      <div className="small muted bw-cap">Where it goes, Mbit/s</div>
      {rows.map((r) => (
        <div key={r.key} className={`bw-row ${r.key === 'nt' ? 'apart' : ''}`}>
          <span className="bw-k">
            {r.label}
            {r.note && <span className="muted small bw-note"> {r.note}</span>}
          </span>
          <div className="bar" aria-hidden="true">
            <div style={{ width: pct(r.mbps, scale), background: r.key === 'nt' ? 'var(--core-little)' : 'var(--text)' }} />
          </div>
          <span className="mono bw-v">{fmtMbps(r.mbps, 2)}</span>
        </div>
      ))}
    </div>
  );
}

/** What this dashboard is allowed to say when oriond reports no `network` object. */
export function NoBandwidthReport({ compact = false }: { compact?: boolean }) {
  if (compact) return null;
  return <div className="small muted bw-none">This oriond is too old to report bandwidth use. Update it to see the live readout and use budgets.</div>;
}

/**
 * Live bandwidth readout: total radio Mbit/s against the budget in force (a meter with numbers), which budget it is and why,
 * the governor's "limiting previews" state, and the per-kind breakdown. `compact` is the Overview version (breakdown folded).
 */
export function BandwidthUsage({ compact = false }: { compact?: boolean }) {
  const net = useLive((s) => s.status?.network);
  const offline = useOffline();
  if (!net) return <NoBandwidthReport compact={compact} />;
  const lvl = usageLevel(net);
  const wording = budgetWording(net);
  const limiting = limitingText(net);
  const total = net.usage.totalMbps;
  const tone = offline ? 'neutral' : lvl.tone;
  const valueText = net.budgetMbps != null ? `${fmtMbps(total)} of ${fmtMbps(net.budgetMbps)} megabits per second. ${lvl.text}` : `${fmtMbps(total)} megabits per second, no limit set. ${lvl.text}`;
  const numbers = (
    <>
      <span className="bw-big">{fmtMbps(total)}</span>
      <span className="muted"> {net.budgetMbps != null ? `of ${fmtMbps(net.budgetMbps)} Mbit/s` : 'Mbit/s, no limit'}</span>
    </>
  );
  // In the Overview card the card header already says "Stale": one label is enough.
  const chip = offline ? compact ? null : <StaleTag /> : <Status tone={lvl.tone}>{lvl.text}</Status>;
  const meter = (
    <div className="bar tall bw-meter" role="meter" aria-label="Bandwidth in use" aria-valuemin={0} aria-valuemax={lvl.scale} aria-valuenow={Math.min(total, lvl.scale)} aria-valuetext={valueText}>
      <div style={{ width: pct(total, lvl.scale), background: FILL[tone] }} />
    </div>
  );
  return (
    <div className={`bw live-dim ${compact ? 'compact' : ''}`} data-tone={tone}>
      {compact ? (
        <div className="bw-head">
          <span className="muted">Bandwidth</span>
          <span className="bw-num mono">{numbers}</span>
        </div>
      ) : (
        <div className="bw-head">
          <span className="bw-num mono">{numbers}</span>
          {chip}
        </div>
      )}
      {meter}
      {compact && chip && <div className="bw-chip">{chip}</div>}
      <div className="bw-basis">
        <span className="bw-basis-t">{wording.basis}</span>
        {wording.why && <span className="small muted"> · {wording.why}</span>}
      </div>
      {!offline && lvl.detail && <div className="small bw-detail">{lvl.detail}</div>}
      {limiting && (
        <div className="bw-limit" role="status">
          <Status tone="neutral">{limiting}</Status>
          {net.limitedReason && !compact && <div className="small muted bw-reason">{net.limitedReason}</div>}
        </div>
      )}
      {compact ? (
        <Disclosure closedLabel="Show breakdown" openLabel="Hide breakdown">
          <Breakdown net={net} scale={lvl.scale} />
        </Disclosure>
      ) : (
        <Breakdown net={net} scale={lvl.scale} />
      )}
    </div>
  );
}
