import type { DetectTimes, MapGuidedStatus, TrackingStatus } from '../api/types';
import { fmtNum } from '../lib/format';
import { fallbackLabel, fmtPct, modeLabel, resetLabel, summarize, summaryText } from '../lib/tracking';
import { RowSwitch } from './form';
import { Card, Kv, Status } from './primitives';

function ms(t: DetectTimes | null | undefined, k: 'p50' | 'p99'): string {
  return t ? fmtNum(t[k] / 1000, 2) : '—';
}

/** Live "what is tag tracking doing" card on the camera setup page. Renders nothing when the daemon does not report tracking. */
export function TrackingReadout({ tracking, streaming, searchWindows, onSearchWindows }: { tracking: TrackingStatus | undefined; streaming: boolean; /** "Show search windows" on the preview; omitted = no switch. */ searchWindows?: boolean; onSearchWindows?: (v: boolean) => void }) {
  if (!tracking) return null;
  const t = tracking;
  const off = !t.enabled;
  const running = streaming && t.mode !== null;
  const reason = fallbackLabel(t.lastFallbackReason);
  const lastReset = resetLabel(t.lastResetReason);
  const { tracked, full, fallbackFull } = { tracked: t.detectUs?.tracked ?? null, full: t.detectUs?.full ?? null, fallbackFull: t.detectUs?.fallbackFull ?? null };
  const speedup = tracked && full && tracked.p50 > 0 ? full.p50 / tracked.p50 : null;
  const cols = [
    { key: 'tracked', head: 'Tracked', d: tracked },
    { key: 'full', head: 'Full scan', d: full },
    ...(fallbackFull ? [{ key: 'fallback', head: 'Fallback', d: fallbackFull }] : []),
  ];
  return (
    <Card title="Tracking" live className="track-card" aria-label="Tag tracking status">
      {off ? (
        <div className="track-off">Off — scanning the whole frame.</div>
      ) : !running ? (
        <div className="track-off muted">Waiting for frames.</div>
      ) : (
        <>
          <div className="kv-block">
            <Kv k="Mode" ui>
              <Status tone={t.mode === 'tracked' ? 'ok' : 'neutral'}>{modeLabel(t.mode)}</Status>
            </Kv>
            <Kv k="Frames tracked, last second">{fmtPct(t.trackedFraction)}</Kv>
            <Kv k="Pixels processed">{t.meanPixelFraction == null ? '—' : `${fmtPct(t.meanPixelFraction)} of frame`}</Kv>
            <Kv k="Tags followed">{t.numTracks}</Kv>
            {reason && (
              <Kv k="Last full scan" ui>
                {reason}
              </Kv>
            )}
            {t.lostTags != null && <Kv k="Tags lost, since start">{t.lostTags}</Kv>}
            {t.researchRois != null && <Kv k="Lost-tag searches, since start">{t.researchRois}</Kv>}
            {t.mapGuided?.enabled && (
              <Kv k="Map-guided" ui>
                <MapGuidedLine m={t.mapGuided} />
              </Kv>
            )}
            <Kv k="Restarts" ui>
              {t.resets}
              {lastReset && <span className="muted"> · last: {lastReset}</span>}
            </Kv>
          </div>
          <table className="track-times">
            <caption>Detect time per frame, ms (last 5 s)</caption>
            <thead>
              <tr>
                <th scope="col">
                  <span className="sr-only">Statistic</span>
                </th>
                {cols.map((c) => (
                  <th key={c.key} scope="col">
                    {c.head}
                  </th>
                ))}
              </tr>
            </thead>
            <tbody>
              <tr>
                <th scope="row">Median</th>
                {cols.map((c) => (
                  <td key={c.key}>{ms(c.d, 'p50')}</td>
                ))}
              </tr>
              <tr>
                <th scope="row">p99</th>
                {cols.map((c) => (
                  <td key={c.key}>{ms(c.d, 'p99')}</td>
                ))}
              </tr>
            </tbody>
          </table>
          {speedup != null && speedup >= 1.05 && <div className="small muted">Tracked frames need {fmtNum(speedup, 1)}× less detect time than full scans.</div>}
        </>
      )}
      {onSearchWindows && (
        <RowSwitch
          className="win-switch"
          label="Show search windows"
          checked={!!searchWindows}
          onChange={onSearchWindows}
          hint={`Draws, on the preview above, a thin outline around every area the detector searched on the latest frame (search windows, solid) and the band it sweeps for new tags (dashed).${off ? ' Tracking is off, so nothing is drawn.' : ''} Remembered in this browser.`}
        />
      )}
    </Card>
  );
}

const BREAK_REASON: Record<string, string> = { unhinted_tag: 'unpredicted tag seen', hint_wrong: 'predicted tag missing', no_hints: 'no predictions' };

const MAP_SOURCE: Record<string, string> = { robot_pose: 'robot pose', vision_gyro: 'last pose + gyro', none: 'no pose' };

function MapGuidedLine({ m }: { m: MapGuidedStatus }) {
  if (m.source === 'none' || m.hints === 0) return <span className="muted">Waiting for a pose ({MAP_SOURCE[m.source] ?? m.source})</span>;
  return (
    <span>
      {MAP_SOURCE[m.source] ?? m.source} · <span className="mono">{m.hints}</span> predicted · <span className="mono">{m.hintedTracks}</span> followed
      {m.residualPx != null && (
        <>
          {' '}· off by <span className="mono">{fmtNum(m.residualPx, 1)}</span> px
        </>
      )}
      {m.suspended > 0 && <span className="muted"> · paused</span>}
      {m.trusted && (m.lastFrameTrusted ? <> · trusted</> : <span className="muted"> · not trusted{m.lastBreakReason && m.lastBreakReason !== 'none' ? ` (${BREAK_REASON[m.lastBreakReason] ?? m.lastBreakReason})` : ''}</span>)}
    </span>
  );
}

/** One quiet line for an Overview camera card: "Tracking 3 tags · 12 % of frame", "Full scan", "Tracking off". Nothing on an older daemon. */
export function TrackingLine({ tracking }: { tracking: TrackingStatus | undefined }) {
  const sum = summarize(tracking);
  const text = summaryText(sum);
  if (!sum || !text) return null;
  return (
    <div className="cam-track small muted live-dim">
      {sum.kind === 'tracking' ? (
        <>
          Tracking <span className="mono">{sum.tags}</span> {sum.tags === 1 ? 'tag' : 'tags'}
          {sum.pixels != null && (
            <>
              {' '}· <span className="mono">{fmtPct(sum.pixels)}</span> of frame
            </>
          )}
        </>
      ) : (
        text
      )}
    </div>
  );
}
