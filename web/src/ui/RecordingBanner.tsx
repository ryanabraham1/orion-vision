import { fmtDuration } from '../lib/format';
import { href } from '../lib/route';
import { useOffline } from '../state/context';
import { triggerText, useCameraNames, useRecordingTimer } from '../state/recording';
import { StaleTag } from './primitives';

/** Prominent "a recording is running" banner (Overview and Recordings). Renders nothing otherwise. */
export function RecordingBanner({ showLink = false }: { showLink?: boolean }) {
  const { rec, elapsed } = useRecordingTimer();
  const camName = useCameraNames();
  const offline = useOffline();
  if (!rec?.active) return null;
  const detail = [triggerText(rec.trigger), rec.files.map((f) => camName(f.camera)).join(' and '), `${rec.files.reduce((a, f) => a + f.droppedFrames, 0)} frames dropped`].filter(Boolean).join(' · ');
  return (
    <section className="card rec-banner active live" data-stale={offline || undefined} aria-label="Recording in progress">
      <div className="rec-main">
        <span aria-hidden="true" className={`rec-dot ${offline ? '' : 'live'}`} />
        <span className="rec-title">Recording{rec.label ? ` ${rec.label}` : ''}</span>
        <span className="mono timer" role="timer" aria-label={`Recording time ${fmtDuration(elapsed)}`}>
          {fmtDuration(elapsed, true)}
        </span>
      </div>
      {offline ? <StaleTag /> : <div className="small muted rec-detail">{detail}</div>}
      {showLink && (
        <a className="btn small" href={href('recordings')}>
          Recordings
        </a>
      )}
      {rec.error && (
        <div className="field-error" role="alert" style={{ flexBasis: '100%' }}>
          {rec.error}
        </div>
      )}
    </section>
  );
}
