import type { Camera, CameraStatus, Status } from '../api/types';
import { fmtAgo, fmtMb, fmtMode, fmtNum, fmtSignedUs, fmtUs } from '../lib/format';
import { useDocumentTitle } from '../lib/hooks';
import { useLatestPose, useLive } from '../state/context';
import { useCameras, useSettings } from '../state/data';
import { useRecording } from '../state/recording';
import { FieldMap } from '../ui/FieldMap';
import { Preview } from '../ui/Preview';
import { Button, Card, ErrorNotice, InlineError, Kv, Loading, PageHead, Status as StatusLabel } from '../ui/primitives';
import { useToast } from '../ui/Toasts';
import { href } from '../lib/route';

const STAGE_NAMES = ['Exposure', 'Transfer', 'Decode', 'Detect', 'Pose + publish'] as const;

function stagesOf(s: CameraStatus): { name: string; ms: number; color: string }[] {
  const l = s.latencyMs;
  const vals = [l.exposure, l.transfer, l.decode, l.detect, l.pose + l.publish];
  return STAGE_NAMES.map((name, i) => ({ name, ms: Math.max(0, vals[i] ?? 0), color: `var(--stage-${i + 1})` }));
}

function CameraCard({ cam, status }: { cam: Camera; status: Status | null }) {
  const s = cam.status;
  const rec = status?.recording;
  const recordingThis = !!rec?.active && rec.files.some((f) => f.camera === cam.id);
  const stages = stagesOf(s);
  const total = s.latencyMs.total;
  const synced = status?.nt.timeSynced ?? false;
  const device = cam.device.name || cam.config.lastDevice?.name || '';
  return (
    <section className="card flush cam-card" aria-label={`Camera ${s.nickname}`}>
      <div className="cam-head">
        <div style={{ display: 'flex', alignItems: 'baseline', gap: 8, minWidth: 0 }}>
          <h2>
            <a className="cam-link" href={href('cameras', cam.id)} aria-label={`${s.nickname || cam.id}, open camera setup`}>
              {s.nickname || cam.id}
            </a>
          </h2>
          <span className="small muted" style={{ overflowWrap: 'anywhere' }}>{device}</span>
        </div>
        <span className="mono muted" style={{ fontSize: 12 }}>
          {fmtMode(s.mode ?? cam.config.mode)}
        </span>
      </div>
      <Preview camera={cam.id} streaming={s.streaming} offlineReason={s.error ?? (s.connected ? null : 'Camera disconnected')} scale={2} fps={15} label="Live camera view" />
      <div className="cam-body">
        <div className="cam-flags small" aria-label="Camera state">
          {s.streaming ? (
            s.poseValid ? (
              <StatusLabel tone="ok">Pose valid</StatusLabel>
            ) : s.tagsSeen > 0 ? (
              <StatusLabel tone="warn">Pose rejected</StatusLabel>
            ) : (
              <StatusLabel tone="neutral">No tags, no pose</StatusLabel>
            )
          ) : (
            <StatusLabel tone="bad">{s.connected ? 'Not streaming' : 'Disconnected'}</StatusLabel>
          )}
          {s.calibrated ? <StatusLabel tone="ok">Calibrated</StatusLabel> : <StatusLabel tone="warn">Not calibrated</StatusLabel>}
          {synced ? <StatusLabel tone="ok">Time synced</StatusLabel> : <StatusLabel tone="warn">Time not synced</StatusLabel>}
          {recordingThis && <StatusLabel tone="rec">Recording</StatusLabel>}
          {s.timestampSource === 'dequeue' && <StatusLabel tone="warn">Timestamps from dequeue</StatusLabel>}
        </div>
        <div className="metrics">
          <div className="metric">
            <div className="big">{fmtNum(s.fps, 1)}</div>
            <div className="cap">fps, {s.droppedFrames} dropped</div>
          </div>
          <div className="metric">
            <div className="big">{fmtNum(total, 1)}</div>
            <div className="cap">ms latency</div>
          </div>
          <div className="metric">
            <div className="big">{s.tagsSeen}</div>
            <div className="cap">tags in view</div>
          </div>
        </div>
        <div style={{ display: 'flex', flexDirection: 'column', gap: 8 }}>
          <div className="small muted" style={{ display: 'flex', justifyContent: 'space-between' }}>
            <span>Latency, mid-exposure to robot</span>
            <span className="mono">p99 {fmtNum(s.latencyP99Ms, 1)} ms</span>
          </div>
          <div role="img" aria-label={`Latency breakdown by stage: ${stages.map((x) => `${x.name} ${fmtNum(x.ms, 1)} ms`).join(', ')}`} className="stagebar">
            {stages.map((x) => (
              <div key={x.name} style={{ flex: `${Math.max(x.ms, 0.05)} 1 0`, background: x.color }} />
            ))}
          </div>
          <div className="legend">
            {stages.map((x) => (
              <div key={x.name}>
                <span aria-hidden="true" className="sw" style={{ background: x.color }} />
                <span className="muted">{x.name}</span>
                <span className="ms mono">{fmtNum(x.ms, 1)}</span>
              </div>
            ))}
          </div>
        </div>
        {(s.error || (s.warnings && s.warnings.length > 0)) && (
          <ul className="small warn" style={{ margin: 0, paddingLeft: 18 }}>
            {s.error && <li>{s.error}</li>}
            {s.warnings?.map((w) => (
              <li key={w}>{w}</li>
            ))}
          </ul>
        )}
      </div>
    </section>
  );
}

function PoseCard() {
  const latest = useLatestPose();
  const settings = useSettings();
  const p = latest?.pose;
  return (
    <Card title="Robot pose" stack>
      <FieldMap layout={settings.data?.fieldLayout} pose={p ?? null} />
      <div className="pose-vals" aria-live="off">
        <div>
          <div className="lbl">X</div>
          <div className="val">{p ? <>{fmtNum(p.x, 3)}<small> m</small></> : '—'}</div>
        </div>
        <div>
          <div className="lbl">Y</div>
          <div className="val">{p ? <>{fmtNum(p.y, 3)}<small> m</small></> : '—'}</div>
        </div>
        <div>
          <div className="lbl">Heading</div>
          <div className="val">{p ? <>{fmtNum(p.yawDeg, 1)}<small>°</small></> : '—'}</div>
        </div>
      </div>
      <div className="small muted">
        {p
          ? `${p.multiTag ? 'Multi-tag' : 'Single tag'}, ${p.tagsUsed} ${p.tagsUsed === 1 ? 'tag' : 'tags'}, ${fmtNum(p.reprojErrorPx, 2)} px reprojection error`
          : 'No valid pose right now. The robot needs to see a tag from a calibrated camera.'}
      </div>
    </Card>
  );
}

const SYNC_SOURCE: Record<string, string> = { udp: 'UDP time server', nt: 'NetworkTables time sync' };

export function TimeSyncRows({ status }: { status: Status }) {
  const nt = status.nt;
  return (
    <>
      <Kv k="Source" ui>
        {nt.syncSource ? SYNC_SOURCE[nt.syncSource] : 'None'}
      </Kv>
      <Kv k="Round trip">{nt.timeSynced ? fmtUs(nt.rttUs) : '—'}</Kv>
      <Kv k="Offset">{nt.timeSynced ? fmtSignedUs(nt.offsetUs) : '—'}</Kv>
      <Kv k="Jitter">{nt.timeSynced ? `±${fmtNum(nt.jitterUs, 0)} µs` : '—'}</Kv>
      <Kv k="Last sync">{nt.timeSynced ? fmtAgo(nt.lastSyncAgeMs) : 'never'}</Kv>
      <Kv k="Clock resets seen">{nt.syncSteps}</Kv>
    </>
  );
}

function TimeSyncCard({ status }: { status: Status | null }) {
  return (
    <Card
      title="Time sync"
      aside={
        status ? (
          status.nt.timeSynced ? (
            <StatusLabel tone="ok">Synced</StatusLabel>
          ) : (
            <StatusLabel tone="warn">Not synced</StatusLabel>
          )
        ) : undefined
      }
    >
      {status ? <TimeSyncRows status={status} /> : <Loading />}
    </Card>
  );
}

function coreNames(n: number): string[] {
  if (n === 8) return [0, 1, 2, 3, 4, 5, 6, 7].map((i) => `${i < 4 ? 'A55' : 'A76'} ${i}`);
  return Array.from({ length: n }, (_, i) => `Core ${i}`);
}

function SystemCard({ status }: { status: Status | null }) {
  if (!status) {
    return (
      <Card title="System">
        <Loading />
      </Card>
    );
  }
  const sys = status.system;
  const names = coreNames(sys.cpuLoad.length);
  const bigFrom = sys.cpuLoad.length === 8 ? 4 : sys.cpuLoad.length;
  return (
    <Card title="System">
      <div className="cores" style={{ marginTop: 12 }}>
        {sys.cpuLoad.map((l, i) => {
          const pct = Math.round(Math.min(1, Math.max(0, l)) * 100);
          return (
            <div className="core" key={names[i]} title={sys.cpuFreqMHz[i] ? `${Math.round(sys.cpuFreqMHz[i]!)} MHz` : undefined}>
              <span className="muted">{names[i]}</span>
              <div className="bar" role="meter" aria-label={`${names[i]} load`} aria-valuemin={0} aria-valuemax={100} aria-valuenow={pct}>
                <div style={{ width: `${pct}%`, background: i >= bigFrom ? 'var(--core-big)' : 'var(--core-little)' }} />
              </div>
              <span className="mono" style={{ textAlign: 'right' }}>
                {pct}%
              </span>
            </div>
          );
        })}
      </div>
      <div style={{ marginTop: 12 }}>
        <Kv k="Memory">
          {fmtMb(sys.memUsedMb)} / {fmtMb(sys.memTotalMb)}
        </Kv>
        <Kv k="Disk free">
          {fmtMb(sys.diskFreeMb)} <span className="muted">of {fmtMb(sys.diskTotalMb)}</span>
        </Kv>
        <Kv k="CPU temperature">{sys.cpuTempC == null ? '—' : `${fmtNum(sys.cpuTempC, 0)} °C`}</Kv>
        <Kv k="Throttling">
          <span className={sys.throttled ? 'warn' : 'ok'}>{sys.throttled ? 'Throttled' : 'Not throttled'}</span>
        </Kv>
      </div>
    </Card>
  );
}

export default function Overview() {
  useDocumentTitle('Overview');
  const status = useLive((s) => s.status);
  const { cameras, error, loading, reload } = useCameras();
  const { rec, start, stop, pending, error: recError } = useRecording();
  const notify = useToast();
  const configured = cameras?.filter((c) => c.config.enabled) ?? [];
  const toggle = async () => {
    if (rec?.active) {
      const r = await stop();
      if (r) notify('success', 'Recording stopped');
    } else {
      const r = await start();
      if (r) notify('success', 'Recording started');
    }
  };
  return (
    <>
      <PageHead title="Overview" sub={cameras ? `Live status of ${configured.length === 1 ? 'the camera' : `${configured.length} cameras`} and the coprocessor` : 'Live status of the cameras and the coprocessor'}>
        <Button variant="primary" busy={pending} onClick={toggle} disabled={!status}>
          {rec?.active ? 'Stop recording' : 'Start recording'}
        </Button>
      </PageHead>
      {recError && (
        <div style={{ marginBottom: 16 }}>
          <InlineError error={recError} />
        </div>
      )}
      {error && !cameras ? (
        <ErrorNotice title="Cannot load the cameras" error={error} onRetry={reload} />
      ) : !cameras && loading ? (
        <Loading label="Loading cameras…" />
      ) : configured.length === 0 ? (
        <Card>
          <div className="empty">
            No camera is set up yet. <a href={href('cameras')} style={{ textDecoration: 'underline', color: 'var(--text)' }}>Set up a camera</a>
          </div>
        </Card>
      ) : (
        <div className="cards-cam">
          {configured.map((c) => (
            <CameraCard key={c.id} cam={c} status={status} />
          ))}
        </div>
      )}
      <div className="cards-2" style={{ marginTop: 24 }}>
        <PoseCard />
        <TimeSyncCard status={status} />
        <SystemCard status={status} />
      </div>
    </>
  );
}
