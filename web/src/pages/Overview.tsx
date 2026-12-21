import type { Camera, CameraStatus, Status } from '../api/types';
import { fmtAgo, fmtMb, fmtMode, fmtNum, fmtOffset, fmtUs } from '../lib/format';
import { searchModeOf, trackingOf } from '../lib/tracking';
import { useDocumentTitle } from '../lib/hooks';
import { useLatestPose, useLive, useOffline } from '../state/context';
import { useCameras, useSettings } from '../state/data';
import { useRecording } from '../state/recording';
import { FieldMap } from '../ui/FieldMap';
import { Preview } from '../ui/Preview';
import { RecordingBanner } from '../ui/RecordingBanner';
import { ObjectLine } from '../ui/ObjectDetection';
import { Button, Card, Disclosure, ErrorNotice, InlineError, Kv, LinkButton, Loading, PageHead, StaleTag, Status as StatusLabel } from '../ui/primitives';
import { useToast } from '../ui/Toasts';
import { href } from '../lib/route';
import { TrackingLine } from '../ui/TrackingReadout';
import { BandwidthUsage } from '../ui/BandwidthUsage';
import { OVERVIEW_STREAM } from '../lib/network';

const STAGE_NAMES = ['Exposure', 'Transfer', 'Decode', 'Detect', 'Pose + publish'] as const;

function stagesOf(s: CameraStatus): { name: string; ms: number; color: string }[] {
  const l = s.latencyMs;
  const vals = [l.exposure, l.transfer, l.decode, l.detect, l.pose + l.publish];
  return STAGE_NAMES.map((name, i) => ({ name, ms: Math.max(0, vals[i] ?? 0), color: `var(--stage-${i + 1})` }));
}

type Tone = 'ok' | 'warn' | 'bad' | 'neutral';

/** The one-line headline of a camera card: is it producing poses, and if not, why. */
export function poseState(s: CameraStatus): { tone: Tone; text: string } {
  if (s.pausedByRobot) return { tone: 'neutral', text: 'Paused by robot code' };
  if (!s.streaming) return { tone: 'bad', text: s.connected ? 'No pose: camera not streaming' : 'No pose: camera disconnected' };
  if (s.poseValid) return { tone: 'ok', text: 'Pose valid' };
  if (!s.calibrated) return { tone: 'warn', text: 'No pose: not calibrated' };
  if (s.tagsSeen > 0) return { tone: 'warn', text: 'No pose: tags rejected' };
  return { tone: 'neutral', text: 'No pose: no tags in view' };
}

function CameraCard({ cam, status }: { cam: Camera; status: Status | null }) {
  const s = cam.status;
  const rec = status?.recording;
  const recordingThis = !!rec?.active && rec.files.some((f) => f.camera === cam.id);
  const stages = stagesOf(s);
  const total = s.latencyMs.total;
  const synced = status?.nt.timeSynced ?? false;
  const device = cam.device.name || cam.config.lastDevice?.name || '';
  const offline = useOffline();
  // While disconnected nothing here is known to be current: neutral tones, no green, one stale label instead of the state headline.
  const state = offline ? { tone: 'neutral' as Tone, text: '' } : poseState(s);
  const tone = (t: Tone | 'rec'): Tone | 'rec' => (offline ? 'neutral' : t);
  const notes = [...(s.error ? [s.error] : []), ...(s.warnings ?? []), ...(s.fpsLimit != null && !s.pausedByRobot ? [`Robot code limits this camera to ${fmtNum(s.fpsLimit, 0)} fps`] : [])];
  const mode = fmtMode(s.mode ?? cam.config.mode);
  return (
    <section className="card flush cam-card" data-tone={state.tone} data-stale={offline || undefined} aria-label={`Camera ${s.nickname}`}>
      <div className="cam-head">
        <div className="cam-title">
          <h2>
            <a className="cam-link" href={href('cameras', cam.id)} aria-label={`${s.nickname || cam.id}, open camera setup`}>
              {s.nickname || cam.id}
            </a>
          </h2>
          <span className="small muted cam-device" title={device || undefined}>
            {device}
          </span>
        </div>
        <span className="mono muted cam-mode">{mode}</span>
      </div>
      <Preview camera={cam.id} streaming={s.streaming} offlineReason={s.error ?? (s.connected ? null : 'Camera disconnected')} scale={OVERVIEW_STREAM.scale} fps={OVERVIEW_STREAM.fps} quality={OVERVIEW_STREAM.quality} label="Live camera view" />
      <div className="cam-body">
        <div className="cam-status">
          <div className="cam-state" aria-label="Pose state">
            {offline ? <StaleTag /> : <StatusLabel tone={state.tone}>{state.text}</StatusLabel>}
          </div>
          <div className="cam-flags live-dim" aria-label="Camera state">
            {s.calibrated ? <StatusLabel tone={tone('ok')}>Calibrated</StatusLabel> : <StatusLabel tone={tone('warn')}>Not calibrated</StatusLabel>}
            {synced ? <StatusLabel tone={tone('ok')}>Time synced</StatusLabel> : <StatusLabel tone={tone('warn')}>Time not synced</StatusLabel>}
            {recordingThis && <StatusLabel tone={tone('rec')}>Recording</StatusLabel>}
            {s.timestampSource === 'dequeue' && <StatusLabel tone={tone('warn')}>Timestamps from dequeue</StatusLabel>}
            {cam.config.tracking && searchModeOf(trackingOf(cam.config)) === 'mapTrusted' && <StatusLabel tone={tone('warn')}>Map-trusted (experimental)</StatusLabel>}
          </div>
          <TrackingLine tracking={s.tracking} />
          <ObjectLine od={s.objectDetection} configuredModel={cam.config.objectDetection?.model} />
          {notes.length > 0 && !offline && (
            <ul className="cam-notes">
              {notes.map((w) => (
                <li key={w}>{w}</li>
              ))}
            </ul>
          )}
        </div>
        <div className="metrics live-dim">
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
        <div className="latency live-dim">
          <div className="small muted latency-head">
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
      </div>
    </section>
  );
}

/** Problems of the coprocessor as a whole: another device with the same name, a broken settings file, a failed update … */
function DeviceWarnings({ warnings }: { warnings: string[] | undefined }) {
  const offline = useOffline();
  if (!warnings?.length || offline) return null;
  return (
    <div className="notice warn device-warnings" role="alert">
      <div className="grow">
        <div className="title">{warnings.length === 1 ? 'This coprocessor needs attention' : `${warnings.length} things need attention`}</div>
        <ul className="cam-notes">
          {warnings.map((w) => (
            <li key={w}>{w}</li>
          ))}
        </ul>
      </div>
    </div>
  );
}

function PoseCard() {
  const latest = useLatestPose();
  const settings = useSettings();
  const offline = useOffline();
  const p = latest?.pose;
  return (
    <Card title="Robot pose" stack live className="ov-pose">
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
        {offline
          ? 'No connection to the coprocessor, so the robot pose is unknown.'
          : p
          ? `${p.multiTag ? 'Multi-tag' : 'Single tag'}, ${p.tagsUsed} ${p.tagsUsed === 1 ? 'tag' : 'tags'}, ${fmtNum(p.reprojErrorPx, 2)} px reprojection error`
          : 'No valid pose right now. The robot needs to see a tag from a calibrated camera.'}
      </div>
      {!offline && p?.stdDevs && <PoseUncertainty sd={p.stdDevs} fromCovariance={p.covarianceValid === true} gyro={p.headingConstrained === true} />}
    </Card>
  );
}

/** The std devs sent to the robot with this pose: from the propagated corner uncertainty, or the distance rule. */
function PoseUncertainty({ sd, fromCovariance, gyro }: { sd: [number, number, number]; fromCovariance: boolean; gyro: boolean }) {
  const [sx, sy, st] = sd;
  return (
    <div className="small muted pose-sd">
      Uncertainty sent to the robot: ±<span className="mono">{fmtNum(sx * 100, 1)}</span> cm x, ±<span className="mono">{fmtNum(sy * 100, 1)}</span> cm y
      {gyro ? ', heading from the gyro' : <>, ±<span className="mono">{fmtNum((st * 180) / Math.PI, 1)}</span>° heading</>}
      {fromCovariance ? ' (from corner accuracy)' : ' (distance rule)'}
    </div>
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
      <Kv k="Offset">{nt.timeSynced ? fmtOffset(nt.offsetUs) : '—'}</Kv>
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
      live
      className="ov-sync"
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

/** Mean and busiest core as a bar; the per-core list (up to 16 rows on real hardware) sits behind a disclosure. */
export function CpuLoad({ load, freqMHz }: { load: number[]; freqMHz: number[] }) {
  const names = coreNames(load.length);
  const bigFrom = load.length === 8 ? 4 : load.length;
  const pcts = load.map((l) => Math.round(Math.min(1, Math.max(0, l)) * 100));
  const mean = pcts.length ? Math.round(pcts.reduce((a, b) => a + b, 0) / pcts.length) : 0;
  const max = pcts.length ? Math.max(...pcts) : 0;
  const busiest = names[pcts.indexOf(max)] ?? '';
  return (
    <div className="cpu">
      <div className="cpu-head">
        <span className="muted">CPU load</span>
        <span className="mono">
          mean {mean}% · max {max}%
        </span>
      </div>
      <div className="bar tall" role="meter" aria-label="Mean CPU load" aria-valuemin={0} aria-valuemax={100} aria-valuenow={mean} aria-valuetext={`Mean ${mean} percent, busiest core ${busiest} at ${max} percent`}>
        <div style={{ width: `${mean}%`, background: 'var(--core-big)' }} />
        <span className="bar-tick" aria-hidden="true" style={{ left: `${max}%` }} />
      </div>
      <div className="small muted">Marker: busiest core, {busiest} at {max}%</div>
      <div className="core-strip" role="img" aria-label={`Load per core: ${pcts.map((p, i) => `${names[i]} ${p} percent`).join(', ')}`}>
        {pcts.map((pct, i) => (
          <span key={names[i]} className={`cs ${i === bigFrom ? 'gap' : ''}`} title={`${names[i]}: ${pct}%`}>
            <span className="cs-fill" style={{ height: `${Math.max(pct, 3)}%`, background: i >= bigFrom ? 'var(--core-big)' : 'var(--core-little)' }} />
          </span>
        ))}
      </div>
      <Disclosure closedLabel="Show cores" openLabel="Hide cores">
        <div className="cores">
          {pcts.map((pct, i) => (
            <div className="core" key={names[i]} title={freqMHz[i] ? `${Math.round(freqMHz[i]!)} MHz` : undefined}>
              <span className="muted">{names[i]}</span>
              <div className="bar" role="meter" aria-label={`${names[i]} load`} aria-valuemin={0} aria-valuemax={100} aria-valuenow={pct}>
                <div style={{ width: `${pct}%`, background: i >= bigFrom ? 'var(--core-big)' : 'var(--core-little)' }} />
              </div>
              <span className="mono" style={{ textAlign: 'right' }}>
                {pct}%
              </span>
            </div>
          ))}
        </div>
      </Disclosure>
    </div>
  );
}

function SystemCard({ status }: { status: Status | null }) {
  if (!status) {
    return (
      <Card title="System" className="ov-system">
        <Loading />
      </Card>
    );
  }
  const sys = status.system;
  return (
    <Card title="System" className="ov-system" live>
      <CpuLoad load={sys.cpuLoad} freqMHz={sys.cpuFreqMHz} />
      {status.network && <BandwidthUsage compact />}
      <div className="kv-block">
        <Kv k="Memory">
          {fmtMb(sys.memUsedMb)} / {fmtMb(sys.memTotalMb)}
        </Kv>
        <Kv k="Disk free">
          {fmtMb(sys.diskFreeMb)} <span className="muted">of {fmtMb(sys.diskTotalMb)}</span>
        </Kv>
        <Kv k="CPU temperature">
          <span title={sys.criticalTempC != null ? `The kernel shuts the device down at ${fmtNum(sys.criticalTempC, 0)} °C` : undefined}>
            {sys.cpuTempC == null ? '—' : `${fmtNum(sys.cpuTempC, 0)} °C`}
            {sys.throttleTempC != null && <span className="muted"> · throttles at {fmtNum(sys.throttleTempC, 0)} °C</span>}
          </span>
        </Kv>
        <Kv k="Throttling" ui>
          {sys.throttled ? <StatusLabel tone="warn">Throttled</StatusLabel> : 'Not throttled'}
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
      <PageHead
        title="Overview"
        sub={cameras ? `Live status of ${configured.length === 1 ? 'the camera' : `${configured.length} cameras`} and the coprocessor` : 'Live status of the cameras and the coprocessor'}
        primary={
          <Button variant="primary" busy={pending} onClick={toggle} disabled={!status} needsDaemon>
            {rec?.active ? 'Stop recording' : 'Start recording'}
          </Button>
        }
      />
      {recError && (
        <div style={{ marginBottom: 16 }}>
          <InlineError error={recError} />
        </div>
      )}
      <RecordingBanner />
      <DeviceWarnings warnings={status?.warnings} />
      {error && !cameras ? (
        <ErrorNotice title="Cannot load the cameras" error={error} onRetry={reload} />
      ) : !cameras && loading ? (
        <Loading label="Loading cameras…" />
      ) : configured.length === 0 ? (
        <Card>
          <div className="empty">
            No camera is set up yet.
            <div style={{ marginTop: 12 }}>
              <LinkButton href={href('cameras')}>Set up a camera</LinkButton>
            </div>
          </div>
        </Card>
      ) : (
        <div className="cards-cam">
          {configured.map((c) => (
            <CameraCard key={c.id} cam={c} status={status} />
          ))}
        </div>
      )}
      <div className="ov-grid">
        <PoseCard />
        <TimeSyncCard status={status} />
        <SystemCard status={status} />
      </div>
    </>
  );
}
