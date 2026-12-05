import { useCallback, useEffect, useMemo, useRef, useState } from 'react';
import { api, errorMessage, urls } from '../api/client';
import type { Camera, CameraConfig, Control, VideoMode } from '../api/types';
import { deepEqual, diffPatch, setPath } from '../lib/diff';
import { fmtMode, fmtNum, middleTruncate } from '../lib/format';
import { useDocumentTitle, useStoredFlag } from '../lib/hooks';
import { PRESET_ORDER, STREAM_PRESETS, fmtPreview, isReduced, presetLabel, presetOf, previewSize, streamFor, streamPatch, withPreset } from '../lib/network';
import type { StreamPreset } from '../api/types';
import { href, navigate } from '../lib/route';
import { useUnsavedGuard } from '../lib/guard';
import { useLive, useOffline } from '../state/context';
import { useCameras } from '../state/data';
import { FormScope, NumInput, RowCheck, RowNum, RowSelect, RowSwitch, RowText } from '../ui/form';
import { ConfirmDialog } from '../ui/Modal';
import { Preview } from '../ui/Preview';
import { DirtyBar } from '../ui/DirtyBar';
import { Button, Card, Disclosure, ErrorNotice, Field, InlineError, Kv, LinkButton, Loading, PageHead, StaleTag, Status } from '../ui/primitives';
import { CopyButton } from '../ui/CopyButton';
import { TrackingReadout } from '../ui/TrackingReadout';
import { MAP_GUIDED_FIELDS, STRICT_RERUN_HINT, TRACKING_FIELDS, trackingOf } from '../lib/tracking';
import { useToast } from '../ui/Toasts';

const NICK = /^[A-Za-z0-9_-]{1,32}$/;

/**
 * A device the daemon found but nobody has set up. The daemon's `configured` flag says so; on an older daemon
 * that does not send it, fall back to "not enabled".
 */
export function isNewCamera(c: Camera): boolean {
  return c.configured === undefined ? !c.config.enabled : !c.configured;
}

function modeKey(m: VideoMode): string {
  return `${m.width}x${m.height}@${m.fps}:${m.format}`;
}

function parseIds(text: string): number[] | undefined {
  const t = text.trim();
  if (!t) return [];
  const out: number[] = [];
  for (const part of t.split(/[\s,]+/)) {
    if (!/^\d+$/.test(part)) return undefined;
    const n = Number(part);
    if (n > 4095) return undefined;
    out.push(n);
  }
  return out;
}

// ---------- camera controls (applied immediately, like v4l2 itself) ----------

type CtrlStatus = { state: 'saving' } | { state: 'ok' } | { state: 'error'; message: string };

function ControlField({ c, onCommit, status }: { c: Control; onCommit: (id: string, v: number) => void; status?: CtrlStatus }) {
  const [local, setLocal] = useState(c.value);
  const [seen, setSeen] = useState(c.value);
  if (seen !== c.value) {
    setSeen(c.value);
    setLocal(c.value);
  }
  const timer = useRef<ReturnType<typeof setTimeout> | null>(null);
  const latest = useRef(local);
  const commitRef = useRef(onCommit);
  useEffect(() => {
    commitRef.current = onCommit;
  });
  // flush a pending change if the field disappears (camera switch / navigation)
  useEffect(
    () => () => {
      if (timer.current) {
        clearTimeout(timer.current);
        commitRef.current(c.id, latest.current);
      }
    },
    [c.id],
  );
  const change = (v: number, delay: number) => {
    setLocal(v);
    latest.current = v;
    if (timer.current) clearTimeout(timer.current);
    timer.current = setTimeout(() => {
      timer.current = null;
      onCommit(c.id, v);
    }, delay);
  };
  const inputId = `ctl-${c.id}`;
  const offline = useOffline();
  const off = c.inactive || offline; // controls are applied on the daemon: nothing to adjust while disconnected
  const statusText = offline ? 'Needs a connection' : c.inactive ? 'Off while automatic mode is on' : status?.state === 'saving' ? 'Applying…' : status?.state === 'ok' ? 'Applied' : status?.state === 'error' ? status.message : '';
  const note = (
    <span className={`small ${status?.state === 'error' ? 'bad' : 'muted'}`} aria-live="polite" style={{ marginLeft: 8 }}>
      {statusText}
    </span>
  );
  const display = c.unit === 'us' ? `${fmtNum(local / 1000, 2)} ms` : `${fmtNum(local, c.step < 1 ? 2 : 0)}${c.unit ? ` ${c.unit}` : ''}`;
  return (
    <div className="slider-row">
      {c.type === 'bool' ? (
        <label className="check">
          <span>
            {c.name}
            {note}
          </span>
          <input id={inputId} type="checkbox" checked={local !== 0} disabled={off} onChange={(e) => change(e.target.checked ? 1 : 0, 0)} />
        </label>
      ) : c.type === 'menu' ? (
        <Field
          label={
            <>
              {c.name}
              {note}
            </>
          }
          htmlFor={inputId}
        >
          {({ id }) => (
            <select id={id} className="select" value={String(local)} disabled={off} onChange={(e) => change(Number(e.target.value), 0)}>
              {(c.menu ?? []).map((m) => (
                <option key={m.value} value={String(m.value)}>
                  {m.label}
                </option>
              ))}
            </select>
          )}
        </Field>
      ) : (
        <>
          <div className="row-top">
            <label htmlFor={inputId}>
              {c.name}
              {note}
            </label>
            <span className="mono">{display}</span>
          </div>
          <input id={inputId} type="range" min={c.min} max={c.max} step={c.step || 1} value={local} disabled={off} onChange={(e) => change(Number(e.target.value), 250)} />
        </>
      )}
    </div>
  );
}

// ---------- editor ----------

function CameraEditor({ cam, onSaved }: { cam: Camera; onSaved: (c: Camera) => void }) {
  const notify = useToast();
  const base = cam.config;
  const [draft, setDraft] = useState<CameraConfig>(base);
  const [prevBase, setPrevBase] = useState<CameraConfig>(base);
  if (prevBase !== base) {
    setPrevBase(base);
    if (!deepEqual(prevBase, base)) setDraft(base); // saved or changed elsewhere
  }
  const [idsText, setIdsText] = useState(() => base.detector.allowedIds.join(', '));
  const [invalid, setInvalid] = useState(0);
  const [saving, setSaving] = useState(false);
  const [saveError, setSaveError] = useState<string | undefined>(undefined);
  const [controls, setControls] = useState<Control[]>(cam.controls);
  const [ctlStatus, setCtlStatus] = useState<Record<string, CtrlStatus>>({});
  const offline = useOffline();
  const [confirmForget, setConfirmForget] = useState(false);
  const [forgetError, setForgetError] = useState<string | undefined>(undefined);

  const set = useCallback((path: string[], v: unknown) => {
    setDraft((d) => setPath(d, path, v));
    setSaveError(undefined);
  }, []);

  const dirty = !deepEqual(draft, base);
  useUnsavedGuard(dirty);
  const idsParsed = parseIds(idsText);
  const nickOk = NICK.test(draft.nickname);

  const discard = () => {
    setDraft(base);
    setIdsText(base.detector.allowedIds.join(', '));
    setSaveError(undefined);
  };

  const save = async () => {
    setSaving(true);
    setSaveError(undefined);
    try {
      const patch = streamPatch(diffPatch(base, draft)) ?? {};
      const updated = await api.saveCameraConfig(cam.id, patch);
      onSaved(updated);
      notify('success', 'Camera settings saved');
    } catch (e) {
      setSaveError(errorMessage(e));
    } finally {
      setSaving(false);
    }
  };

  const commitControl = useCallback(
    (id: string, value: number) => {
      setCtlStatus((s) => ({ ...s, [id]: { state: 'saving' } }));
      api.saveControls(cam.id, { [id]: value }).then(
        (list) => {
          if (Array.isArray(list) && list.length) setControls(list);
          setCtlStatus((s) => ({ ...s, [id]: { state: 'ok' } }));
        },
        (e: unknown) => setCtlStatus((s) => ({ ...s, [id]: { state: 'error', message: errorMessage(e) } })),
      );
    },
    [cam.id],
  );

  const modes = useMemo(() => {
    const list = [...cam.modes];
    if (!list.some((m) => modeKey(m) === modeKey(draft.mode))) list.unshift(draft.mode);
    return list;
  }, [cam.modes, draft.mode]);

  const status = cam.status;
  const t = draft.robotToCamera;
  const d = draft.detector;
  const p = draft.pose;
  const supportsTracking = draft.tracking !== undefined; // an older daemon does not send it
  const tr = trackingOf(draft);
  const [showWindows, setShowWindows] = useStoredFlag('orion.searchWindows', false);

  const forget = async () => {
    try {
      await api.forgetCamera(cam.id);
      setConfirmForget(false);
      notify('success', `Forgot ${base.nickname}`);
      navigate('cameras');
      onSaved({ ...cam, configured: false, config: { ...base, enabled: false } });
    } catch (e) {
      setForgetError(errorMessage(e));
    }
  };

  const problem = invalid > 0 || !nickOk || idsParsed === undefined ? 'Fix the highlighted fields to save.' : undefined;

  return (
    <FormScope onInvalidCount={setInvalid}>
      <div className="cols cam-cols">
        <div className="stack-24 cam-main">
          <div className="cam-name-row">
            <div className="cam-name">
              <Field label="Name" error={nickOk ? undefined : 'Use 1 to 32 letters, digits, - or _'}>
                {({ id, describedBy, invalid: inv }) => <input id={id} className="input" value={draft.nickname} aria-describedby={describedBy} aria-invalid={inv || undefined} onChange={(e) => set(['nickname'], e.target.value)} />}
              </Field>
            </div>
            <div className="cam-calibrated">
              {offline ? <StaleTag /> : status.calibrated ? <Status tone="ok">Calibrated for {fmtRes(status.mode ?? draft.mode)}</Status> : <Status tone="warn">Not calibrated for this resolution</Status>}
            </div>
          </div>

          <Preview camera={cam.id} streaming={status.streaming} offlineReason={status.error ?? (status.connected ? null : 'Camera disconnected')} scale={draft.stream.scale} fps={Math.min(30, draft.stream.maxFps)} quality={draft.stream.quality} className="cam-edit-video" label="Live camera view" tagDistance searchWindows={showWindows && supportsTracking && tr.enabled}>
            <div className="chip" aria-label="Frame rate and latency">
              {fmtNum(status.fps, 1)} fps · {fmtNum(status.latencyMs.total, 1)} ms
            </div>
          </Preview>

          <TrackingReadout tracking={status.tracking} streaming={status.streaming} searchWindows={showWindows} onSearchWindows={supportsTracking ? setShowWindows : undefined} />

          <Card title="Detection">
            {supportsTracking ? (
              <RowSwitch
                className="track-switch"
                label="Tag tracking"
                checked={tr.enabled}
                onChange={(v) => set(['tracking', 'enabled'], v)}
                hint="When on, Orion searches only around tags it already sees and sweeps the rest of the frame in the background. Tags it is following are detected exactly as before; a newly appearing tag can be seen a few frames later. Turn off to scan the whole frame every time."
              />
            ) : (
              <div className="row-note-block small muted">Tag tracking is not available: this oriond is too old to report it. Every frame is scanned in full.</div>
            )}
            {supportsTracking && draft.tracking?.mapGuided !== undefined && (
              <RowSwitch
                className="map-switch"
                label="Map-guided"
                checked={tr.mapGuided ?? true}
                disabled={!tr.enabled}
                onChange={(v) => set(['tracking', 'mapGuided'], v)}
                hint="Uses the field layout and the robot's pose (or this camera's last pose turned by the gyro) to predict where tags will appear, so tags entering the view are found at once. It only decides where to look: reported tags are unchanged, and a wrong robot pose costs time, not accuracy."
              />
            )}
            {supportsTracking && draft.tracking?.mapTrusted !== undefined && (
              <RowSwitch
                className="map-trust-switch"
                label="Trust the map (experimental)"
                checked={tr.mapTrusted ?? false}
                disabled={!tr.enabled || tr.mapGuided === false}
                onChange={(v) => set(['tracking', 'mapTrusted'], v)}
                hint="Test mode. While the map's predictions match what the camera sees, skip the background sweep and look only where tags are predicted or followed, with a full safety scan every few frames. A tag the field layout does not predict can go unseen until the next safety scan. Needs Map-guided on. Leave off for competition."
              />
            )}
            <RowSelect
              label="Tag family"
              value={d.family}
              onChange={(v) => set(['detector', 'family'], v)}
              options={[
                { value: 'tag36h11', label: '36h11' },
                { value: 'tag16h5', label: '16h5' },
                { value: 'tag25h9', label: '25h9' },
              ]}
              hint="36h11 is the family used in FRC."
            />
            <RowNum label="Tag size (mm)" value={p.tagSizeM * 1000} min={10} max={2000} decimals={1} onChange={(v) => set(['pose', 'tagSizeM'], Math.round(v * 10) / 10 / 1000)} />
            <RowNum label="Decimation" hint="1 detects at full resolution; higher is faster but misses small tags." value={d.quadDecimate} min={1} max={8} decimals={2} onChange={(v) => set(['detector', 'quadDecimate'], v)} />
            <RowCheck label="Sub-pixel corners" checked={d.subpixelRefine} onChange={(v) => set(['detector', 'subpixelRefine'], v)} />
            <RowCheck label="Refine edges" checked={d.refineEdges} onChange={(v) => set(['detector', 'refineEdges'], v)} />
            <RowText
              label="Only these tag IDs"
              value={idsText}
              placeholder="all"
              hint="Comma separated. Leave empty to use every tag."
              error={idsParsed === undefined ? 'Use whole numbers from 0 to 4095, separated by commas' : undefined}
              onChange={(v) => {
                setIdsText(v);
                const parsed = parseIds(v);
                if (parsed) set(['detector', 'allowedIds'], parsed);
              }}
            />
            <Disclosure label="Advanced detection" className="advanced">
              <RowNum label="Max bit errors" value={d.maxHamming} min={0} max={3} integer onChange={(v) => set(['detector', 'maxHamming'], v)} />
              <RowNum label="Min margin" hint="Minimum decision margin; weaker detections are dropped." value={d.minDecisionMargin} min={0} max={1000} decimals={1} onChange={(v) => set(['detector', 'minDecisionMargin'], v)} />
              <RowNum label="Min tag side (px)" value={d.minTagSidePx} min={1} max={2000} decimals={1} onChange={(v) => set(['detector', 'minTagSidePx'], v)} />
              {d.minWhiteBlackDiff !== undefined && (
                <RowNum label="Min edge contrast" hint="Brightness difference (0-255) a tag edge needs. Higher ignores sensor noise and is much faster; 50 and up starts to miss faint tags." value={d.minWhiteBlackDiff} min={0} max={255} integer onChange={(v) => set(['detector', 'minWhiteBlackDiff'], v)} />
              )}
              <RowNum label="Sharpening" hint="Decode sharpening." value={d.decodeSharpening} min={0} max={5} decimals={2} onChange={(v) => set(['detector', 'decodeSharpening'], v)} />
              <RowNum label="Blur sigma" value={d.quadSigma} min={-5} max={5} decimals={2} onChange={(v) => set(['detector', 'quadSigma'], v)} />
              <RowNum label="Detector threads" value={d.threads} min={1} max={8} integer onChange={(v) => set(['detector', 'threads'], v)} />
              {supportsTracking && (
                <div className="subgroup" role="group" aria-labelledby="track-adv-h">
                  <h3 id="track-adv-h" className="subhead">
                    Tag tracking
                  </h3>
                  {!tr.enabled && <div className="row-note-block small muted">Tag tracking is switched off, so these values are not used. They are kept.</div>}
                  {TRACKING_FIELDS.map((f) => (
                    <RowNum
                      key={f.key}
                      label={f.unit ? `${f.label} (${f.unit})` : f.label}
                      hint={
                        <>
                          {f.hint} <span className="range">Range {f.min}–{f.max}.</span>
                        </>
                      }
                      value={tr[f.key]}
                      min={f.min}
                      max={f.max}
                      integer={f.integer}
                      decimals={f.decimals}
                      disabled={!tr.enabled}
                      onChange={(v) => set(['tracking', f.key], v)}
                    />
                  ))}
                  <RowSwitch label="Always re-scan a lost tag" checked={tr.strictRerun} onChange={(v) => set(['tracking', 'strictRerun'], v)} disabled={!tr.enabled} hint={STRICT_RERUN_HINT} />
                  {draft.tracking?.mapGuided !== undefined &&
                    MAP_GUIDED_FIELDS.map((f) => (
                      <RowNum
                        key={f.key}
                        label={f.unit ? `${f.label} (${f.unit})` : f.label}
                        hint={
                          <>
                            {f.hint} <span className="range">Range {f.min}–{f.max}.</span>
                          </>
                        }
                        value={Number(tr[f.key] ?? 0)}
                        min={f.min}
                        max={f.max}
                        integer={f.integer}
                        decimals={f.decimals}
                        disabled={!tr.enabled || tr.mapGuided === false}
                        onChange={(v) => set(['tracking', f.key], v)}
                      />
                    ))}
                </div>
              )}
            </Disclosure>
          </Card>
          <Card title="Pose">
            <RowCheck label="Combine tags" checked={p.multiTag} onChange={(v) => set(['pose', 'multiTag'], v)} />
            <RowSelect
              label="Use gyro heading"
              value={p.headingConstrained}
              onChange={(v) => set(['pose', 'headingConstrained'], v)}
              options={[
                { value: 'off', label: 'Off' },
                { value: 'auto', label: 'Auto' },
                { value: 'always', label: 'Always' },
              ]}
            />
            <RowNum label="Max ambiguity" value={p.maxAmbiguity} min={0} max={1} decimals={3} onChange={(v) => set(['pose', 'maxAmbiguity'], v)} />
            <RowNum label="Max tag distance (m)" value={p.maxTagDistanceM} min={0.1} max={100} decimals={2} onChange={(v) => set(['pose', 'maxTagDistanceM'], v)} />
            {p.weightedSolve !== undefined && (
              <>
                <RowSwitch
                  label="Weighted solve"
                  checked={p.weightedSolve}
                  onChange={(v) => set(['pose', 'weightedSolve'], v)}
                  hint="Trusts each tag corner by how sharply the detector located it, and sends the robot a real uncertainty with every pose (std devs and correlations). Off: every corner counts the same and std devs come from a distance rule, as in 0.2."
                />
                <RowNum label="Corner model error (px)" hint="Added to every corner's uncertainty for calibration and tag placement error." value={p.modelSigmaPx ?? 0.25} min={0} max={10} decimals={2} disabled={!p.weightedSolve} onChange={(v) => set(['pose', 'modelSigmaPx'], v)} />
                <RowNum label="Gyro heading error (°)" hint="Used for the uncertainty of gyro-constrained poses." value={p.headingSigmaDeg ?? 0.5} min={0} max={45} decimals={2} disabled={!p.weightedSolve} onChange={(v) => set(['pose', 'headingSigmaDeg'], v)} />
              </>
            )}
          </Card>
          <Card title="Timing" live>
            <Kv k="Timestamp source" ui>
              {status.timestampSource === 'kernel' ? 'Kernel, start of frame' : 'Dequeue time (estimated)'}
            </Kv>
            <RowNum label="Sensor delay (ms)" value={draft.sensorLatencyMs} min={0} max={100} decimals={2} onChange={(v) => set(['sensorLatencyMs'], v)} />
            <Kv k="Frames dropped">{status.droppedFrames}</Kv>
            <Kv k="Capture rate">{fmtNum(status.captureFps, 1)} fps</Kv>
            <Kv k="Latency p99">{fmtNum(status.latencyP99Ms, 1)} ms</Kv>
          </Card>
        </div>

        <div className="stack-24 cam-side">
          <Card title="Video mode" stack>
            <Field label="Resolution, rate and format" htmlFor="mode">
              {({ id }) => (
                <select
                  id={id}
                  className="select"
                  value={modeKey(draft.mode)}
                  disabled={modes.length <= 1}
                  onChange={(e) => {
                    const m = modes.find((x) => modeKey(x) === e.target.value);
                    if (m) set(['mode'], m);
                  }}
                >
                  {modes.map((m) => (
                    <option key={modeKey(m)} value={modeKey(m)}>
                      {fmtMode(m)}
                    </option>
                  ))}
                </select>
              )}
            </Field>
            {controls.length === 0 && <div className="small muted">This camera reports no adjustable controls.</div>}
            {controls.map((c) => (
              <ControlField key={c.id} c={c} onCommit={commitControl} status={ctlStatus[c.id]} />
            ))}
            {controls.length > 0 && <div className="small muted">Controls apply right away. Short exposure keeps tags sharp while the robot moves. Raise gain before exposure if the image is too dark.</div>}
          </Card>

          <Card title="Camera position on robot" stack>
            <div className="form-grid two">
              {(
                [
                  ['x', 'Forward (m)'],
                  ['y', 'Left (m)'],
                  ['z', 'Up (m)'],
                  ['rollDeg', 'Roll (°)'],
                  ['pitchDeg', 'Pitch (°)'],
                  ['yawDeg', 'Yaw (°)'],
                ] as const
              ).map(([k, label]) => (
                <Field key={k} label={label}>
                  {({ id, describedBy }) => <NumInput id={id} aria-describedby={describedBy} value={t[k]} min={k.endsWith('Deg') ? -360 : -100} max={k.endsWith('Deg') ? 360 : 100} decimals={k.endsWith('Deg') ? 1 : 3} onChange={(v) => set(['robotToCamera', k], v)} />}
                </Field>
              ))}
            </div>
            <div className="small muted">Measured from the robot centre on the floor. Forward, left and up are positive. Robot code can override these values.</div>
          </Card>

          <PreviewStreamCard
            camera={cam.id}
            stream={draft.stream}
            mode={status.mode ?? draft.mode}
            onPreset={(p) => set(['stream'], withPreset(draft.stream, p))}
            onValue={(k, v) => set(['stream', k], v)}
          />
          <Card title="Camera" stack>
            <RowCheck label="Enabled" checked={draft.enabled} onChange={(v) => set(['enabled'], v)} />
            <Kv k="Source">
              <span className="src-val">
                <span className="mono src-text" title={draft.source}>
                  {middleTruncate(draft.source)}
                </span>
                <CopyButton text={draft.source} what="source" />
              </span>
            </Kv>
            <Kv k="Device" ui>
              {cam.device.name || '—'}
            </Kv>
            <div>
              <Button variant="danger" needsDaemon onClick={() => setConfirmForget(true)}>
                Forget this camera
              </Button>
            </div>
          </Card>
        </div>
      </div>

      <DirtyBar dirty={dirty} saving={saving} error={saveError} problem={problem} onSave={save} onDiscard={discard} label="Unsaved camera changes" />
      {confirmForget && (
        <ConfirmDialog
          title={`Forget ${base.nickname}?`}
          body="Its saved settings are removed and detection for this camera stops. Its calibration files are kept. The camera shows up as a new device if it is still plugged in."
          confirmLabel="Forget camera"
          destructive
          error={forgetError}
          onCancel={() => {
            setConfirmForget(false);
            setForgetError(undefined);
          }}
          onConfirm={forget}
        />
      )}
    </FormScope>
  );
}

const PRESET_BLURB: Record<StreamPreset, string> = {
  low: 'Smallest picture. Best for a congested radio.',
  medium: 'Good for Overview thumbnails and a shared link.',
  high: 'The default: sharp enough to check tags at a glance.',
  full: 'Full resolution at the best quality. Home use: a field radio cannot carry it.',
  custom: 'Set the frame rate, downscale and quality yourself.',
};

/**
 * How previews of this camera look: a preset (or custom numbers) is the most the daemon will ever send; while a bandwidth
 * budget is in force it may send less, and the card says what it is showing right now and why.
 */
function PreviewStreamCard({ camera, stream, mode, onPreset, onValue }: { camera: string; stream: CameraConfig['stream']; mode: VideoMode; onPreset: (p: StreamPreset) => void; onValue: (k: 'maxFps' | 'scale' | 'quality', v: number) => void }) {
  const net = useLive((s) => s.status?.network);
  const offline = useOffline();
  const hasPreset = stream.preset !== undefined; // an older daemon has no presets: just the three numbers
  const preset = presetOf(stream);
  const live = streamFor(net, camera);
  const sz = previewSize(mode, stream.scale);
  return (
    <Card title="Preview stream">
      {hasPreset && (
        <RowSelect
          label="Quality preset"
          value={preset}
          onChange={(v) => onPreset(v as StreamPreset)}
          options={[...PRESET_ORDER.map((p) => ({ value: p, label: presetLabel(p) })), { value: 'custom', label: 'Custom' }]}
          hint={
            <>
              {preset !== 'custom' && STREAM_PRESETS[preset] && (
                <span className="mono">
                  {sz ? `${sz.w} × ${sz.h}` : `1/${stream.scale} size`}, up to {stream.maxFps} fps, quality {stream.quality}.{' '}
                </span>
              )}
              {PRESET_BLURB[preset]}
            </>
          }
        />
      )}
      {(!hasPreset || preset === 'custom') && (
        <>
          <RowNum label="Max frame rate" value={stream.maxFps} min={1} max={120} decimals={0} integer onChange={(v) => onValue('maxFps', v)} />
          <RowNum label="Downscale" hint="1 to 8; higher is a smaller picture." value={stream.scale} min={1} max={8} integer onChange={(v) => onValue('scale', v)} />
          <RowNum label="JPEG quality" value={stream.quality} min={10} max={100} integer onChange={(v) => onValue('quality', v)} />
        </>
      )}
      {live && !live.loopback && (
        <div className="stream-now live-dim" aria-label="Preview right now">
          <Kv k="Asked for">{fmtPreview(mode, live.requested)}</Kv>
          <Kv k="Showing now">{fmtPreview(mode, live.effective)}</Kv>
          <div className="small stream-now-t">
            {offline ? (
              <span className="muted">Last known state.</span>
            ) : isReduced(live) ? (
              <Status tone="neutral">Reduced to fit the bandwidth budget</Status>
            ) : (
              <span className="muted">As asked for.</span>
            )}
          </div>
        </div>
      )}
    </Card>
  );
}

function fmtRes(m: { width: number; height: number }) {
  return `${m.width} × ${m.height}`;
}

// ---------- first-time setup of a detected camera ----------

function SetupCard({ cam, onSaved }: { cam: Camera; onSaved: (c: Camera) => void }) {
  const [name, setName] = useState(cam.config.nickname);
  const [busy, setBusy] = useState(false);
  const [error, setError] = useState<string | undefined>(undefined);
  const notify = useToast();
  const ok = NICK.test(name);
  const enable = async () => {
    setBusy(true);
    setError(undefined);
    try {
      const updated = await api.saveCameraConfig(cam.id, { nickname: name, enabled: true });
      onSaved(updated);
      notify('success', `${name} is set up`);
    } catch (e) {
      setError(errorMessage(e));
    } finally {
      setBusy(false);
    }
  };
  return (
    <Card title="Set up this camera" stack className="setup-card">
      <div className="muted">
        {cam.device.name || 'A new camera'} was found at <span className="mono">{cam.config.source.replace(/^v4l2:/, '')}</span>. Give it a name and turn it on. You can change everything else afterwards.
      </div>
      <Field label="Name" error={ok ? undefined : 'Use 1 to 32 letters, digits, - or _'}>
        {({ id, describedBy, invalid }) => <input id={id} className="input" value={name} aria-describedby={describedBy} aria-invalid={invalid || undefined} onChange={(e) => setName(e.target.value)} />}
      </Field>
      <InlineError error={error} />
      <div>
        <Button variant="primary" onClick={enable} busy={busy} disabled={!ok} needsDaemon>
          Set up camera
        </Button>
      </div>
    </Card>
  );
}

// ---------- page ----------

export default function Cameras({ routeId }: { routeId?: string }) {
  useDocumentTitle('Cameras');
  const { cameras, loading, error, reload, setData } = useCameras();
  const liveStatus = useLive((s) => s.status);
  const sel = cameras?.find((c) => c.id === routeId) ?? (routeId ? undefined : cameras?.find((c) => c.config.enabled) ?? cameras?.find((c) => !isNewCamera(c)) ?? cameras?.[0]);

  const replace = useCallback(
    (updated: Camera) => {
      setData((prev) => (prev ? prev.map((c) => (c.id === updated.id ? updated : c)) : prev));
    },
    [setData],
  );

  return (
    <>
      <PageHead
        title="Camera setup"
        sub="Video, exposure and mounting for each camera"
        primary={
          sel && sel.config.enabled ? (
            <LinkButton variant="primary" href={href('calibration', sel.id)} needsDaemon>
              Calibrate
            </LinkButton>
          ) : undefined
        }
      >
        {sel && sel.config.enabled && (
          <LinkButton href={urls.snapshot(sel.id, true)} download={`${sel.status.nickname || sel.id}.jpg`} disabled={!sel.status.streaming} needsDaemon>
            Snapshot
          </LinkButton>
        )}
      </PageHead>
      {error && !cameras ? (
        <ErrorNotice title="Cannot load the cameras" error={error} onRetry={reload} />
      ) : !cameras ? (
        <Loading label={loading ? 'Loading cameras…' : 'Waiting…'} />
      ) : cameras.length === 0 ? (
        <Card>
          <div className="empty">
            No cameras found. Plug a USB camera into the coprocessor; it appears here within a few seconds.
            <div style={{ marginTop: 12 }}>
              <Button onClick={reload}>Check again</Button>
            </div>
          </div>
        </Card>
      ) : (
        <>
          <div className="tiles" role="group" aria-label="Cameras">
            {cameras.map((c) => {
              const live = liveStatus?.cameras.find((x) => x.id === c.id) ?? c.status;
              const isNew = isNewCamera(c);
              return (
                <button key={c.id} type="button" className={`tile ${isNew ? 'dashed' : ''}`} aria-pressed={sel?.id === c.id} onClick={() => navigate('cameras', c.id)}>
                  <span className="t1">
                    <span>{isNew ? 'New camera found' : c.config.nickname}</span>
                    {isNew ? (
                      <span className="warn small">Not set up</span>
                    ) : c.config.enabled ? (
                      <span className="num live-dim">{fmtNum(live.fps, 1)} fps</span>
                    ) : (
                      <span className="muted small">Disabled</span>
                    )}
                  </span>
                  <span className="t2">{[c.device.name || null, shortPath(c.device.usbPath)].filter(Boolean).join(' · ') || c.id}</span>
                </button>
              );
            })}
          </div>
          <div className="small muted tiles-note">
            Cameras are remembered by the USB port they are plugged into. Moving a cable to another port shows up here as a new camera.
          </div>
          {sel ? (
            isNewCamera(sel) ? (
              <SetupCard key={sel.id} cam={sel} onSaved={replace} />
            ) : (
              <CameraEditor key={sel.id} cam={sel} onSaved={replace} />
            )
          ) : (
            <div className="after-tiles">
              <ErrorNotice title="Camera not found" error={`There is no camera called “${routeId}”.`} />
            </div>
          )}
        </>
      )}
    </>
  );
}

function shortPath(p: string): string {
  if (!p) return '';
  const m = /usb-\d+(?:[:.]\d+)+/.exec(p);
  return m ? m[0] : p.length > 28 ? `…${p.slice(-28)}` : p;
}
