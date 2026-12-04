import { useCallback, useEffect, useMemo, useRef, useState } from 'react';
import { api, errorMessage, urls } from '../api/client';
import type { Camera, CameraConfig, Control, VideoMode } from '../api/types';
import { deepEqual, diffPatch, setPath } from '../lib/diff';
import { fmtMode, fmtNum } from '../lib/format';
import { useDocumentTitle } from '../lib/hooks';
import { href, navigate } from '../lib/route';
import { useLive } from '../state/context';
import { useCameras } from '../state/data';
import { FormScope, NumInput, RowCheck, RowNum, RowSelect, RowText } from '../ui/form';
import { ConfirmDialog } from '../ui/Modal';
import { Preview } from '../ui/Preview';
import { Button, Card, ErrorNotice, Field, InlineError, Kv, Loading, PageHead, Status } from '../ui/primitives';
import { useToast } from '../ui/Toasts';

const NICK = /^[A-Za-z0-9_-]{1,32}$/;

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
  const statusText = c.inactive ? 'Off while automatic mode is on' : status?.state === 'saving' ? 'Applying…' : status?.state === 'ok' ? 'Applied' : status?.state === 'error' ? status.message : '';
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
          <input id={inputId} type="checkbox" checked={local !== 0} disabled={c.inactive} onChange={(e) => change(e.target.checked ? 1 : 0, 0)} />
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
            <select id={id} className="select" value={String(local)} disabled={c.inactive} onChange={(e) => change(Number(e.target.value), 0)}>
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
          <input id={inputId} type="range" min={c.min} max={c.max} step={c.step || 1} value={local} disabled={c.inactive} onChange={(e) => change(Number(e.target.value), 250)} />
        </>
      )}
    </div>
  );
}

// ---------- editor ----------

function CameraEditor({ cam, onSaved, onDirty }: { cam: Camera; onSaved: (c: Camera) => void; onDirty: (d: boolean) => void }) {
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
  const [confirmForget, setConfirmForget] = useState(false);
  const [forgetError, setForgetError] = useState<string | undefined>(undefined);

  const set = useCallback((path: string[], v: unknown) => {
    setDraft((d) => setPath(d, path, v));
    setSaveError(undefined);
  }, []);

  const dirty = !deepEqual(draft, base);
  useEffect(() => {
    onDirty(dirty);
    return () => onDirty(false);
  }, [dirty, onDirty]);
  const idsParsed = parseIds(idsText);
  const nickOk = NICK.test(draft.nickname);
  const canSave = dirty && invalid === 0 && nickOk && idsParsed !== undefined && !saving;

  const discard = () => {
    setDraft(base);
    setIdsText(base.detector.allowedIds.join(', '));
    setSaveError(undefined);
  };

  const save = async () => {
    setSaving(true);
    setSaveError(undefined);
    try {
      const patch = diffPatch(base, draft) ?? {};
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

  const forget = async () => {
    try {
      await api.forgetCamera(cam.id);
      setConfirmForget(false);
      notify('success', `Forgot ${base.nickname}`);
      navigate('cameras');
      onSaved({ ...cam, config: { ...base, enabled: false } });
    } catch (e) {
      setForgetError(errorMessage(e));
    }
  };

  return (
    <FormScope onInvalidCount={setInvalid}>
      <div className="cols" style={{ marginTop: 32 }}>
        <div className="stack-24" style={{ flex: '3 1 480px' }}>
          <div style={{ display: 'flex', flexWrap: 'wrap', alignItems: 'flex-end', justifyContent: 'space-between', gap: '12px 16px' }}>
            <div style={{ flex: '0 1 280px', minWidth: 200 }}>
              <Field label="Name" error={nickOk ? undefined : 'Use 1 to 32 letters, digits, - or _'}>
                {({ id, describedBy, invalid: inv }) => <input id={id} className="input" value={draft.nickname} aria-describedby={describedBy} aria-invalid={inv || undefined} onChange={(e) => set(['nickname'], e.target.value)} />}
              </Field>
            </div>
            <div style={{ display: 'flex', alignItems: 'center', minHeight: 44 }}>
              {status.calibrated ? <Status tone="ok">Calibrated for {fmtRes(status.mode ?? draft.mode)}</Status> : <Status tone="warn">Not calibrated for this resolution</Status>}
            </div>
          </div>

          <Preview camera={cam.id} streaming={status.streaming} offlineReason={status.error ?? (status.connected ? null : 'Camera disconnected')} scale={draft.stream.scale} fps={Math.min(30, draft.stream.maxFps)} className="cam-edit-video" label="Live camera view" tagDistance>
            <div className="chip" aria-label="Frame rate and latency">
              {fmtNum(status.fps, 1)} fps · {fmtNum(status.latencyMs.total, 1)} ms
            </div>
          </Preview>

          <div className="cards-2" style={{ gridTemplateColumns: 'repeat(auto-fit, minmax(min(260px, 100%), 1fr))' }}>
            <Card title="Detection">
              <RowSelect
                label="Tag family"
                value={d.family}
                onChange={(v) => set(['detector', 'family'], v)}
                options={[
                  { value: 'tag36h11', label: '36h11 (FRC)' },
                  { value: 'tag16h5', label: '16h5' },
                  { value: 'tag25h9', label: '25h9' },
                ]}
              />
              <RowNum label="Tag size (mm)" value={p.tagSizeM * 1000} min={10} max={2000} decimals={1} onChange={(v) => set(['pose', 'tagSizeM'], Math.round(v * 10) / 10 / 1000)} />
              <RowNum label="Decimation" hint="1 detects at full resolution; higher is faster but misses small tags." value={d.quadDecimate} min={1} max={8} decimals={2} onChange={(v) => set(['detector', 'quadDecimate'], v)} />
              <RowCheck label="Sub-pixel corners" checked={d.subpixelRefine} onChange={(v) => set(['detector', 'subpixelRefine'], v)} />
              <RowCheck label="Refine edges" checked={d.refineEdges} onChange={(v) => set(['detector', 'refineEdges'], v)} />
              <RowNum label="Bits corrected, max" value={d.maxHamming} min={0} max={3} integer onChange={(v) => set(['detector', 'maxHamming'], v)} />
              <RowNum label="Min decision margin" value={d.minDecisionMargin} min={0} max={1000} decimals={1} onChange={(v) => set(['detector', 'minDecisionMargin'], v)} />
              <RowNum label="Min tag side (px)" value={d.minTagSidePx} min={1} max={2000} decimals={1} onChange={(v) => set(['detector', 'minTagSidePx'], v)} />
              <RowNum label="Decode sharpening" value={d.decodeSharpening} min={0} max={5} decimals={2} onChange={(v) => set(['detector', 'decodeSharpening'], v)} />
              <RowNum label="Blur sigma" value={d.quadSigma} min={-5} max={5} decimals={2} onChange={(v) => set(['detector', 'quadSigma'], v)} />
              <RowNum label="Detector threads" value={d.threads} min={1} max={8} integer onChange={(v) => set(['detector', 'threads'], v)} />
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
            </Card>
            <div className="stack-24">
              <Card title="Pose">
                <RowCheck label="Combine tags (multi-tag)" checked={p.multiTag} onChange={(v) => set(['pose', 'multiTag'], v)} />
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
              </Card>
              <Card title="Timing">
                <Kv k="Timestamp source" ui>
                  {status.timestampSource === 'kernel' ? 'Kernel, start of frame' : 'Dequeue time (estimated)'}
                </Kv>
                <RowNum label="Sensor delay (ms)" value={draft.sensorLatencyMs} min={0} max={100} decimals={2} onChange={(v) => set(['sensorLatencyMs'], v)} />
                <Kv k="Frames dropped">{status.droppedFrames}</Kv>
                <Kv k="Capture rate">{fmtNum(status.captureFps, 1)} fps</Kv>
                <Kv k="Latency p99">{fmtNum(status.latencyP99Ms, 1)} ms</Kv>
              </Card>
              <Card title="Preview stream">
                <RowNum label="Max frame rate" value={draft.stream.maxFps} min={1} max={120} decimals={0} integer onChange={(v) => set(['stream', 'maxFps'], v)} />
                <RowNum label="Downscale (1 to 8)" value={draft.stream.scale} min={1} max={8} integer onChange={(v) => set(['stream', 'scale'], v)} />
                <RowNum label="JPEG quality" value={draft.stream.quality} min={10} max={100} integer onChange={(v) => set(['stream', 'quality'], v)} />
              </Card>
            </div>
          </div>
        </div>

        <div className="stack-24" style={{ flex: '2 1 340px' }}>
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

          <Card title="Camera" stack>
            <RowCheck label="Enabled" checked={draft.enabled} onChange={(v) => set(['enabled'], v)} />
            <Kv k="Source">{draft.source}</Kv>
            <Kv k="Device" ui>
              {cam.device.name || '—'}
            </Kv>
            <div>
              <Button variant="danger" onClick={() => setConfirmForget(true)}>
                Forget this camera
              </Button>
            </div>
          </Card>
        </div>
      </div>

      {(dirty || saveError) && (
        <div className="dirty-bar dirty-sticky" role="group" aria-label="Unsaved changes" style={{ marginTop: 24 }}>
          <div className="grow" role="status">
            {saveError ? <span className="bad">Could not save: {saveError}</span> : invalid > 0 || !nickOk || idsParsed === undefined ? 'Fix the highlighted fields to save.' : 'You have unsaved changes.'}
          </div>
          <Button onClick={discard} disabled={saving}>
            Discard
          </Button>
          <Button variant="primary" onClick={save} busy={saving} disabled={!canSave}>
            Save changes
          </Button>
        </div>
      )}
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
    <Card title="Set up this camera" stack style={{ marginTop: 32, maxWidth: 560 }}>
      <div className="muted">
        {cam.device.name || 'A new camera'} was found at <span className="mono">{cam.config.source.replace(/^v4l2:/, '')}</span>. Give it a name and turn it on. You can change everything else afterwards.
      </div>
      <Field label="Name" error={ok ? undefined : 'Use 1 to 32 letters, digits, - or _'}>
        {({ id, describedBy, invalid }) => <input id={id} className="input" value={name} aria-describedby={describedBy} aria-invalid={invalid || undefined} onChange={(e) => setName(e.target.value)} />}
      </Field>
      <InlineError error={error} />
      <div>
        <Button variant="primary" onClick={enable} busy={busy} disabled={!ok}>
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
  const [dirty, setDirty] = useState(false);
  const sel = cameras?.find((c) => c.id === routeId) ?? (routeId ? undefined : cameras?.find((c) => c.config.enabled) ?? cameras?.[0]);

  const replace = useCallback(
    (updated: Camera) => {
      setData((prev) => (prev ? prev.map((c) => (c.id === updated.id ? updated : c)) : prev));
    },
    [setData],
  );

  return (
    <>
      <PageHead title="Camera setup" sub="Video, exposure and mounting for each camera">
        {sel && sel.config.enabled && (
          <>
            <a className="btn" href={urls.snapshot(sel.id, true)} download={`${sel.status.nickname || sel.id}.jpg`} aria-disabled={!sel.status.streaming || undefined}>
              Snapshot
            </a>
            <a className={`btn ${dirty ? '' : 'primary'}`} href={href('calibration', sel.id)}>
              Calibrate
            </a>
          </>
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
              const configured = c.config.enabled;
              return (
                <button key={c.id} type="button" className={`tile ${configured ? '' : 'dashed'}`} aria-pressed={sel?.id === c.id} onClick={() => navigate('cameras', c.id)}>
                  <span className="t1">
                    <span>{configured ? c.config.nickname : 'New camera found'}</span>
                    {configured ? (
                      <span className="num">{fmtNum(live.fps, 1)} fps</span>
                    ) : (
                      <span className="warn small">Not set up</span>
                    )}
                  </span>
                  <span className="t2">{[c.device.name || null, shortPath(c.device.usbPath)].filter(Boolean).join(' · ') || c.id}</span>
                </button>
              );
            })}
          </div>
          <div className="small muted" style={{ marginTop: 12 }}>
            Cameras are remembered by the USB port they are plugged into. Moving a cable to another port shows up here as a new camera.
          </div>
          {sel ? (
            sel.config.enabled ? (
              <CameraEditor key={sel.id} cam={sel} onSaved={replace} onDirty={setDirty} />
            ) : (
              <SetupCard key={sel.id} cam={sel} onSaved={replace} />
            )
          ) : (
            <div style={{ marginTop: 32 }}>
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
