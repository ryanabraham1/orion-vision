import { useCallback, useEffect, useMemo, useRef, useState } from 'react';
import { api, errorMessage, urls } from '../api/client';
import type { Camera, CameraConfig, CameraStatus, Control, Model, VideoMode } from '../api/types';
import { deepEqual, diffPatch, rebase, setPath } from '../lib/diff';
import { fmtMode, fmtNum, middleTruncate } from '../lib/format';
import { useAsync, useDocumentTitle, useStoredFlag } from '../lib/hooks';
import { PRESET_ORDER, STREAM_PRESETS, fmtPreview, isReduced, presetLabel, presetOf, previewSize, streamFor, streamPatch, withPreset } from '../lib/network';
import type { StreamPreset } from '../api/types';
import { hashParam, href, navigate, useHashTab } from '../lib/route';
import { useUnsavedGuard } from '../lib/guard';
import { useLive, useOffline } from '../state/context';
import { useCameras } from '../state/data';
import { changedLabel, DefaultsBar, FormScope, NumInput, RowNum, RowSelect, RowSwitch, RowText } from '../ui/form';
import { ConfirmDialog } from '../ui/Modal';
import { Preview } from '../ui/Preview';
import { DirtyBar } from '../ui/DirtyBar';
import { Button, Card, Disclosure, ErrorNotice, Field, InlineError, Kv, LinkButton, Loading, MenuButton, PageHead, StaleTag, Status, TabPanel, Tabs, type TabSpec } from '../ui/primitives';
import { CopyButton } from '../ui/CopyButton';
import { FocusCard } from '../ui/FocusCard';
import { TrackingReadout } from '../ui/TrackingReadout';
import { ObjectDetectionCard, ObjectListCard, ObjectStatusCard, ObjectsUnsupported } from '../ui/ObjectDetection';
import { MAP_GUIDED_DEFAULTS, MAP_GUIDED_FIELDS, SPEEDUP_TEXT, STRICT_RERUN_HINT, TRACKING_DEFAULTS, TRACKING_FIELDS, patternFitRuns, searchModeOf, trackingOf, trackingSwitchPatch, type MapGuidedField, type MapGuidedKey, type TrackingField, type TrackingSwitch, type TrackingTuningKey } from '../lib/tracking';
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
          <input id={inputId} className="switch" type="checkbox" role="switch" checked={local !== 0} disabled={off} onChange={(e) => change(e.target.checked ? 1 : 0, 0)} />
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

type CamTab = 'image' | 'detection' | 'speed' | 'objects' | 'pose' | 'stats';
const CAM_TAB_IDS: readonly CamTab[] = ['image', 'detection', 'speed', 'objects', 'pose', 'stats'];

type DetectorAdvancedKey = 'maxHamming' | 'minDecisionMargin' | 'minTagSidePx' | 'minWhiteBlackDiff' | 'decodeSharpening' | 'quadSigma' | 'threads';
/** oriond's defaults (daemon/src/config/types.h DetectorCfg). */
const DETECTOR_ADVANCED_DEFAULTS: Record<DetectorAdvancedKey, number> = {
  maxHamming: 1,
  minDecisionMargin: 30,
  minTagSidePx: 6,
  minWhiteBlackDiff: 25,
  decodeSharpening: 0.25,
  quadSigma: 0,
  threads: 2,
};

function CameraEditor({ cam, onSaved }: { cam: Camera; onSaved: (c: Camera) => void }) {
  const notify = useToast();
  const base = cam.config;
  const [draft, setDraft] = useState<CameraConfig>(base);
  const [prevBase, setPrevBase] = useState<CameraConfig>(base);
  if (prevBase !== base) {
    setPrevBase(base);
    if (!deepEqual(prevBase, base)) setDraft((d) => rebase(prevBase, d, base)); // changed elsewhere: unsaved edits stay
  }
  const [idsText, setIdsText] = useState(() => base.detector.allowedIds.join(', '));
  const [invalid, setInvalid] = useState(0);
  const [tabInvalid, setTabInvalid] = useState<Record<CamTab, number>>({ image: 0, detection: 0, speed: 0, objects: 0, pose: 0, stats: 0 });
  const [saving, setSaving] = useState(false);
  const [saveError, setSaveError] = useState<string | undefined>(undefined);
  const [controls, setControls] = useState<Control[]>(cam.controls);
  const [prevControls, setPrevControls] = useState<Control[]>(cam.controls);
  if (prevControls !== cam.controls) {
    setPrevControls(cam.controls);
    if (cam.controls.length) setControls(cam.controls); // empty while the camera is not open
  }
  const [ctlStatus, setCtlStatus] = useState<Record<string, CtrlStatus>>({});
  const offline = useOffline();
  const [confirmForget, setConfirmForget] = useState(false);
  const [forgetError, setForgetError] = useState<string | undefined>(undefined);
  const [tab, setTab] = useHashTab(CAM_TAB_IDS, 'image');

  const set = useCallback((path: string[], v: unknown) => {
    setDraft((d) => setPath(d, path, v));
    setSaveError(undefined);
  }, []);

  const dirty = !deepEqual(draft, base);
  useUnsavedGuard(dirty);
  const idsParsed = parseIds(idsText);
  if (idsParsed && !deepEqual(idsParsed, draft.detector.allowedIds)) setIdsText(draft.detector.allowedIds.join(', '));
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
      // What was typed while the save ran is not in the answer: it stays, unsaved.
      setPrevBase(updated.config);
      setDraft((d) => rebase(draft, d, updated.config));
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

  const tabCounter = useMemo(() => {
    const out = {} as Record<CamTab, (n: number) => void>;
    for (const t of CAM_TAB_IDS) out[t] = (n: number) => setTabInvalid((s) => (s[t] === n ? s : { ...s, [t]: n }));
    return out;
  }, []);

  const status = cam.status;
  const t = draft.robotToCamera;
  const d = draft.detector;
  const p = draft.pose;
  const supportsTracking = draft.tracking !== undefined; // an older daemon does not send it
  const tr = trackingOf(draft);
  const supportsObjects = draft.objectDetection !== undefined; // an older daemon does not send it
  // the uploaded models, for the model list and its labels; not asked of a daemon that has no object detection
  const models = useAsync<Model[]>((signal) => (supportsObjects ? api.models({ signal }) : Promise.resolve([])), supportsObjects ? 'models' : 'no-models');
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
  const idBase = 'cam';
  const tabs: TabSpec<CamTab>[] = [
    { id: 'image', label: 'Image', flagged: tabInvalid.image > 0 },
    { id: 'detection', label: 'Detection', flagged: tabInvalid.detection > 0 || idsParsed === undefined },
    { id: 'speed', label: 'Speed' },
    { id: 'objects', label: 'Objects', flagged: tabInvalid.objects > 0 },
    { id: 'pose', label: 'Mounting & pose', flagged: tabInvalid.pose > 0 },
    { id: 'stats', label: 'Stats' },
  ];

  // detector "Advanced": count and reset against the daemon defaults (minWhiteBlackDiff only when the daemon has it)
  const advKeys = (Object.keys(DETECTOR_ADVANCED_DEFAULTS) as DetectorAdvancedKey[]).filter((k) => d[k] !== undefined);
  const advChanged = advKeys.filter((k) => d[k] !== DETECTOR_ADVANCED_DEFAULTS[k]).length;
  const resetAdvanced = () => {
    for (const k of advKeys) set(['detector', k], DETECTOR_ADVANCED_DEFAULTS[k]);
  };

  return (
    <FormScope onInvalidCount={setInvalid}>
      <div className="cam-head-row">
        <div className="cam-name">
          <Field label="Name" error={nickOk ? undefined : 'Use 1 to 32 letters, digits, - or _'}>
            {({ id, describedBy, invalid: inv }) => <input id={id} className="input" value={draft.nickname} aria-describedby={describedBy} aria-invalid={inv || undefined} onChange={(e) => set(['nickname'], e.target.value)} />}
          </Field>
        </div>
        <div className="cam-calibrated">
          {offline ? <StaleTag /> : status.calibrated ? <Status tone="ok">Calibrated for {fmtRes(status.mode ?? draft.mode)}</Status> : <Status tone="warn">Not calibrated for this resolution</Status>}
        </div>
        <div className="cam-head-actions">
          <InlineSwitch label="Enabled" checked={draft.enabled} onChange={(v) => set(['enabled'], v)} />
          <MenuButton label="More camera actions" items={[{ label: 'Forget this camera', danger: true, needsDaemon: true, onSelect: () => setConfirmForget(true) }]} />
        </div>
      </div>

      <div className="cam-layout">
        <div className="cam-preview-col">
          <Preview camera={cam.id} streaming={status.streaming} offlineReason={status.error ?? (status.connected ? null : 'Camera disconnected')} scale={draft.stream.scale} fps={Math.min(30, draft.stream.maxFps)} quality={draft.stream.quality} className="cam-edit-video" label="Live camera view" tagDistance searchWindows={showWindows && supportsTracking && tr.enabled}>
            <div className="chip" aria-label="Frame rate and latency">
              {fmtNum(status.fps, 1)} fps · {fmtNum(status.latencyMs.total, 1)} ms
            </div>
          </Preview>
          {(status.pausedByRobot || status.fpsLimit != null) && !offline && (
            <div className="small robot-limit" role="status">
              {status.pausedByRobot ? 'Paused by robot code: no frames are processed.' : `Robot code limits this camera to ${fmtNum(status.fpsLimit ?? 0, 0)} fps.`}
            </div>
          )}
          {supportsTracking && (
            <div className="preview-opts">
              <RowSwitch
                className="win-switch"
                label="Show search windows"
                checked={showWindows}
                onChange={setShowWindows}
                hint={`Outlines where the detector searched on the latest frame.${status.tracking && !status.tracking.enabled ? ' Tracking is off, so nothing is drawn.' : ''}`}
                more="Search windows are solid; the band it sweeps for new tags is dashed. Remembered in this browser, not saved to the camera."
              />
            </div>
          )}
        </div>

        <div className="cam-settings-col">
          <Tabs label="Camera settings" idBase={idBase} tabs={tabs} value={tab} onChange={setTab} />

          <TabPanel idBase={idBase} id="image" active={tab === 'image'}>
            <FormScope onInvalidCount={tabCounter.image}>
              <div className="stack-24">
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
                </Card>
                <Card title="Exposure and gain" stack aside={controls.length > 0 ? <span className="badge-instant">Applies instantly</span> : undefined}>
                  {controls.length === 0 && <div className="small muted">This camera reports no adjustable controls.</div>}
                  {controls.map((c) => (
                    <ControlField key={c.id} c={c} onCommit={commitControl} status={ctlStatus[c.id]} />
                  ))}
                  {controls.length > 0 && <div className="small muted">Not part of Save: each change goes to the camera right away. Short exposure keeps tags sharp while the robot moves; raise gain before exposure if the image is too dark.</div>}
                </Card>
                <FocusCard camera={cam.id} streaming={status.streaming} active={tab === 'image'} />
                <PreviewStreamCard camera={cam.id} stream={draft.stream} mode={status.mode ?? draft.mode} onPreset={(pr) => set(['stream'], withPreset(draft.stream, pr))} onValue={(k, v) => set(['stream', k], v)} />
              </div>
            </FormScope>
          </TabPanel>

          <TabPanel idBase={idBase} id="detection" active={tab === 'detection'}>
            <FormScope onInvalidCount={tabCounter.detection}>
              <div className="stack-24">
                <Card title="Tags">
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
                  <RowNum label="Decimation" hint="1 is full resolution; higher is faster but misses small tags." value={d.quadDecimate} min={1} max={8} decimals={2} onChange={(v) => set(['detector', 'quadDecimate'], v)} />
                  <RowSwitch label="Sub-pixel corners" checked={d.subpixelRefine} onChange={(v) => set(['detector', 'subpixelRefine'], v)} />
                  <RowSwitch label="Refine edges" checked={d.refineEdges} onChange={(v) => set(['detector', 'refineEdges'], v)} />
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
                  <Disclosure label={changedLabel('Advanced detection', advChanged)} className="advanced">
                    <DefaultsBar changed={advChanged} total={advKeys.length} onReset={resetAdvanced} />
                    <RowNum label="Max bit errors" value={d.maxHamming} min={0} max={3} integer onChange={(v) => set(['detector', 'maxHamming'], v)} />
                    <RowNum label="Min margin" hint="Weaker detections are dropped." value={d.minDecisionMargin} min={0} max={1000} decimals={1} onChange={(v) => set(['detector', 'minDecisionMargin'], v)} />
                    <RowNum label="Min tag side (px)" value={d.minTagSidePx} min={1} max={2000} decimals={1} onChange={(v) => set(['detector', 'minTagSidePx'], v)} />
                    {d.minWhiteBlackDiff !== undefined && (
                      <RowNum label="Min edge contrast" hint="Higher ignores sensor noise and is much faster." more="Brightness difference (0-255) a tag edge needs. 50 and up starts to miss faint tags." value={d.minWhiteBlackDiff} min={0} max={255} integer onChange={(v) => set(['detector', 'minWhiteBlackDiff'], v)} />
                    )}
                    <RowNum label="Sharpening" hint="Decode sharpening." value={d.decodeSharpening} min={0} max={5} decimals={2} onChange={(v) => set(['detector', 'decodeSharpening'], v)} />
                    <RowNum label="Blur sigma" value={d.quadSigma} min={-5} max={5} decimals={2} onChange={(v) => set(['detector', 'quadSigma'], v)} />
                    <RowNum label="Detector threads" value={d.threads} min={1} max={8} integer onChange={(v) => set(['detector', 'threads'], v)} />
                  </Disclosure>
                  <TrackingTuning draft={draft} set={set} />
                </Card>
              </div>
            </FormScope>
          </TabPanel>

          <TabPanel idBase={idBase} id="speed" active={tab === 'speed'}>
            <div className="stack-24">
              <SpeedupsCard draft={draft} set={set} />
              <FrameTimeCard status={status} />
            </div>
          </TabPanel>

          <TabPanel idBase={idBase} id="objects" active={tab === 'objects'}>
            <FormScope onInvalidCount={tabCounter.objects}>
              <div className="stack-24">
                {supportsObjects ? (
                  <>
                    <ObjectDetectionCard draft={draft} set={set} models={models.data} modelsError={models.error} onRetryModels={models.reload} />
                    <ObjectListCard camera={cam.id} od={status.objectDetection} calibrated={status.calibrated} active={tab === 'objects'} />
                    <ObjectStatusCard od={status.objectDetection} configuredModel={base.objectDetection?.model} models={models.data} calibrated={status.calibrated} />
                  </>
                ) : (
                  <ObjectsUnsupported />
                )}
              </div>
            </FormScope>
          </TabPanel>

          <TabPanel idBase={idBase} id="pose" active={tab === 'pose'}>
            <FormScope onInvalidCount={tabCounter.pose}>
              <div className="stack-24">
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
                <Card title="Pose">
                  <RowSwitch label="Combine tags" checked={p.multiTag} onChange={(v) => set(['pose', 'multiTag'], v)} hint="Solve one pose from every tag in view." />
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
                  <RowNum label="Max ambiguity" hint="Single-tag poses above this are flagged invalid." value={p.maxAmbiguity} min={0} max={1} decimals={3} onChange={(v) => set(['pose', 'maxAmbiguity'], v)} />
                  <RowNum label="Max tag distance (m)" value={p.maxTagDistanceM} min={0.1} max={100} decimals={2} onChange={(v) => set(['pose', 'maxTagDistanceM'], v)} />
                  {p.weightedSolve !== undefined && (
                    <>
                      <RowSwitch
                        label="Weighted solve"
                        checked={p.weightedSolve}
                        onChange={(v) => set(['pose', 'weightedSolve'], v)}
                        hint="Weights corners by how sharply they were found, and sends a real uncertainty with every pose."
                        more="Std devs and correlations are sent with each pose. Off: every corner counts the same and std devs come from a distance rule, as in 0.2."
                      />
                      {p.weightedSolve && (
                        <>
                          <RowNum label="Corner model error (px)" hint="Added to every corner's uncertainty for calibration and tag placement error." value={p.modelSigmaPx ?? 0.25} min={0} max={10} decimals={2} onChange={(v) => set(['pose', 'modelSigmaPx'], v)} />
                          <RowNum label="Gyro heading error (°)" hint="Used for the uncertainty of gyro-constrained poses." value={p.headingSigmaDeg ?? 0.5} min={0} max={45} decimals={2} onChange={(v) => set(['pose', 'headingSigmaDeg'], v)} />
                        </>
                      )}
                    </>
                  )}
                </Card>
                <Card title="Timing">
                  <Kv k="Timestamp source" ui>
                    {status.timestampSource === 'kernel' ? 'Kernel, start of frame' : 'Dequeue time (estimated)'}
                  </Kv>
                  <RowNum label="Sensor delay (ms)" hint="The camera's own delay. Subtracted from the frame timestamp to find when the picture was taken." value={draft.sensorLatencyMs} min={0} max={100} decimals={2} onChange={(v) => set(['sensorLatencyMs'], v)} />
                </Card>
              </div>
            </FormScope>
          </TabPanel>

          <TabPanel idBase={idBase} id="stats" active={tab === 'stats'}>
            <div className="stack-24">
              <TrackingReadout tracking={status.tracking} streaming={status.streaming} />
              <Card title="Frames" live>
                <Kv k="Capture rate">{fmtNum(status.captureFps, 1)} fps</Kv>
                <Kv k="Frames dropped">{status.droppedFrames}</Kv>
                <Kv k="Latency p99">{fmtNum(status.latencyP99Ms, 1)} ms</Kv>
              </Card>
              <Card title="Device">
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
              </Card>
            </div>
          </TabPanel>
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

/** A labelled switch for a page header (no form row around it). */
function InlineSwitch({ label, checked, onChange }: { label: string; checked: boolean; onChange: (v: boolean) => void }) {
  return (
    <label className="inline-switch">
      <span>{label}</span>
      <input className="switch" type="checkbox" role="switch" checked={checked} onChange={(e) => onChange(e.target.checked)} />
    </label>
  );
}

type SetField = (path: string[], v: unknown) => void;

/**
 * Every way the pipeline saves time on a frame, as plain on/off switches in one place. They are ordinary camera
 * settings: a change is saved (or discarded) with the rest of the page.
 */
function SpeedupsCard({ draft, set }: { draft: CameraConfig; set: SetField }) {
  const tr = trackingOf(draft);
  const has = { mapGuided: draft.tracking?.mapGuided !== undefined, mapTrusted: draft.tracking?.mapTrusted !== undefined && draft.tracking?.mapGuided !== undefined };
  const mode = searchModeOf(tr);
  const flip = (key: TrackingSwitch, on: boolean) => {
    for (const [k, v] of Object.entries(trackingSwitchPatch(key, on, has))) set(['tracking', k], v);
  };
  const T = SPEEDUP_TEXT;
  const guided = mode === 'mapGuided' || mode === 'mapTrusted';
  const unused = patternFitRuns(draft.detector) ? 'Not used while whole-pattern detection is on.' : undefined;
  return (
    <Card title="Speedups" className="speedups-card">
      <div className="small muted speedups-intro">Each switch is one way of saving time on every frame. Turn one off to compare, or to rule it out when something looks wrong.</div>
      {draft.tracking === undefined ? (
        <div className="small muted speedups-intro">Tag tracking is not available: this oriond is too old to report it. Every frame is scanned in full.</div>
      ) : (
        <>
          <RowSwitch label={T.enabled.label} checked={tr.enabled} disabled={!!unused} onChange={(v) => flip('enabled', v)} hint={unused ?? T.enabled.hint} more={T.enabled.more} />
          {has.mapGuided && (
            <RowSwitch label={T.mapGuided.label} checked={guided} disabled={!!unused || !tr.enabled} onChange={(v) => flip('mapGuided', v)} hint={unused ?? (tr.enabled ? T.mapGuided.hint : 'Needs tag tracking.')} more={tr.enabled ? T.mapGuided.more : undefined} />
          )}
          {has.mapTrusted && (
            <RowSwitch
              label={
                <>
                  {T.mapTrusted.label} <span className="row-tag">Experimental</span>
                </>
              }
              checked={mode === 'mapTrusted'}
              disabled={!!unused || !guided}
              onChange={(v) => flip('mapTrusted', v)}
              hint={unused ?? (guided ? T.mapTrusted.hint : 'Needs map-guided search.')}
              more={guided ? T.mapTrusted.more : undefined}
            />
          )}
        </>
      )}
      {draft.detector.patternFit !== undefined && (
        <RowSwitch
          label={
            <>
              {T.patternFit.label} <span className="row-tag">Experimental</span>
            </>
          }
          checked={draft.detector.patternFit}
          onChange={(v) => set(['detector', 'patternFit'], v)}
          hint={T.patternFit.hint}
          more={T.patternFit.more}
        />
      )}
      {draft.detector.fastQuads !== undefined && (
        <RowSwitch
          label={
            <>
              {T.fastQuads.label} <span className="row-tag">Experimental</span>
            </>
          }
          checked={draft.detector.fastQuads}
          onChange={(v) => set(['detector', 'fastQuads'], v)}
          hint={T.fastQuads.hint}
          more={T.fastQuads.more}
        />
      )}
      {draft.jpegDecoder !== undefined && <RowSwitch label={T.jpegDecoder.label} checked={draft.jpegDecoder === 'parallel'} onChange={(v) => set(['jpegDecoder'], v ? 'parallel' : 'turbo')} hint={T.jpegDecoder.hint} more={T.jpegDecoder.more} />}
    </Card>
  );
}

const DECODER_LABEL: Record<string, string> = {
  'libjpeg-turbo': 'Standard',
  'parallel (2 threads)': 'Two cores',
  'parallel (1 thread)': 'Fast, one core',
};

/** What the switches above buy: where the time of a frame goes right now. */
function FrameTimeCard({ status }: { status: CameraStatus }) {
  const l = status.latencyMs;
  const ms = (v: number) => (status.streaming ? `${fmtNum(v, 2)} ms` : '—');
  return (
    <Card title="Frame time now" live>
      <Kv k="JPEG decode">{ms(l.decode)}</Kv>
      <Kv k="Tag detection">{ms(l.detect)}</Kv>
      <Kv k="Whole frame, exposure to robot">{status.streaming ? `${fmtNum(l.total, 1)} ms` : '—'}</Kv>
      {status.decoder && (
        <Kv k="JPEG decoder in use" ui>
          {DECODER_LABEL[status.decoder] ?? status.decoder}
        </Kv>
      )}
      <div className="small muted frame-time-note">Typical values over the last few seconds. After saving a change, give them about ten seconds to settle.</div>
    </Card>
  );
}

/** The numbers behind tag tracking, for the switches that are on (Speed tab). Nothing to tune while tracking is off. */
function TrackingTuning({ draft, set }: { draft: CameraConfig; set: SetField }) {
  if (draft.tracking === undefined) return null;
  const tr = trackingOf(draft);
  const mode = searchModeOf(tr);
  if (mode === 'full') return null;
  const mapOn = (mode === 'mapGuided' || mode === 'mapTrusted') && draft.tracking.mapGuided !== undefined;
  const fields: { key: TrackingTuningKey | MapGuidedKey; spec: TrackingField | MapGuidedField; def: number }[] = [
    ...TRACKING_FIELDS.map((f) => ({ key: f.key, spec: f, def: TRACKING_DEFAULTS[f.key] as number })),
    ...(mapOn ? MAP_GUIDED_FIELDS.filter((f) => f.key !== 'trustedFullScanInterval' || mode === 'mapTrusted').map((f) => ({ key: f.key, spec: f, def: MAP_GUIDED_DEFAULTS[f.key] })) : []),
  ];
  const value = (k: TrackingTuningKey | MapGuidedKey) => Number(tr[k] ?? 0);
  const changed = fields.filter((f) => value(f.key) !== f.def).length + (tr.strictRerun !== TRACKING_DEFAULTS.strictRerun ? 1 : 0);
  const reset = () => {
    for (const f of fields) set(['tracking', f.key], f.def);
    set(['tracking', 'strictRerun'], TRACKING_DEFAULTS.strictRerun);
  };
  return (
    <Disclosure label={changedLabel('Tracking tuning', changed)} className="advanced">
      <div role="group" aria-label="Tracking tuning" className="subgroup">
        <DefaultsBar changed={changed} total={fields.length + 1} onReset={reset} />
        {fields.map(({ key, spec: f }) => (
          <RowNum key={key} label={f.unit ? `${f.label} (${f.unit})` : f.label} hint={f.hint} value={value(key)} min={f.min} max={f.max} integer={f.integer} decimals={f.decimals} onChange={(v) => set(['tracking', key], v)} />
        ))}
        <RowSwitch label="Always re-scan a lost tag" checked={tr.strictRerun} onChange={(v) => set(['tracking', 'strictRerun'], v)} hint={STRICT_RERUN_HINT} />
      </div>
    </Disclosure>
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
                <button key={c.id} type="button" className={`tile ${isNew ? 'dashed' : ''}`} aria-pressed={sel?.id === c.id} onClick={() => {
                    const tab = hashParam('tab'); // keep the open tab when switching cameras
                    navigate('cameras', c.id, tab ? { tab } : undefined);
                  }}>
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
