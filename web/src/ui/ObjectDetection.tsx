import type { CameraConfig, DetectedObject, Model, ObjectColor, ObjectDetectionStatus, ObjectSolve } from '../api/types';
import { fmtNum } from '../lib/format';
import { layoutLabel, plural, versionLabel } from '../lib/models';
import { COLOR_OPTIONS, INPUT_LABEL, OBJECT_ADVANCED_KEYS, OBJECT_DEFAULTS, OBJECT_RANGES, PARALLEL_OPTIONS, SOLVE_OPTIONS, fmtDistance, fmtPercent, methodLabel, objectColour, objectState, objectsOf, objectsOn, toggleClass } from '../lib/objects';
import { href } from '../lib/route';
import { useLive, useOffline, useThrottledObjects } from '../state/context';
import { changedLabel, DefaultsBar, RowField, RowNum, RowRange, RowSelect, RowSwitch } from './form';
import { Card, Disclosure, ErrorNotice, Kv, Status } from './primitives';

const MODELS_HREF = href('settings', undefined, { tab: 'models' });

/** What an oriond without object detection gets instead of the settings. */
export function ObjectsUnsupported() {
  return (
    <Card title="Object detection">
      <div className="small muted">Object detection is not available: this oriond is too old to run it. Update oriond to detect objects with a YOLO model on the NPU.</div>
    </Card>
  );
}

function modelOptionLabel(m: Model): string {
  return m.name && m.name !== m.id ? m.name : m.id;
}

function modelFacts(m: Model): string {
  const size = m.width > 0 && m.height > 0 ? `${m.width} × ${m.height}` : 'input size read from the model';
  return `${versionLabel(m.version)} · ${size} · ${plural(m.labels.length, 'class', 'classes')}`;
}

/** Tick list of the selected model's labels. Nothing ticked means every class. */
function ClassFilter({ model, classes, onChange }: { model: Model | undefined; classes: number[]; onChange: (c: number[]) => void }) {
  const known = model ? model.labels.map((_, i) => i) : [];
  // ids saved earlier that the selected model does not have: listed so they can be unticked
  const extra = classes.filter((id) => !known.includes(id));
  const ids = [...known, ...extra];
  if (ids.length === 0) {
    return (
      <div className="od-classes">
        <div className="od-classes-head">Only these classes</div>
        <div className="small muted">{model ? 'This model has no labels, so there is nothing to choose from. Every class is detected.' : 'Select a model to choose classes. Every class is detected.'}</div>
      </div>
    );
  }
  return (
    <fieldset className="od-classes">
      <legend className="od-classes-head">Only these classes</legend>
      <div className="od-class-list">
        {ids.map((id) => (
          <label key={id} className="check left od-class">
            <input type="checkbox" checked={classes.includes(id)} onChange={(e) => onChange(toggleClass(classes, id, e.target.checked))} />
            <span className="od-sw" aria-hidden="true" style={{ background: objectColour(id) }} />
            <span className="od-class-name">{known.includes(id) ? model!.labels[id] || `class ${id}` : `class ${id} (not in this model)`}</span>
          </label>
        ))}
      </div>
      <div className="small muted">{classes.length === 0 ? 'None ticked: every class is detected.' : `Only the ${plural(classes.length, 'ticked class', 'ticked classes')} ${classes.length === 1 ? 'is' : 'are'} detected.`}</div>
    </fieldset>
  );
}

/**
 * The camera's object-detection settings. Every change goes into the camera draft and is saved, discarded and validated
 * with the rest of the page through the unsaved-changes bar.
 */
export function ObjectDetectionCard({ draft, set, models, modelsError, onRetryModels }: { draft: CameraConfig; set: (path: string[], v: unknown) => void; models: Model[] | undefined; modelsError?: Error; onRetryModels?: () => void }) {
  const npu = useLive((s) => s.status?.npu);
  const od = objectsOf(draft);
  const put = (k: string, v: unknown) => set(['objectDetection', k], v);
  const selected = models?.find((m) => m.id === od.model);
  const missing = od.model !== '' && !!models && !selected;
  const changed = OBJECT_ADVANCED_KEYS.filter((k) => od[k] !== OBJECT_DEFAULTS[k]).length;
  const reset = () => {
    for (const k of OBJECT_ADVANCED_KEYS) put(k, OBJECT_DEFAULTS[k]);
  };
  const colorHint = COLOR_OPTIONS.find((o) => o.value === od.color)?.hint;
  const solveHint = SOLVE_OPTIONS.find((o) => o.value === od.solve)?.hint;
  const noModels = !!models && models.length === 0;
  const modelHint = od.enabled && od.model === '' ? <span className="warn">Nothing is detected until a model is selected.</span> : missing ? <span className="warn">This model is no longer on the coprocessor. Select another one.</span> : selected ? modelFacts(selected) : undefined;
  return (
    <Card title="Object detection" className="od-card">
      <RowSwitch
        className="lead-switch"
        label="Detect objects"
        checked={od.enabled}
        onChange={(v) => put('enabled', v)}
        hint="Runs a YOLO model on the NPU beside the AprilTag pipeline."
        more="Tag detection is not slowed: object detection takes a frame only when a worker is free. If the NPU is slower than the camera, frames are skipped, not delayed."
      />
      {npu && !npu.available && (
        <div className="notice warn od-notice" role="status">
          <div className="grow">
            <div className="title">No usable NPU on this coprocessor</div>
            <div className="muted od-reason">{npu.reason ?? 'The worker program, the runtime library or the NPU device was not found.'}</div>
            <div className="muted">Settings can still be saved. Nothing is detected until this is fixed.</div>
          </div>
        </div>
      )}
      {modelsError && !models ? (
        <div className="od-block">
          <ErrorNotice title="Cannot load the models" error={modelsError} onRetry={onRetryModels} />
        </div>
      ) : noModels && od.model === '' ? (
        <div className="od-block od-empty">
          <div className="t">No models yet</div>
          <div className="small muted">
            Upload a <span className="mono">.rknn</span> model first, the same files PhotonVision takes.{' '}
            <a className="text-link" href={MODELS_HREF}>
              Upload a model in Settings
            </a>
          </div>
        </div>
      ) : (
        <RowField
          label="Model"
          stacked
          hint={
            <>
              {modelHint}
              {modelHint && ' '}
              <a className="text-link" href={MODELS_HREF}>
                Manage models
              </a>
            </>
          }
        >
          {({ id }) => (
            <select
              id={id}
              className="select ui"
              value={od.model}
              disabled={!models}
              onChange={(e) => {
                put('model', e.target.value);
                if (od.classes.length > 0) put('classes', []); // class ids belong to a model
              }}
            >
              <option value="">None</option>
              {(models ?? []).map((m) => (
                <option key={m.id} value={m.id}>
                  {modelOptionLabel(m)}
                </option>
              ))}
              {(missing || !models) && od.model !== '' && <option value={od.model}>{missing ? `${od.model} (missing)` : od.model}</option>}
            </select>
          )}
        </RowField>
      )}
      <RowRange
        label="Confidence"
        sliderLabel="Confidence, slider"
        value={od.confidence}
        min={OBJECT_RANGES.confidence.min}
        max={OBJECT_RANGES.confidence.max}
        step={OBJECT_RANGES.confidence.step}
        decimals={2}
        onChange={(v) => put('confidence', v)}
        hint="Minimum score, 0.01 to 1. Lower finds more objects and more false ones."
      />
      <RowRange
        label="NMS overlap"
        sliderLabel="NMS overlap, slider"
        value={od.nms}
        min={OBJECT_RANGES.nms.min}
        max={OBJECT_RANGES.nms.max}
        step={OBJECT_RANGES.nms.step}
        decimals={2}
        onChange={(v) => put('nms', v)}
        hint="Overlap (IoU), 0 to 1, above which the weaker of two boxes of the same class is removed."
      />
      <ClassFilter model={selected} classes={od.classes} onChange={(c) => put('classes', c)} />
      <Disclosure label={changedLabel('Advanced object detection', changed)} className="advanced">
        <DefaultsBar changed={changed} total={OBJECT_ADVANCED_KEYS.length} onReset={reset} />
        <RowNum label="Most objects per result" hint="1 to 64. The most confident ones are kept." value={od.maxDetections} min={OBJECT_RANGES.maxDetections.min} max={OBJECT_RANGES.maxDetections.max} integer onChange={(v) => put('maxDetections', v)} />
        <RowNum label="Max rate (fps)" hint="0 = every frame the NPU can take." value={od.maxFps} min={OBJECT_RANGES.maxFps.min} max={OBJECT_RANGES.maxFps.max} decimals={1} onChange={(v) => put('maxFps', v)} />
        <RowSelect
          label="Parallel NPU cores"
          value={String(od.parallelism)}
          onChange={(v) => put('parallelism', Number(v))}
          options={PARALLEL_OPTIONS}
          hint="Model instances, one per NPU core. Auto shares the three cores between the cameras that detect objects."
          more="One core does roughly 50 to 60 inferences per second for an n-size model at 640 × 640. More cores let a larger model keep up with the camera."
        />
        <RowSelect label="Input colour" value={od.color} onChange={(v) => put('color', v as ObjectColor)} options={COLOR_OPTIONS.map((o) => ({ value: o.value, label: o.label }))} hint={colorHint} more="A model trained on colour images works on a mono camera only as well as its training data lets it." />
        <RowSelect
          label="3D position"
          value={od.solve}
          onChange={(v) => put('solve', v as ObjectSolve)}
          options={SOLVE_OPTIONS.map((o) => ({ value: o.value, label: o.label }))}
          hint={solveHint}
          more="Needs the camera calibrated and its position on the robot set. The real object sizes are set per model in Settings."
        />
      </Disclosure>
    </Card>
  );
}

const ms = (v: number | null | undefined) => (v == null || !Number.isFinite(v) ? '—' : fmtNum(v, 1));

/** Live "what is the detector doing" card: state and why, the model as loaded, rate, timing, counters and warnings. */
export function ObjectStatusCard({ od, configuredModel, models, calibrated }: { od: ObjectDetectionStatus | undefined; configuredModel?: string; models: Model[] | undefined; calibrated: boolean }) {
  const npu = useLive((s) => s.status?.npu);
  const offline = useOffline();
  if (!od) return null;
  const st = objectState(od, npu, configuredModel);
  const chip = <Status tone={offline ? 'neutral' : st.tone}>{st.text}</Status>;
  const model = od.model ? models?.find((m) => m.id === od.model) : undefined;
  const loaded = od.state === 'running' || od.state === 'starting';
  const running = od.state === 'running';
  const warnings = Array.isArray(od.warnings) ? od.warnings : [];
  const cores = Array.isArray(od.cores) ? od.cores : [];
  const c = od.counters ?? { results: 0, stale: 0, errors: 0, restarts: 0 };
  return (
    <Card title="Detector status" live aside={chip} className="od-status" aria-label="Object detection status">
      {od.state === 'off' ? (
        <div className="track-off">Off. Switch on “Detect objects” and save to start.</div>
      ) : (
        <>
          {st.detail && (
            <div className={`od-detail ${st.tone === 'bad' ? 'bad' : st.tone === 'warn' ? 'warn' : 'muted'}`} role={st.tone === 'bad' ? 'alert' : undefined}>
              {st.detail}
            </div>
          )}
          {od.model && (
            <div className="kv-block">
              <Kv k="Model" ui>
                {model ? (model.name && model.name !== model.id ? model.name : model.id) : od.model}
              </Kv>
              {loaded && (
                <>
                  <Kv k="Model input" ui>
                    <span className="mono">{od.inputWidth != null && od.inputHeight != null ? `${od.inputWidth} × ${od.inputHeight}` : '—'}</span>
                    {od.input && <>, {(INPUT_LABEL[od.input] ?? od.input).toLowerCase()}</>}
                  </Kv>
                  <Kv k="Output layout" ui>
                    {layoutLabel(od.layout)}
                  </Kv>
                  <Kv k="Quantized" ui>
                    {od.quantized == null ? '—' : od.quantized ? 'Yes (int8)' : 'No (runs slower)'}
                  </Kv>
                  <Kv k="Classes in the model">{od.numClasses ?? '—'}</Kv>
                </>
              )}
              {running && (
                <>
                  <Kv k="Workers" ui>
                    <span className="mono">{od.workers}</span>
                    {cores.length > 0 && (
                      <>
                        {' '}on NPU {cores.length === 1 ? 'core' : 'cores'} <span className="mono">{cores.join(', ')}</span>
                      </>
                    )}
                  </Kv>
                  <Kv k="Rate">{fmtNum(od.fps, 1)} fps</Kv>
                  <Kv k="Objects in view">{od.objects}</Kv>
                </>
              )}
            </div>
          )}
          {running && (
            <table className="track-times od-times">
              <caption>Time per result, ms</caption>
              <thead>
                <tr>
                  <th scope="col">
                    <span className="sr-only">Stage</span>
                  </th>
                  <th scope="col">Median</th>
                  <th scope="col">p99</th>
                </tr>
              </thead>
              <tbody>
                <tr>
                  <th scope="row">Preprocess</th>
                  <td>{ms(od.preprocessMs)}</td>
                  <td />
                </tr>
                <tr>
                  <th scope="row">Inference</th>
                  <td>{ms(od.inferenceMs)}</td>
                  <td />
                </tr>
                <tr>
                  <th scope="row">Postprocess</th>
                  <td>{ms(od.postprocessMs)}</td>
                  <td />
                </tr>
                <tr>
                  <th scope="row">Capture to publish</th>
                  <td>{ms(od.latencyMs)}</td>
                  <td>{ms(od.latencyP99Ms)}</td>
                </tr>
              </tbody>
            </table>
          )}
          {running && !calibrated && <div className="small muted od-note">This camera is not calibrated for its resolution, so objects get no bearing and no position.</div>}
          {warnings.length > 0 && (
            <ul className="cam-notes od-warnings" aria-label="Object detection warnings">
              {warnings.map((w) => (
                <li key={w}>{w}</li>
              ))}
            </ul>
          )}
          {(running || od.state === 'error') && (
            <Disclosure closedLabel="Show counters" openLabel="Hide counters" className="od-counters">
              <Kv k="Results published">{c.results}</Kv>
              <Kv k="Dropped, a newer one was already out">{c.stale}</Kv>
              <Kv k="Failed inferences">{c.errors}</Kv>
              <Kv k="Worker restarts">{c.restarts}</Kv>
            </Disclosure>
          )}
        </>
      )}
    </Card>
  );
}

const sgn = (v: number, digits: number) => fmtNum(v, digits);

function ObjectRow({ o }: { o: DetectedObject }) {
  const dist = fmtDistance(o);
  const method = methodLabel(o.method);
  return (
    <li className="od-item">
      <div className="od-item-top">
        <span className="od-sw" aria-hidden="true" style={{ background: objectColour(o.classId) }} />
        <span className="od-label">{o.label || `class ${o.classId}`}</span>
        <span className="mono" title="Confidence">
          {fmtPercent(o.confidence)}
        </span>
        <span className="muted small">
          track <span className="mono">{o.trackId}</span>
        </span>
        <span className="od-dist mono">{dist ?? <span className="muted">no position</span>}</span>
      </div>
      <div className="od-item-sub small muted">
        {o.yawDeg != null && o.elevationDeg != null ? (
          <span>
            yaw <span className="mono">{sgn(o.yawDeg, 1)}°</span>, elevation <span className="mono">{sgn(o.elevationDeg, 1)}°</span>
          </span>
        ) : (
          <span>no bearing</span>
        )}
        {o.robot && (
          <span>
            x <span className="mono">{sgn(o.robot[0], 2)}</span> y <span className="mono">{sgn(o.robot[1], 2)}</span> z <span className="mono">{sgn(o.robot[2], 2)}</span> m
          </span>
        )}
        {method && <span>{method}</span>}
        {o.clipped && <span>cut by the image edge</span>}
      </div>
    </li>
  );
}

/** The objects of the camera's latest result, most confident first. */
export function ObjectListCard({ camera, od, calibrated, active = true }: { camera: string; od: ObjectDetectionStatus | undefined; calibrated: boolean; /** False while its tab is hidden: it then follows no results. */ active?: boolean }) {
  const result = useThrottledObjects(active && objectsOn(od) ? camera : undefined, 4);
  const offline = useOffline();
  if (!od) return null;
  const list = result ? [...result.objects].sort((a, b) => b.confidence - a.confidence) : [];
  const running = od.state === 'running';
  return (
    <Card title="Objects in view" live className="od-list-card" aside={running && result && !offline ? <span className="small muted mono">{list.length}</span> : undefined}>
      {od.state === 'off' ? (
        <div className="small muted">Object detection is off on this camera.</div>
      ) : !running ? (
        <div className="small muted">Nothing to list while the detector is not running.</div>
      ) : list.length === 0 ? (
        <div className="small muted">{result ? 'No objects in view.' : 'Waiting for the first result.'}</div>
      ) : (
        <>
          <ul className="od-list" aria-label="Objects in view">
            {list.map((o, i) => (
              <ObjectRow key={`${o.trackId}-${o.classId}-${i}`} o={o} />
            ))}
          </ul>
          <div className="small muted od-note">
            {calibrated ? 'Yaw is positive to the left, elevation up, both from the camera. x, y, z are from the robot centre on the floor: forward, left, up.' : 'No bearings or positions: the camera is not calibrated for its resolution.'}
          </div>
        </>
      )}
    </Card>
  );
}

/** One quiet line for an Overview camera card. Nothing when object detection is off or the daemon does not have it. */
export function ObjectLine({ od, configuredModel }: { od: ObjectDetectionStatus | undefined; configuredModel?: string }) {
  const npu = useLive((s) => s.status?.npu);
  const offline = useOffline();
  if (!objectsOn(od)) return null;
  if (od.state === 'running') {
    return (
      <div className="cam-objects small muted live-dim">
        Objects <span className="mono">{od.objects}</span> in view · <span className="mono">{fmtNum(od.fps, 1)}</span> fps
      </div>
    );
  }
  const st = objectState(od, npu, configuredModel);
  return (
    <div className="cam-objects small live-dim od-line">
      <Status tone={offline ? 'neutral' : st.tone}>Object detection {st.text.toLowerCase()}</Status>
      {st.detail && <span className="muted od-line-why">{st.detail}</span>}
    </div>
  );
}
