import { useEffect, useId, useMemo, useRef, useState } from 'react';
import { ApiError, api, errorMessage, urls } from '../api/client';
import type { Model, ModelVersion } from '../api/types';
import { fmtBytes } from '../lib/format';
import { useAction, useAsync, type AsyncState } from '../lib/hooks';
import { CONVENTION_LABEL, MAX_MODEL_BYTES, MODEL_VERSIONS, SIZE_FIELDS, cameraNames, hasErrors, labelsFromText, labelsProblem, modelPatch, parseLabels, parseModelFileName, plural, sortPickedFiles, toModelForm, validateModelForm, versionLabel, withLabels, type ModelForm } from '../lib/models';
import { objectColour } from '../lib/objects';
import { useLive, useOffline } from '../state/context';
import { ConfirmDialog, Modal } from './Modal';
import { Button, Card, ErrorNotice, Field, InlineError, Kv, LinkButton, Loading, SelectField, Status, TextField } from './primitives';
import { useToast } from './Toasts';

/** `GET /models` answered 404: an oriond from before object detection. */
function tooOld(e: unknown): boolean {
  return e instanceof ApiError && e.status === 404;
}

function useCameraNames(): (ids: string[]) => string {
  const cams = useLive((s) => s.status?.cameras);
  return (ids) => cameraNames(ids, (id) => cams?.find((c) => c.id === id)?.nickname);
}

const LABELS_SHOWN = 8;

function labelSummary(labels: string[]): string {
  if (labels.length === 0) return 'No labels: objects are named by class number';
  const shown = labels.slice(0, LABELS_SHOWN).join(', ');
  return labels.length > LABELS_SHOWN ? `${shown} and ${labels.length - LABELS_SHOWN} more` : shown;
}

function sizedClasses(m: Model): number {
  return m.classes.filter((c) => c && (c.widthM != null || c.heightM != null)).length;
}

// ---------- upload ----------

export type PickedModel = { model: File; labels: File | null };

type UploadForm = { name: string; version: ModelVersion | ''; labels: string };

/**
 * The upload form for one picked `.rknn` file (and its labels file). Version, input size and labels are prefilled from
 * the file name; everything stays editable. A 409 turns the form into an explicit "replace" question.
 */
export function UploadModelDialog({ picked, onClose, onUploaded }: { picked: PickedModel; onClose: () => void; onUploaded: (m: Model, replaced: boolean) => void }) {
  const parsed = useMemo(() => parseModelFileName(picked.model.name), [picked.model.name]);
  const [form, setForm] = useState<UploadForm>(() => ({ name: parsed.name, version: parsed.version ?? '', labels: (parsed.labels ?? []).join('\n') }));
  const [labelsFrom, setLabelsFrom] = useState<'name' | 'file' | 'none'>(parsed.labels ? 'name' : 'none');
  const [labelsFileError, setLabelsFileError] = useState<string | undefined>(undefined);
  const [progress, setProgress] = useState<number | null>(null);
  const [busy, setBusy] = useState(false);
  const [error, setError] = useState<string | undefined>(undefined);
  const [conflict, setConflict] = useState(false);
  const [tried, setTried] = useState(false);
  const abort = useRef<AbortController | null>(null);
  const offline = useOffline();

  // the labels file wins over labels in the file name
  useEffect(() => {
    const f = picked.labels;
    if (!f) return;
    let alive = true;
    f.text().then(
      (text) => {
        if (!alive) return;
        const labels = parseLabels(text);
        if (labels.length === 0) {
          setLabelsFileError(`${f.name} has no labels in it.`);
          return;
        }
        setForm((cur) => ({ ...cur, labels: labels.join('\n') }));
        setLabelsFrom('file');
      },
      () => alive && setLabelsFileError(`${f.name} could not be read.`),
    );
    return () => {
      alive = false;
    };
  }, [picked.labels]);
  useEffect(() => () => abort.current?.abort(), []);

  const labels = labelsFromText(form.labels);
  const tooBig = picked.model.size > MAX_MODEL_BYTES;
  const errors = {
    name: form.name.trim() === '' ? 'Enter a name' : form.name.length > 64 ? 'Use at most 64 characters' : undefined,
    version: form.version === '' ? 'Choose the YOLO version this model was exported from' : undefined,
    labels: labelsProblem(labels),
  };
  const valid = !errors.name && !errors.version && !errors.labels && !tooBig;
  const edit = (patch: Partial<UploadForm>) => {
    setForm({ ...form, ...patch });
    setError(undefined);
    setConflict(false);
  };

  const send = async (replace: boolean) => {
    setTried(true);
    if (!valid || form.version === '') return;
    const ctl = new AbortController();
    abort.current = ctl;
    setBusy(true);
    setError(undefined);
    setProgress(0);
    try {
      const m = await api.uploadModel({ file: picked.model, filename: picked.model.name, name: form.name.trim(), version: form.version, labels, width: parsed.width, height: parsed.height, replace }, { signal: ctl.signal, onProgress: setProgress });
      onUploaded(m, replace);
    } catch (e) {
      if (ctl.signal.aborted) return;
      if (e instanceof ApiError && e.status === 409 && !replace) setConflict(true);
      else {
        setConflict(false);
        setError(errorMessage(e));
      }
    } finally {
      setBusy(false);
      setProgress(null);
    }
  };

  const facts = [parsed.version ? versionLabel(parsed.version) : null, parsed.width > 0 && parsed.height > 0 ? `${parsed.width} × ${parsed.height} input` : null, parsed.labels ? plural(parsed.labels.length, 'label') : null].filter(Boolean).join(', ');
  const pct = progress == null ? 0 : Math.round(progress * 100);
  const show = (e: string | undefined) => (tried ? e : undefined);

  return (
    <Modal title="Upload a model" form onClose={() => !busy && onClose()}>
      <form
        className="model-form"
        noValidate
        onSubmit={(e) => {
          e.preventDefault();
          if (!busy && !conflict) void send(false);
        }}
      >
        <div className="model-file">
          <div className="mono model-file-name">{picked.model.name}</div>
          <div className="small muted">
            {fmtBytes(picked.model.size)}
            {picked.labels && <> · labels from {picked.labels.name}</>}
          </div>
        </div>
        {tooBig && (
          <div role="alert" className="field-error">
            This file is larger than 64 MB, the most the coprocessor accepts for one model.
          </div>
        )}
        <div className="small muted" data-testid="prefill-note">
          {parsed.convention ? `Read from the file name (${CONVENTION_LABEL[parsed.convention]}): ${facts}. Change anything that is wrong.` : 'This file name follows neither PhotonVision naming, so nothing could be read from it. Choose the YOLO version and enter the labels.'}
        </div>
        {labelsFileError && <div className="small warn">{labelsFileError}</div>}
        <TextField label="Name" autoComplete="off" spellCheck={false} data-autofocus value={form.name} error={show(errors.name)} hint="Shown in the model list of every camera." onChange={(e) => edit({ name: e.target.value })} />
        <SelectField label="YOLO version" value={form.version} error={show(errors.version)} hint="Decides how the model's output is read. YOLOv8 and YOLO11 share one layout." onChange={(e) => edit({ version: e.target.value as ModelVersion | '' })}>
          {form.version === '' && <option value="">Choose…</option>}
          {MODEL_VERSIONS.map((v) => (
            <option key={v.value} value={v.value}>
              {v.label}
            </option>
          ))}
        </SelectField>
        <Field label="Labels" error={errors.labels} hint={`One per line, in the order the model was trained with: line 1 is class 0.${labelsFrom === 'file' ? ` Read from ${picked.labels?.name}.` : labelsFrom === 'name' ? ' Read from the file name.' : ''}${labels.length === 0 ? ' Without labels, objects are named by class number.' : ''}`}>
          {({ id, describedBy, invalid }) => <textarea id={id} className="input textarea mono" rows={Math.min(8, Math.max(3, labels.length + 1))} spellCheck={false} autoComplete="off" aria-describedby={describedBy} aria-invalid={invalid || undefined} value={form.labels} onChange={(e) => edit({ labels: e.target.value })} />}
        </Field>
        {busy && (
          <div className="model-progress">
            <div className="small" aria-live="polite">
              {pct >= 100 ? 'Checking the model…' : 'Uploading…'} <span className="mono">{pct} %</span>
            </div>
            <div className="bar" role="progressbar" aria-label="Model upload" aria-valuemin={0} aria-valuemax={100} aria-valuenow={pct}>
              <div style={{ width: `${pct}%`, background: 'var(--text)' }} />
            </div>
          </div>
        )}
        {conflict && (
          <div className="notice warn" role="alert">
            <div className="grow">
              <div className="title">A model from a file with this name is already here</div>
              <div className="muted">Replacing it overwrites the model file and these details. Cameras that use it load the new one. The object sizes entered for the old model are removed.</div>
            </div>
          </div>
        )}
        {error && (
          <div role="alert" className="field-error">
            {error}
          </div>
        )}
        <div className="actions">
          <Button onClick={onClose} disabled={busy}>
            Cancel
          </Button>
          {conflict ? (
            <Button variant="danger" className="solid" busy={busy} needsDaemon onClick={() => void send(true)}>
              Replace model
            </Button>
          ) : (
            <Button variant="primary" type="submit" busy={busy} disabled={tooBig || offline} needsDaemon>
              Upload
            </Button>
          )}
        </div>
      </form>
    </Modal>
  );
}

// ---------- edit ----------

/** Name, version, labels and the real size of each class. Saves the minimal patch. */
export function EditModelDialog({ model, onClose, onSaved }: { model: Model; onClose: () => void; onSaved: (m: Model) => void }) {
  const [form, setForm] = useState<ModelForm>(() => toModelForm(model));
  const errors = validateModelForm(form);
  const patch = modelPatch(form, model);
  const changed = Object.keys(patch).length > 0;
  const helpId = useId();
  const [save, saving] = useAction(async () => {
    const m = await api.saveModel(model.id, patch);
    onSaved(m);
  });
  const labels = labelsFromText(form.labels);
  const setSize = (i: number, key: (typeof SIZE_FIELDS)[number]['key'], text: string) => {
    saving.clear();
    setForm({ ...form, classes: form.classes.map((c, j) => (j === i ? { ...c, [key]: text } : c)) });
  };
  const edit = (next: ModelForm) => {
    saving.clear();
    setForm(next);
  };
  const usedBy = model.usedBy ?? [];
  return (
    <Modal title={`Edit ${model.name || model.id}`} form onClose={() => !saving.pending && onClose()}>
      <form
        className="model-form"
        noValidate
        onSubmit={(e) => {
          e.preventDefault();
          if (changed && !hasErrors(errors)) void save();
        }}
      >
        <div className="small muted mono model-file-name">{model.id}</div>
        <TextField label="Name" autoComplete="off" spellCheck={false} data-autofocus value={form.name} error={errors.name} onChange={(e) => edit({ ...form, name: e.target.value })} />
        <SelectField label="YOLO version" value={form.version} hint="Decides how the model's output is read. YOLOv8 and YOLO11 share one layout." onChange={(e) => edit({ ...form, version: e.target.value as ModelVersion })}>
          {MODEL_VERSIONS.map((v) => (
            <option key={v.value} value={v.value}>
              {v.label}
            </option>
          ))}
        </SelectField>
        <Field label="Labels" error={errors.labels} hint="One per line: line 1 is class 0. Sizes below stay with their line number.">
          {({ id, describedBy, invalid }) => <textarea id={id} className="input textarea mono" rows={Math.min(8, Math.max(3, labels.length + 1))} spellCheck={false} autoComplete="off" aria-describedby={describedBy} aria-invalid={invalid || undefined} value={form.labels} onChange={(e) => edit(withLabels(form, e.target.value))} />}
        </Field>
        <div className="model-sizes">
          <div className="field-label">Object sizes</div>
          <div className="small muted" id={helpId}>
            The real size of each object in metres, used to find its position on the floor. Width and height are what the camera sees from the side; for a ball both are the diameter. Centre height is how far the middle of the object is above the floor
            when it rests there; empty means half its height. Leave a class empty if its size is not known: its position then comes from where its box touches the floor.
          </div>
          {labels.length === 0 ? (
            <div className="small muted">Enter labels to set sizes per class.</div>
          ) : (
            <div className="size-list" aria-describedby={helpId}>
              {labels.map((label, i) => (
                <div className="size-group" role="group" aria-label={`Size of ${label}`} key={i}>
                  <div className="size-head">
                    <span className="od-sw" aria-hidden="true" style={{ background: objectColour(i) }} />
                    <span className="size-label">{label}</span>
                    <span className="small muted">class {i}</span>
                  </div>
                  <div className="size-grid">
                    {SIZE_FIELDS.map((f) => {
                      const err = errors.sizes[`${i}.${f.key}`];
                      return (
                        <label className="size-field" key={f.key}>
                          <span>{f.label}</span>
                          <input className="input mono" type="text" inputMode="decimal" autoComplete="off" spellCheck={false} placeholder="not set" aria-label={`${label}: ${f.label}`} aria-invalid={err ? true : undefined} value={form.classes[i]?.[f.key] ?? ''} onChange={(e) => setSize(i, f.key, e.target.value)} />
                        </label>
                      );
                    })}
                  </div>
                </div>
              ))}
            </div>
          )}
          {Object.keys(errors.sizes).length > 0 && (
            <div role="alert" className="field-error">
              Sizes are from 0 to 10 m. Leave a field empty when the size is not known.
            </div>
          )}
        </div>
        {usedBy.length > 0 && <div className="small muted">Cameras that use this model reload it when you save.</div>}
        <InlineError error={saving.error} />
        <div className="actions">
          <Button onClick={onClose} disabled={saving.pending}>
            Cancel
          </Button>
          <Button variant="primary" type="submit" busy={saving.pending} disabled={!changed || hasErrors(errors)} needsDaemon>
            Save model
          </Button>
        </div>
      </form>
    </Modal>
  );
}

// ---------- the card ----------

function ModelRow({ m, names, onEdit, onDelete }: { m: Model; names: (ids: string[]) => string; onEdit: () => void; onDelete: () => void }) {
  const usedBy = m.usedBy ?? [];
  const inUse = usedBy.length > 0;
  const why = useId();
  const sized = sizedClasses(m);
  const title = m.name || m.id;
  return (
    <li className="model-row">
      <div className="model-main">
        <div className="t model-name">{title}</div>
        <div className="small muted mono model-id" title="Model id">
          {m.id}
        </div>
        <div className="small muted">
          {versionLabel(m.version)} · {m.width > 0 && m.height > 0 ? `${m.width} × ${m.height}` : 'input size from the model'} · {fmtBytes(m.sizeBytes)}
        </div>
        <div className="small model-labels">
          <span className="muted">{plural(m.labels.length, 'label')}:</span> {labelSummary(m.labels)}
        </div>
        <div className="small muted">
          {m.labels.length > 0 && <>{sized === 0 ? 'No object sizes set' : sized === m.labels.length ? 'Object sizes set' : `Object sizes set for ${sized} of ${m.labels.length} classes`} · </>}
          {inUse ? `Used by ${names(usedBy)}` : 'Not used by any camera'}
        </div>
      </div>
      <div className="model-actions">
        <Button size="sm" needsDaemon onClick={onEdit} aria-label={`Edit ${title}`}>
          Edit
        </Button>
        <LinkButton className="small" href={urls.modelFile(m.id)} download={`${m.id}.rknn`} needsDaemon aria-label={`Download ${title}`}>
          Download
        </LinkButton>
        <Button size="sm" variant="danger" needsDaemon disabled={inUse} onClick={onDelete} aria-label={`Delete ${title}`} aria-describedby={inUse ? why : undefined}>
          Delete
        </Button>
      </div>
      {inUse && (
        <div className="small muted model-why" id={why}>
          Cannot be deleted while {names(usedBy)} {usedBy.length === 1 ? 'uses' : 'use'} it. Select another model on {usedBy.length === 1 ? 'that camera' : 'those cameras'} first.
        </div>
      )}
    </li>
  );
}

/** The models on the coprocessor: upload, edit, download, delete. */
export function ModelsCard({ models }: { models: AsyncState<Model[]> }) {
  const notify = useToast();
  const names = useCameraNames();
  const inputRef = useRef<HTMLInputElement>(null);
  const [picked, setPicked] = useState<PickedModel | null>(null);
  const [pickProblem, setPickProblem] = useState<string | undefined>(undefined);
  const [editing, setEditing] = useState<Model | null>(null);
  const [deleting, setDeleting] = useState<Model | null>(null);
  const [remove, removing] = useAction(async (m: Model) => {
    await api.deleteModel(m.id);
    models.setData((list) => list?.filter((x) => x.id !== m.id));
    setDeleting(null);
    notify('success', `Deleted ${m.name || m.id}`);
  });
  // a camera that starts or stops using a model changes `usedBy`: follow the live status
  const usage = useLive((s) => s.status?.cameras.map((c) => `${c.id}:${c.objectDetection?.model ?? ''}`).join('|'));
  const { reload } = models;
  const seenUsage = useRef(usage);
  useEffect(() => {
    if (seenUsage.current === usage) return;
    const first = seenUsage.current === undefined;
    seenUsage.current = usage;
    if (!first) reload();
  }, [usage, reload]);

  const list = models.data;
  return (
    <Card title="Object detection models" stack className="models-card">
      {models.error && !list ? (
        <ErrorNotice title="Cannot load the models" error={models.error} onRetry={models.reload} />
      ) : !list ? (
        <Loading label="Loading models…" />
      ) : list.length === 0 ? (
        <div className="model-empty">
          <div className="t">No models on this coprocessor</div>
          <div className="small muted">Upload an RKNN model to detect objects. Models made for PhotonVision on the Orange Pi 5 work as they are.</div>
        </div>
      ) : (
        <ul className="model-list" aria-label="Models">
          {list.map((m) => (
            <ModelRow
              key={m.id}
              m={m}
              names={names}
              onEdit={() => setEditing(m)}
              onDelete={() => {
                removing.clear();
                setDeleting(m);
              }}
            />
          ))}
        </ul>
      )}
      {list && (
        <>
          <div className="model-upload">
            <Button onClick={() => inputRef.current?.click()} needsDaemon>
              Upload model
            </Button>
          </div>
          {pickProblem && (
            <div role="alert" className="field-error">
              {pickProblem}
            </div>
          )}
          <div className="small muted">
            Pick the <span className="mono">.rknn</span> file and, if the model has one, its <span className="mono">-labels.txt</span> file together. PhotonVision file names such as <span className="mono">name-640-640-yolov8n.rknn</span> fill in the version and
            input size.
          </div>
          <input
            ref={inputRef}
            type="file"
            multiple
            accept=".rknn,.txt,text/plain"
            className="sr-only"
            tabIndex={-1}
            aria-label="Model file and labels file to upload"
            onChange={(e) => {
              const files = [...(e.target.files ?? [])];
              e.target.value = '';
              if (files.length === 0) return;
              const p = sortPickedFiles(files);
              setPickProblem(p.model ? undefined : (p.problem ?? 'Pick the .rknn model file.'));
              if (p.model) setPicked({ model: p.model, labels: p.labels });
            }}
          />
        </>
      )}
      {picked && (
        <UploadModelDialog
          picked={picked}
          onClose={() => setPicked(null)}
          onUploaded={(m, replaced) => {
            setPicked(null);
            models.setData((cur) => (cur ? (cur.some((x) => x.id === m.id) ? cur.map((x) => (x.id === m.id ? m : x)) : [...cur, m]) : [m]));
            notify('success', `${replaced ? 'Replaced' : 'Uploaded'} ${m.name || m.id}. Select it on a camera to use it.`);
          }}
        />
      )}
      {editing && (
        <EditModelDialog
          model={editing}
          onClose={() => setEditing(null)}
          onSaved={(m) => {
            setEditing(null);
            models.setData((cur) => cur?.map((x) => (x.id === m.id ? m : x)));
            notify('success', 'Model saved');
          }}
        />
      )}
      {deleting && (
        <ConfirmDialog
          title={`Delete ${deleting.name || deleting.id}?`}
          body="The model file, its labels and its object sizes are removed from the coprocessor."
          confirmLabel="Delete model"
          destructive
          busy={removing.pending}
          error={removing.error ? errorMessage(removing.error) : undefined}
          onCancel={() => setDeleting(null)}
          onConfirm={() => void remove(deleting)}
        />
      )}
    </Card>
  );
}

// ---------- NPU ----------

/** What the coprocessor has for running models: the three things object detection needs, versions and load. */
export function NpuCard() {
  const status = useLive((s) => s.status);
  const offline = useOffline();
  const npu = status?.npu;
  if (!status) {
    return (
      <Card title="NPU" live>
        <Loading />
      </Card>
    );
  }
  if (!npu) {
    return (
      <Card title="NPU">
        <div className="small muted">This oriond does not report the NPU: it is too old to run object detection.</div>
      </Card>
    );
  }
  const load = Array.isArray(npu.loadPercent) ? npu.loadPercent : null;
  return (
    <Card title="NPU" live aside={<Status tone={offline ? 'neutral' : npu.available ? 'ok' : 'warn'}>{npu.available ? 'Available' : 'Not available'}</Status>} className="npu-card" aria-label="Neural processing unit">
      {npu.mock && (
        <div className="notice warn npu-mock" role="note">
          <div className="grow">
            <div className="title">Test runtime, not a real NPU</div>
            <div className="muted">Detections on this machine are made up by a stand-in for the Rockchip runtime. Timing and load say nothing about the robot.</div>
          </div>
        </div>
      )}
      {!npu.available && <div className="od-detail warn">{npu.reason ?? 'The worker program, the runtime library or the NPU device was not found.'}</div>}
      <div className="kv-block">
        <Kv k="Worker program">
          <span className="path-val" title={npu.worker ?? undefined}>
            {npu.worker ?? 'not found'}
          </span>
        </Kv>
        <Kv k="Runtime library">
          <span className="path-val" title={npu.library ?? undefined}>
            {npu.library ?? 'not found'}
          </span>
        </Kv>
        <Kv k="Runtime version">{npu.runtime ?? '—'}</Kv>
        <Kv k="Driver version">{npu.driver ?? '—'}</Kv>
        <Kv k="Cores">{npu.cores}</Kv>
      </div>
      {npu.available && npu.runtime == null && npu.driver == null && <div className="small muted od-note">Versions are known once a model has been loaded.</div>}
      {load && load.length > 0 ? (
        <div className="cores npu-cores" aria-label="NPU load per core">
          {load.map((v, i) => {
            const pct = Math.max(0, Math.min(100, Math.round(Number(v) || 0)));
            return (
              <div className="core" key={i}>
                <span className="muted">Core {i}</span>
                <div className="bar" role="meter" aria-label={`NPU core ${i} load`} aria-valuemin={0} aria-valuemax={100} aria-valuenow={pct}>
                  <div style={{ width: `${pct}%`, background: 'var(--core-big)' }} />
                </div>
                <span className="mono" style={{ textAlign: 'right' }}>
                  {pct}%
                </span>
              </div>
            );
          })}
        </div>
      ) : (
        npu.available && <div className="small muted od-note">Load per core cannot be read on this system.</div>
      )}
    </Card>
  );
}

/** The Settings "Models" tab: the models and the NPU they run on. */
export function ModelsTab({ active }: { active: boolean }) {
  // asked once the tab is first opened, so the other settings tabs cost an older daemon no 404
  const [opened, setOpened] = useState(active);
  if (active && !opened) setOpened(true);
  const models = useAsync<Model[]>((signal) => (opened ? api.models({ signal }) : new Promise<Model[]>(() => undefined)), opened ? 'models' : 'models-idle');
  const unsupported = tooOld(models.error);
  return (
    <div className="cols models-cols">
      <div className="stack-24">
        {unsupported ? (
          <Card title="Object detection models">
            <div className="small muted">Models cannot be managed here: this oriond is too old to run object detection. Update oriond to upload models.</div>
          </Card>
        ) : (
          <ModelsCard models={models} />
        )}
      </div>
      <div className="stack-24">
        <NpuCard />
        <Card title="About models">
          <div className="small muted">
            Models are YOLOv5, YOLOv8 or YOLO11 networks converted to RKNN for the RK3588, the same files PhotonVision takes on an Orange Pi 5. Each camera chooses its model on the camera's Objects tab.
          </div>
        </Card>
      </div>
    </div>
  );
}
