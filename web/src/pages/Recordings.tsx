import { useEffect, useMemo, useRef, useState } from 'react';
import { api, errorMessage, urls } from '../api/client';
import type { ExportState, Recording, RecordingMeta, Settings } from '../api/types';
import { rebase } from '../lib/diff';
import { fmtBytes, fmtDate, fmtDuration, fmtMb, fmtNum, groupDigits } from '../lib/format';
import { useAction, useAsync, useDocumentTitle, useMedia } from '../lib/hooks';
import { useUnsavedGuard } from '../lib/guard';
import { useLive, useOffline } from '../state/context';
import { useCameraNames, useRecording } from '../state/recording';
import { FormScope, RowNum } from '../ui/form';
import { IconDownload, IconPlay, IconTrash } from '../ui/icons';
import { DirtyBar } from '../ui/DirtyBar';
import { ConfirmDialog } from '../ui/Modal';
import { RecordingBanner } from '../ui/RecordingBanner';
import { Button, Card, CheckRow, ErrorNotice, InlineError, Kv, LinkButton, Loading, OFFLINE_HINT, PageHead, Status, TextField } from '../ui/primitives';
import { copyText } from '../lib/clipboard';
import { useToast } from '../ui/Toasts';

function recordingTitle(r: Recording): string {
  return r.match || r.label || r.id;
}

/** Icon-only download; while disconnected it is a disabled button instead of a dead link. */
function DownloadLink({ id, label, offline }: { id: string; label: string; offline: boolean }) {
  return offline ? (
    <button type="button" className="icon-btn" disabled aria-label={label} title={OFFLINE_HINT}>
      <IconDownload />
    </button>
  ) : (
    <a className="icon-btn" href={urls.recordingDownload(id)} download aria-label={label}>
      <IconDownload />
    </a>
  );
}

// ---------- MP4 export ----------

const exportActive = (s: ExportState | undefined) => s?.state === 'running' || s?.state === 'paused';

/** The coprocessor's export job, polled once a second while it runs. Calls `onFinished` when a job ends. */
function useExportState(onFinished: () => void): [ExportState | undefined, (s: ExportState) => void] {
  const [st, setSt] = useState<ExportState | undefined>(undefined);
  const active = exportActive(st);
  const finished = useRef(onFinished);
  useEffect(() => {
    finished.current = onFinished;
  });
  const wasActive = useRef(false);
  useEffect(() => {
    if (wasActive.current && !active) finished.current();
    wasActive.current = active;
  }, [active]);
  useEffect(() => {
    const ac = new AbortController();
    const poll = () =>
      api.exportState({ signal: ac.signal }).then(setSt, () => {
        /* older daemon without /export, or offline: keep the last state */
      });
    void poll();
    const t = active ? setInterval(() => void poll(), 1000) : undefined;
    return () => {
      ac.abort();
      if (t) clearInterval(t);
    };
  }, [active]);
  return [st, setSt];
}

function ExportCard({ rec, file, camName, exp, setExp }: { rec: Recording; file: Recording['files'][number] | undefined; camName: (id: string) => string; exp: ExportState; setExp: (s: ExportState) => void }) {
  const [start, starting] = useAction(async () => setExp(await api.startExport(rec.id)));
  const [cancel, canceling] = useAction(async () => setExp(await api.cancelExport()));
  const mine = exp.recording === rec.id;
  const running = mine && exportActive(exp);
  const otherRunning = !mine && exportActive(exp);
  const missing = rec.files.filter((f) => !f.mp4);
  const pct = exp.frames > 0 ? Math.min(100, Math.round((exp.frame / exp.frames) * 100)) : 0;
  const curCam = exp.video ? rec.files.find((f) => f.video === exp.video)?.camera : undefined;
  return (
    <Card title="MP4 video" stack aria-label="MP4 video">
      <div className="small muted">H.264 MP4 plays almost anywhere: browsers, Windows, phones and video editors. It keeps the recorded frame times, so the offset above still applies. The conversion runs on the spare cores and pauses while a recording runs, so vision is not affected.</div>
      {file?.mp4 && (
        <LinkButton href={urls.recordingFile(rec.id, file.mp4)} download={`${recordingTitle(rec)}-${camName(file.camera)}.mp4`} needsDaemon>
          <IconDownload /> Download MP4{rec.files.length > 1 ? ` (${camName(file.camera)})` : ''}
        </LinkButton>
      )}
      {running ? (
        <>
          <div className="small" aria-live="polite">
            {exp.state === 'paused' ? 'Paused while a recording runs' : `Converting${curCam ? ` ${camName(curCam)}` : ''}${exp.count > 1 ? ` (${exp.index + 1} of ${exp.count})` : ''}…`} <span className="mono">{pct} %</span>
          </div>
          <div className="bar" role="progressbar" aria-label="MP4 conversion" aria-valuemin={0} aria-valuemax={100} aria-valuenow={pct}>
            <div style={{ width: `${pct}%`, background: 'var(--text)' }} />
          </div>
          <Button size="sm" busy={canceling.pending} onClick={() => cancel()} needsDaemon>
            Cancel
          </Button>
        </>
      ) : !exp.available ? (
        <Status tone="warn">{exp.unavailableReason ?? 'MP4 export is not available on this coprocessor.'}</Status>
      ) : missing.length > 0 ? (
        <Button busy={starting.pending} disabled={otherRunning} title={otherRunning ? 'Another recording is being converted' : undefined} onClick={() => start()} needsDaemon>
          Convert to MP4{rec.files.length > 1 ? (missing.length < rec.files.length ? ` (${missing.length} more ${missing.length === 1 ? 'camera' : 'cameras'})` : ' (all cameras)') : ''}
        </Button>
      ) : null}
      {otherRunning && <div className="small muted">Another recording is being converted. One at a time.</div>}
      {mine && exp.state === 'failed' && <InlineError error={new Error(`Conversion failed: ${exp.error ?? 'unknown error'}`)} />}
      {starting.error && <InlineError error={starting.error} />}
      {canceling.error && <InlineError error={canceling.error} />}
    </Card>
  );
}

// ---------- selected recording ----------

function Detail({ rec, camName, onChanged }: { rec: Recording; camName: (id: string) => string; onChanged: () => void }) {
  const [exp, setExp] = useExportState(onChanged);
  const [fileIdx, setFileIdx] = useState(0);
  const [showVideo, setShowVideo] = useState(false);
  const [videoFailed, setVideoFailed] = useState(false);
  const [copied, setCopied] = useState(false);
  const file = rec.files[Math.min(fileIdx, rec.files.length - 1)];
  // The recording list already carries the log-sync fields. Only an older daemon without them needs the sidecar JSON.
  const inList = file !== undefined && (file.startSynced !== undefined || file.startServerUs !== undefined || file.videoStartServerUs !== undefined);
  const meta = useAsync<RecordingMeta | undefined>((signal) => (file && !inList ? api.recordingMeta(rec.id, file.meta, { signal }) : Promise.resolve(undefined)), `meta:${rec.id}:${file?.meta ?? ''}:${inList}`);
  const syncedStart = inList ? (file?.startSynced ? (file.startServerUs ?? null) : null) : meta.data?.startSynced ? (meta.data.startServerUs ?? null) : null;
  // videoStartServerUs is the robot time of video time 0, taken from the first synced frame: the offset to enter in the log viewer.
  const offsetUs = inList ? (file?.videoStartServerUs ?? syncedStart) : syncedStart;
  const offsetS = offsetUs != null ? offsetUs / 1e6 : null;
  const offsetText = offsetS == null ? null : `${fmtNum(offsetS, 3)} s`;
  const copy = async () => {
    if (!offsetText) return;
    const ok = await copyText(fmtNum(offsetS, 3));
    setCopied(ok);
    if (ok) setTimeout(() => setCopied(false), 2000);
  };
  return (
    <>
      <Card stack>
        <div className="card-head">
          <h2>
            {recordingTitle(rec)}
            {file ? ` · ${camName(file.camera)}` : ''}
          </h2>
          {file && (
            <span className="small muted">
              {file.width} × {file.height} · {groupDigits(file.frames)} frames
            </span>
          )}
        </div>
        {rec.files.length > 1 && (
          <div role="group" aria-label="Camera" style={{ display: 'flex', gap: 8, flexWrap: 'wrap' }}>
            {rec.files.map((f, i) => (
              <button
                key={f.video}
                type="button"
                className="btn small"
                aria-pressed={i === fileIdx}
                style={i === fileIdx ? { borderColor: 'var(--text)' } : undefined}
                onClick={() => {
                  setFileIdx(i);
                  setShowVideo(false);
                  setVideoFailed(false);
                }}
              >
                {camName(f.camera)}
              </button>
            ))}
          </div>
        )}
        <div className="player">
          {showVideo && file && !videoFailed ? (
            // Recordings have no audio and no captions to show.
            // eslint-disable-next-line jsx-a11y/media-has-caption
            <video key={file.mp4 ?? file.video} controls autoPlay preload="metadata" src={urls.recordingFile(rec.id, file.mp4 ?? file.video)} onError={() => setVideoFailed(true)} aria-label={`Recorded video, ${camName(file.camera)}`} />
          ) : (
            <div className="msg" style={{ position: 'absolute', inset: 0, display: 'flex', flexDirection: 'column', alignItems: 'center', justifyContent: 'center', gap: 8, padding: 16, textAlign: 'center', fontSize: 13 }}>
              {videoFailed ? (
                <>
                  <strong>This browser cannot play the video</strong>
                  <span>Recordings are Motion JPEG in Matroska. Convert to MP4 below, or download them and open with VLC or AdvantageScope.</span>
                </>
              ) : (
                <>
                  <span>Recorded video{file?.mp4 ? ' (MP4)' : ''}</span>
                  <Button size="sm" onClick={() => setShowVideo(true)} disabled={!file} needsDaemon>
                    <IconPlay /> Load video
                  </Button>
                </>
              )}
            </div>
          )}
        </div>
        <div className="small muted" style={{ display: 'flex', flexWrap: 'wrap', gap: '4px 20px' }}>
          <span>
            Started <span style={{ color: 'var(--text)' }}>{rec.startedAt ? fmtDate(rec.startedAt) : 'time unknown'}</span>
          </span>
          <span>
            Length <span className="mono" style={{ color: 'var(--text)' }}>{fmtDuration(rec.durationS)}</span>
          </span>
          {file?.interrupted && <span className="warn">Interrupted</span>}
        </div>
      </Card>
      <Card title="Sync with robot log" stack>
        <div className="small muted">Every frame is stamped with robot time. In AdvantageScope, add the video and enter this offset.</div>
        {!inList && meta.loading && !meta.data ? (
          <Loading label="Reading timestamps…" />
        ) : !inList && meta.error ? (
          <ErrorNotice error={meta.error} title="Cannot read the timestamps" onRetry={meta.reload} />
        ) : offsetText ? (
          <div className="offset-box">
            <span className="num" aria-label={`Offset ${offsetText}`}>
              {offsetText}
            </span>
            <Button onClick={copy} aria-live="polite">
              {copied ? 'Copied' : 'Copy'}
            </Button>
          </div>
        ) : (
          <Status tone="warn">No robot clock while recording. Timestamps are local only.</Status>
        )}
        <LinkButton href={urls.recordingDownload(rec.id)} download needsDaemon>
          Download video and timestamps
        </LinkButton>
      </Card>
      {exp && <ExportCard rec={rec} file={file} camName={camName} exp={exp} setExp={setExp} />}
    </>
  );
}

// ---------- recording settings ----------

function RecordingSettings({ settings, onSaved }: { settings: Settings; onSaved: (s: Settings) => void }) {
  const notify = useToast();
  const base = settings.recording;
  const [draft, setDraft] = useState(base);
  const [prev, setPrev] = useState(base);
  if (prev !== base) {
    setPrev(base);
    setDraft(base);
  }
  const dirty = JSON.stringify(draft) !== JSON.stringify(base);
  useUnsavedGuard(dirty);
  const [invalid, setInvalid] = useState(0);
  const [save, state] = useAction(async () => {
    const s = await api.saveSettings({ recording: draft });
    // What was typed while the save ran is not in the answer: it stays, unsaved.
    setPrev(s.recording);
    setDraft((d) => rebase(draft, d, s.recording));
    onSaved(s);
    notify('success', 'Recording settings saved');
  });
  return (
    <FormScope onInvalidCount={setInvalid}>
      <Card title="Recording settings">
        <CheckRow label="Record whenever the robot is enabled" checked={draft.autoRecordOnEnable} onChange={(v) => setDraft({ ...draft, autoRecordOnEnable: v })} />
        <RowNum label="Storage limit (GB)" value={draft.maxDiskUseMb / 1000} min={0.01} max={100000} decimals={1} onChange={(v) => setDraft({ ...draft, maxDiskUseMb: Math.round(v * 1000) })} />
        <RowNum label="Keep free (GB)" value={draft.reserveFreeMb / 1000} min={0} max={100000} decimals={1} onChange={(v) => setDraft({ ...draft, reserveFreeMb: Math.round(v * 1000) })} />
        <RowNum label="JPEG quality" hint="For cameras that do not deliver Motion JPEG." integer value={draft.rawJpegQuality} min={10} max={100} onChange={(v) => setDraft({ ...draft, rawJpegQuality: v })} />
        <RowNum label="Max recorded fps" hint="0 records every frame. Lower keeps a slow SD card from dropping frames; it also lowers on its own while the card falls behind. Vision always runs at the full camera rate." integer value={draft.maxFps ?? 30} min={0} max={240} onChange={(v) => setDraft({ ...draft, maxFps: v })} />
        <Kv k="When full" ui>
          Delete oldest first
        </Kv>
      </Card>
      <DirtyBar
        dirty={dirty}
        saving={state.pending}
        error={dirty && state.error ? errorMessage(state.error) : undefined}
        problem={invalid > 0 ? 'Fix the highlighted fields to save.' : undefined}
        onSave={() => save()}
        onDiscard={() => {
          state.clear();
          setDraft(base);
        }}
        label="Unsaved recording settings"
      />
    </FormScope>
  );
}

// ---------- page ----------

export default function Recordings() {
  useDocumentTitle('Recordings');
  const notify = useToast();
  const camName = useCameraNames();
  const { rec, start, stop, pending, error } = useRecording();
  const phone = useMedia('(max-width: 639px)');
  const offline = useOffline();
  const status = useLive((s) => s.status);
  const list = useAsync((signal) => api.recordings({ signal }), 'recordings');
  const settings = useAsync((signal) => api.settings({ signal }), 'settings:rec');
  const [label, setLabel] = useState('');
  const [picked, setPicked] = useState<string[]>([]);
  const [selectedId, setSelectedId] = useState<string | null>(null);
  const [del, setDel] = useState<Recording | null>(null);
  const [delError, setDelError] = useState<string | undefined>(undefined);
  const [deleting, setDeleting] = useState(false);

  // Refresh the list when a recording finishes (and when one starts so the entry shows up).
  const active = !!rec?.active;
  const wasActive = useRef(active);
  const { reload } = list;
  useEffect(() => {
    if (wasActive.current !== active) {
      wasActive.current = active;
      const t = setTimeout(reload, 600);
      return () => clearTimeout(t);
    }
  }, [active, reload]);

  const recordings = list.data;
  const selected = useMemo(() => recordings?.find((r) => r.id === selectedId) ?? recordings?.[0], [recordings, selectedId]);
  const totalBytes = recordings?.reduce((a, r) => a + r.sizeBytes, 0) ?? 0;
  const limitMb = settings.data?.recording.maxDiskUseMb;

  const cameraList = status?.cameras ?? [];
  const toggleRecording = async () => {
    if (active) {
      const r = await stop();
      if (r) notify('success', 'Recording stopped');
    } else {
      const r = await start(label.trim() || undefined, picked.length ? picked : undefined);
      if (r) {
        notify('success', 'Recording started');
        setLabel('');
      }
    }
  };

  const doDelete = async () => {
    if (!del) return;
    setDeleting(true);
    try {
      await api.deleteRecording(del.id);
      notify('success', `Deleted ${recordingTitle(del)}`);
      setDel(null);
      setDelError(undefined);
      reload();
    } catch (e) {
      setDelError(errorMessage(e));
    } finally {
      setDeleting(false);
    }
  };

  return (
    <>
      <PageHead
        title="Recordings"
        sub="Match video with robot timestamps"
        primary={
          <Button variant="primary" busy={pending} onClick={toggleRecording} disabled={!status} needsDaemon>
            {active ? 'Stop recording' : 'Start recording'}
          </Button>
        }
      />

      {error && (
        <div style={{ marginBottom: 16 }}>
          <InlineError error={error} />
        </div>
      )}

      {active && rec ? (
        <RecordingBanner />
      ) : (
        <section className="card rec-banner" aria-label="Recording options">
          <div className="rec-label">
            <TextField label="Label (optional)" placeholder="e.g. qm42" maxLength={64} value={label} onChange={(e) => setLabel(e.target.value)} />
          </div>
          {cameraList.length > 1 && (
            <fieldset style={{ border: 0, margin: 0, padding: 0, minWidth: 0 }}>
              <legend className="field-label" style={{ padding: 0, marginBottom: 6 }}>
                Cameras
              </legend>
              <div style={{ display: 'flex', gap: '0 16px', flexWrap: 'wrap' }}>
                {cameraList.map((c) => (
                  <label key={c.id} className="check left">
                    <input type="checkbox" checked={picked.length === 0 || picked.includes(c.id)} onChange={(e) => setPicked(toggle(picked, cameraList.map((x) => x.id), c.id, e.target.checked))} />
                    {c.nickname || c.id}
                  </label>
                ))}
              </div>
            </fieldset>
          )}
          <div className="small muted rec-detail">Records every camera by default. The robot can also start and stop recording itself.</div>
        </section>
      )}

      <div className="cols">
        <div className="stack-24 rec-main-col">
          <Card>
            <div className="card-head">
              <h2>Saved recordings</h2>
              <span className="small muted">
                {recordings ? `${recordings.length} ${recordings.length === 1 ? 'recording' : 'recordings'} · ${fmtBytes(totalBytes)}${limitMb ? ` of ${fmtMb(limitMb)} limit` : ''}` : ''}
              </span>
            </div>
            {limitMb ? (
              <div className="bar" role="meter" aria-label="Storage used by recordings" aria-valuemin={0} aria-valuemax={100} aria-valuenow={Math.min(100, Math.round((totalBytes / (limitMb * 1e6)) * 100))} style={{ marginBottom: 12 }}>
                <div style={{ width: `${Math.min(100, (totalBytes / (limitMb * 1e6)) * 100)}%`, background: totalBytes > limitMb * 1e6 * 0.9 ? 'var(--warn)' : 'var(--text)' }} />
              </div>
            ) : null}
            {list.error && !recordings ? (
              <ErrorNotice error={list.error} title="Cannot load recordings" onRetry={list.reload} />
            ) : !recordings ? (
              <Loading label="Loading recordings…" />
            ) : recordings.length === 0 ? (
              <div className="empty">No recordings yet. Press Start recording, or enable automatic recording below.</div>
            ) : (
              phone ? (
                <ul className="rec-list" aria-label="Saved recordings">
                  {recordings.map((r) => (
                    <li key={r.id} className="rec-item" data-selected={selected?.id === r.id ? 'true' : undefined}>
                      <div className="ri-l1">
                        <button type="button" className="link" aria-current={selected?.id === r.id ? 'true' : undefined} onClick={() => setSelectedId(r.id)}>
                          {recordingTitle(r)}
                        </button>
                        <span className="mono">{fmtDuration(r.durationS)}</span>
                      </div>
                      <div className="ri-l2 small muted">
                        <span>{r.files.map((f) => camName(f.camera)).join(', ') || '—'}</span>
                        <span className="mono">{fmtBytes(r.sizeBytes)}</span>
                      </div>
                      <div className="ri-l3">
                        {r.timeSynced ? <Status tone="ok">Synced</Status> : <Status tone="warn">No robot clock</Status>}
                        <span className="ri-actions">
                          <DownloadLink id={r.id} label={`Download ${recordingTitle(r)}`} offline={offline} />
                          <button type="button" className="icon-btn" aria-label={`Delete ${recordingTitle(r)}`} disabled={offline} onClick={() => setDel(r)}>
                            <IconTrash />
                          </button>
                        </span>
                      </div>
                    </li>
                  ))}
                </ul>
              ) : (
                <div className="table-wrap">
                  <table className="t">
                    <thead>
                      <tr>
                        <th scope="col">Match</th>
                        <th scope="col">Length</th>
                        <th scope="col">Cameras</th>
                        <th scope="col">Size</th>
                        <th scope="col">Log sync</th>
                        <th scope="col">
                          <span className="sr-only">Actions</span>
                        </th>
                      </tr>
                    </thead>
                    <tbody>
                      {recordings.map((r) => (
                        <tr key={r.id} data-selected={selected?.id === r.id ? 'true' : undefined}>
                          <td>
                            <button type="button" className="link" aria-current={selected?.id === r.id ? 'true' : undefined} onClick={() => setSelectedId(r.id)}>
                              {recordingTitle(r)}
                            </button>
                          </td>
                          <td className="mono">{fmtDuration(r.durationS)}</td>
                          <td>{r.files.map((f) => camName(f.camera)).join(', ') || '—'}</td>
                          <td className="mono">{fmtBytes(r.sizeBytes)}</td>
                          <td>{r.timeSynced ? <Status tone="ok">Synced</Status> : <Status tone="warn">No robot clock</Status>}</td>
                          <td className="actions">
                            <DownloadLink id={r.id} label={`Download ${recordingTitle(r)}`} offline={offline} />
                            <button type="button" className="icon-btn" aria-label={`Delete ${recordingTitle(r)}`} disabled={offline} onClick={() => setDel(r)}>
                              <IconTrash />
                            </button>
                          </td>
                        </tr>
                      ))}
                    </tbody>
                  </table>
                </div>
              )
            )}
          </Card>
          {settings.data ? (
            <RecordingSettings settings={settings.data} onSaved={(s) => settings.setData(s)} />
          ) : settings.error ? (
            <ErrorNotice error={settings.error} title="Cannot load recording settings" onRetry={settings.reload} />
          ) : (
            <Card title="Recording settings">
              <Loading />
            </Card>
          )}
        </div>
        <aside className="stack-24 rec-side-col">
          {selected ? (
            <Detail key={selected.id} rec={selected} camName={camName} onChanged={reload} />
          ) : (
            <Card title="Recording">
              <div className="small muted">Select a recording to see its video and the offset for your robot log.</div>
            </Card>
          )}
        </aside>
      </div>

      {del && (
        <ConfirmDialog
          title={`Delete ${recordingTitle(del)}?`}
          body={`The video and timestamps (${fmtBytes(del.sizeBytes)}) are removed from the coprocessor. This cannot be undone.`}
          confirmLabel="Delete recording"
          destructive
          busy={deleting}
          error={delError}
          onCancel={() => {
            setDel(null);
            setDelError(undefined);
          }}
          onConfirm={doDelete}
        />
      )}
    </>
  );
}

/** "All cameras" is an empty selection; unticking one materialises the explicit list. */
function toggle(picked: string[], all: string[], id: string, on: boolean): string[] {
  const cur = picked.length === 0 ? all : picked;
  const next = on ? [...new Set([...cur, id])] : cur.filter((x) => x !== id);
  return next.length === all.length ? [] : next;
}
