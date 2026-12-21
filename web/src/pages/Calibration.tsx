import { Fragment, useCallback, useEffect, useRef, useState } from 'react';
import { api, errorMessage, urls } from '../api/client';
import type { Calibration, CalibrationBoard, CalibrationSession, Camera } from '../api/types';
import { COVERAGE_TARGET, MIN_VIEWS, TARGET_VIEWS, calibrationStep, canSolve, coveragePercent, defaultBoard, describeBoard, rmsQuality, sessionPhase, usableViews, validateBoard, type Step } from '../lib/calibration';
import { fmtDate, fmtNum, fmtRes } from '../lib/format';
import { useAction, useAsync, useDocumentTitle } from '../lib/hooks';
import { navigate } from '../lib/route';
import { useLive, useLiveStore, useOffline } from '../state/context';
import { useCameras } from '../state/data';
import { NumInput } from '../ui/form';
import { IconClose } from '../ui/icons';
import { ConfirmDialog } from '../ui/Modal';
import { Preview, containRect } from '../ui/Preview';
import { Button, Card, CheckRow, ErrorNotice, Field, InlineError, Kv, LinkButton, Loading, PageHead, SelectField, Status } from '../ui/primitives';
import { useToast } from '../ui/Toasts';
import { ApiError } from '../api/client';

const STEP_NAMES = ['Choose board', 'Capture views', 'Solve', 'Review and save'] as const;

function Steps({ current }: { current: Step }) {
  return (
    <ol className="steps" aria-label="Calibration steps">
      {STEP_NAMES.map((name, i) => {
        const n = (i + 1) as Step;
        const state = n < current ? 'done' : n === current ? 'now' : 'next';
        return (
          <li key={name} data-state={state} aria-current={state === 'now' ? 'step' : undefined}>
            <div className="s-top">
              <span className="mono">{n}</span>
              <span className="s-state">{state === 'done' ? 'Done' : state === 'now' ? 'Now' : 'Upcoming'}</span>
            </div>
            <div className="s-name">{name}</div>
          </li>
        );
      })}
    </ol>
  );
}

// ---------- board form ----------

function BoardForm({ board, onChange }: { board: CalibrationBoard; onChange: (b: CalibrationBoard) => void }) {
  const errors = validateBoard(board);
  const num = <K extends string>(key: K, label: string, integer: boolean, min = 0.1) => {
    const b = board as unknown as Record<string, number>;
    return (
      <Field label={label} error={errors[key]}>
        {({ id, describedBy }) => <NumInput id={id} aria-describedby={describedBy} value={b[key] ?? 0} min={min} integer={integer} decimals={integer ? 0 : 2} onChange={(v) => onChange({ ...board, [key]: v } as CalibrationBoard)} />}
      </Field>
    );
  };
  return (
    <div style={{ display: 'flex', flexDirection: 'column', gap: 16 }}>
      <SelectField label="Board type" value={board.type} onChange={(e) => onChange(defaultBoard(e.target.value as CalibrationBoard['type']))}>
        <option value="charuco">ChArUco (recommended)</option>
        <option value="chessboard">Chessboard</option>
      </SelectField>
      <div className="form-grid">
        {board.type === 'charuco' ? (
          <>
            {num('squaresX', 'Squares across', true, 3)}
            {num('squaresY', 'Squares down', true, 3)}
            {num('squareLengthMm', 'Square size (mm)', false)}
            {num('markerLengthMm', 'Marker size (mm)', false)}
            <SelectField label="Marker dictionary" value={board.dictionary} onChange={(e) => onChange({ ...board, dictionary: e.target.value })}>
              {['DICT_4X4_50', 'DICT_5X5_100', 'DICT_5X5_1000', 'DICT_6X6_250'].map((d) => (
                <option key={d} value={d}>
                  {d.replace('DICT_', '').replace('_', ' ')}
                </option>
              ))}
            </SelectField>
          </>
        ) : (
          <>
            {num('innerCornersX', 'Inner corners across', true, 3)}
            {num('innerCornersY', 'Inner corners down', true, 3)}
            {num('squareLengthMm', 'Square size (mm)', false)}
          </>
        )}
      </div>
      {board.type === 'charuco' && <CheckRow label="Legacy pattern (OpenCV before 4.6 layout)" checked={board.legacyPattern} onChange={(v) => onChange({ ...board, legacyPattern: v })} />}
    </div>
  );
}

function BoardPreview({ board }: { board: CalibrationBoard }) {
  const valid = Object.keys(validateBoard(board)).length === 0;
  // Debounce so typing does not hammer the daemon with SVG renders.
  const [src, setSrc] = useState(valid ? urls.boardSvg(board) : '');
  const boardKey = JSON.stringify(board);
  const [failed, setFailed] = useState(false);
  useEffect(() => {
    const t = setTimeout(() => {
      setFailed(false);
      setSrc(valid ? urls.boardSvg(JSON.parse(boardKey) as CalibrationBoard) : '');
    }, 300);
    return () => clearTimeout(t);
  }, [boardKey, valid]);
  return (
    <div style={{ background: '#fff', border: '1px solid var(--hairline)', borderRadius: 8, padding: 8, display: 'flex', justifyContent: 'center', minHeight: 120 }}>
      {src && !failed ? (
        <img src={src} alt={`Preview of the ${describeBoard(board)}`} style={{ maxWidth: '100%', maxHeight: 280, objectFit: 'contain' }} onError={() => setFailed(true)} />
      ) : (
        <div className="small" style={{ color: '#6b6b6b', alignSelf: 'center' }}>
          {valid ? 'Board preview unavailable' : 'Fix the board settings to see a preview'}
        </div>
      )}
    </div>
  );
}

// ---------- stored calibrations ----------

function StoredCalibrations({ camera, mode, reloadKey }: { camera: Camera; mode: { width: number; height: number } | null; reloadKey: number }) {
  const list = useAsync((signal) => api.calibrations(camera.id, { signal }), `calibs:${camera.id}:${reloadKey}`);
  const notify = useToast();
  const offline = useOffline();
  const [del, setDel] = useState<Calibration | null>(null);
  const [delError, setDelError] = useState<string | undefined>(undefined);
  const [busy, setBusy] = useState(false);
  const remove = async () => {
    if (!del) return;
    setBusy(true);
    try {
      await api.deleteCalibration(camera.id, del.width, del.height);
      notify('success', `Deleted the ${del.width} × ${del.height} calibration`);
      setDel(null);
      list.reload();
    } catch (e) {
      setDelError(errorMessage(e));
    } finally {
      setBusy(false);
    }
  };
  const current = list.data?.find((c) => mode && c.width === mode.width && c.height === mode.height);
  return (
    <Card title="Saved calibrations" aside={mode ? <span className="small muted">Camera is running at {fmtRes(mode)}</span> : undefined}>
      {list.error && !list.data ? (
        <ErrorNotice error={list.error} title="Cannot load calibrations" onRetry={list.reload} />
      ) : !list.data ? (
        <Loading />
      ) : list.data.length === 0 ? (
        <div className="small muted">No calibration yet. Without one the camera cannot produce a robot pose.</div>
      ) : (
        <ul style={{ listStyle: 'none', margin: 0, padding: 0 }}>
          {list.data.map((c) => (
            <li key={`${c.width}x${c.height}`} className="row-item" style={{ gap: 8 }}>
              <div className="grow">
                <div className="t mono">
                  {fmtRes(c)}
                  {current === c && <span className="ui small ok" style={{ fontFamily: 'var(--font-ui)', marginLeft: 8 }}>in use</span>}
                </div>
                <div className="small muted">
                  {fmtNum(c.rmsErrorPx, 2)} px RMS · {c.numViews} views · {fmtNum(c.fovDeg.horizontal, 0)}° × {fmtNum(c.fovDeg.vertical, 0)}° · {c.source === 'import' ? 'imported' : 'Orion'}
                  {c.createdAt ? ` · ${fmtDate(c.createdAt)}` : ''}
                </div>
                <CalibrationWarnings warnings={c.warnings} />
              </div>
              <button type="button" className="icon-btn" aria-label={`Delete the ${c.width} by ${c.height} calibration`} disabled={offline} onClick={() => setDel(c)}>
                <IconClose />
              </button>
            </li>
          ))}
        </ul>
      )}
      {mode && list.data && !current && list.data.length > 0 && <div className="small warn" style={{ marginTop: 8 }}>No calibration for {fmtRes(mode)}. Calibrate at the resolution you run.</div>}
      {del && (
        <ConfirmDialog
          title={`Delete the ${del.width} × ${del.height} calibration?`}
          body="Pose estimation at this resolution stops until you calibrate again."
          confirmLabel="Delete calibration"
          destructive
          busy={busy}
          error={delError}
          onCancel={() => {
            setDel(null);
            setDelError(undefined);
          }}
          onConfirm={remove}
        />
      )}
    </Card>
  );
}

// ---------- session views ----------

function CoverageOverlay({ cov, mode }: { cov: CalibrationSession['coverage']; mode: { width: number; height: number } }) {
  const ref = useRef<HTMLDivElement>(null);
  const [rect, setRect] = useState<{ x: number; y: number; w: number; h: number } | null>(null);
  useEffect(() => {
    const el = ref.current?.parentElement;
    if (!el) return;
    const measure = () => {
      const r = containRect(el.clientWidth, el.clientHeight, mode.width, mode.height);
      setRect({ x: r.x, y: r.y, w: r.w, h: r.h });
    };
    measure();
    if (typeof ResizeObserver === 'undefined') return;
    const ro = new ResizeObserver(measure);
    ro.observe(el);
    return () => ro.disconnect();
  }, [mode.width, mode.height]);
  return (
    <div
      ref={ref}
      role="img"
      aria-label={`Coverage map: brighter cells have more captured corners. ${coveragePercent(cov)} percent covered.`}
      className="coverage-grid"
      style={{ ...(rect ? { left: rect.x, top: rect.y, width: rect.w, height: rect.h, right: 'auto', bottom: 'auto' } : {}), gridTemplateColumns: `repeat(${cov.cols}, minmax(0, 1fr))`, gridTemplateRows: `repeat(${cov.rows}, minmax(0, 1fr))` }}
    >
      {cov.cells.map((v, i) => (
        <div key={i} style={{ background: `rgba(255,255,255,${(Math.min(1, v) * 0.28).toFixed(3)})` }} />
      ))}
    </div>
  );
}

function liveText(s: CalibrationSession): string {
  const l = s.live;
  if (!l || !l.boardFound) return 'Board not found';
  return `Board found · ${l.corners.length} corners · ${l.steady ? 'holding steady' : 'hold still'}`;
}

/** How many captured views are visible before the list scrolls. */
const VISIBLE_VIEWS = 6;

function CollectingView({ camera, session, onError }: { camera: Camera; session: CalibrationSession; onError: (m: string | undefined) => void }) {
  const store = useLiveStore();
  const [capture, cap] = useAction(async () => store.setCalibrationSession(camera.id, await api.captureCalibration(camera.id)));
  const [remove, rem] = useAction(async (id: number) => store.setCalibrationSession(camera.id, await api.removeCapture(camera.id, id)));
  const [setAuto, auto] = useAction(async (v: boolean) => store.setCalibrationSession(camera.id, await api.setAutoCapture(camera.id, v)));
  const err = cap.error ?? rem.error ?? auto.error;
  useEffect(() => onError(err ? errorMessage(err) : undefined), [err, onError]);
  const usable = usableViews(session);
  const pct = coveragePercent(session.coverage);
  const leftOut = session.captures.filter((c) => c.rejected).reverse();
  const used = session.captures.filter((c) => !c.rejected).reverse();
  const offline = useOffline();
  const found = !!session.live?.boardFound;
  const reached = pct >= COVERAGE_TARGET;
  return (
    <div className="cols calib-cols">
      <section className="stack-24 calib-live" aria-label="Live view">
        <div className="calib-stage">
          <Preview camera={camera.id} streaming={camera.status.streaming} offlineReason={camera.status.error} scale={2} fps={15} overlay="calibration" className="calib-video">
            {camera.status.streaming && <CoverageOverlay cov={session.coverage} mode={session.mode} />}
            <div className="corner tl" style={{ color: '#d4d4d4' }}>Move the board into the dark cells, especially the corners</div>
            <div className="chip" role="status" style={{ fontFamily: 'var(--font-ui)' }}>
              <span aria-hidden="true" className="dot" style={{ background: found ? 'var(--video-ok)' : '#9a9a9a' }} />
              {liveText(session)}
            </div>
          </Preview>
          <div className="capture-bar">
            <Button onClick={() => capture()} busy={cap.pending} disabled={!found} needsDaemon>
              Capture now
            </Button>
            <label className="check left">
              <input type="checkbox" checked={session.autoCapture} disabled={auto.pending || offline || session.state !== 'collecting'} aria-describedby="auto-hint" onChange={(e) => setAuto(e.target.checked)} />
              Capture automatically when steady
            </label>
            <div id="auto-hint" className="small muted capture-hint" aria-live="polite">
              Automatic capture is {session.autoCapture ? 'on' : 'off'} for this session.
            </div>
          </div>
        </div>
        <InlineError error={cap.error ?? auto.error} />
      </section>
      <aside className="stack-24 calib-side">
        <Card title="Coverage" stack live>
          <div className="coverage-head">
            <div className="metric">
              <div className="big">
                {pct}
                <small> %</small>
              </div>
              <div className="cap">of the picture covered</div>
            </div>
            <Status tone={reached ? 'ok' : 'neutral'}>{reached ? 'Target reached' : `${COVERAGE_TARGET - pct} points to go`}</Status>
          </div>
          <div className="progress" role="progressbar" aria-label="Coverage" aria-valuemin={0} aria-valuemax={100} aria-valuenow={pct} aria-valuetext={`${pct} percent, target ${COVERAGE_TARGET} percent`}>
            <div className="progress-fill" style={{ width: `${pct}%`, background: reached ? 'var(--ok)' : 'var(--text)' }} />
            <span className="progress-marker" aria-hidden="true" style={{ left: `${COVERAGE_TARGET}%` }} />
          </div>
          <div className="progress-scale small muted" aria-hidden="true">
            <span>0 %</span>
            <span className="progress-target" style={{ left: `${COVERAGE_TARGET}%` }}>
              {COVERAGE_TARGET} % target
            </span>
          </div>
          <div className="views-line">
            <span className="muted">Views used</span>
            <span className="num">
              {usable} <span className="muted">/ {TARGET_VIEWS}</span>
            </span>
          </div>
          <div className="small muted">Aim for {TARGET_VIEWS} views and at least {COVERAGE_TARGET} % coverage, with the board tilted in several directions. {usable < MIN_VIEWS ? `Capture at least ${MIN_VIEWS} to solve.` : ''}</div>
        </Card>
        <Card title="Captured views" live aside={session.captures.length > 0 ? <span className="small muted">{session.captures.length} captured · {usable} used</span> : undefined}>
          {session.captures.length === 0 ? (
            <div className="small muted">Nothing captured yet.</div>
          ) : (
            <>
              <div className="vgrid vhead" role="presentation">
                <span>No.</span>
                <span>Corners</span>
                <span>Error</span>
                <span />
              </div>
              {/* A long list scrolls inside the card; it must stay reachable by keyboard. Left-out views are pinned to the top so they never hide below the fold. */}
              {/* eslint-disable-next-line jsx-a11y/no-noninteractive-tabindex */}
              <ul className="vlist" tabIndex={0} aria-label="Captured views, left out first, then newest first" style={{ maxHeight: VISIBLE_VIEWS * 44 }}>
                {leftOut.length > 0 && (
                  <li className="vgroup" aria-hidden="true">
                    Left out of the solve · {leftOut.length}
                  </li>
                )}
                {[...leftOut, ...used].map((c, i) => (
                  <Fragment key={c.id}>
                    {c.rejected !== true && i === leftOut.length && leftOut.length > 0 && (
                      <li className="vgroup" aria-hidden="true">
                        Used in the solve · {used.length}
                      </li>
                    )}
                    <li className="vgrid vrow" data-rejected={c.rejected ? 'true' : undefined}>
                      <span className="mono">{c.id}</span>
                      <span className="mono">{c.corners}</span>
                      <span className="verr">
                        <span className="mono">{c.reprojErrorPx == null ? '—' : `${fmtNum(c.reprojErrorPx, 2)} px`}</span>
                        {c.rejected && (
                          <span className="vtag">
                            Left out<span className="sr-only"> of the solve</span>
                          </span>
                        )}
                      </span>
                      <button type="button" className="icon-btn" aria-label={`Remove view ${c.id}`} disabled={rem.pending || offline} onClick={() => remove(c.id)}>
                        <IconClose />
                      </button>
                    </li>
                  </Fragment>
                ))}
              </ul>
            </>
          )}
          <InlineError error={rem.error} />
        </Card>
      </aside>
    </div>
  );
}

function SolvingView() {
  return (
    <Card>
      <div role="status" aria-live="polite" className="empty" style={{ display: 'flex', flexDirection: 'column', alignItems: 'center', gap: 12 }}>
        <span className="spinner" aria-hidden="true" />
        <div style={{ color: 'var(--text)', fontWeight: 500 }}>Solving…</div>
        <div className="small">Fitting the lens model to your captured views. This takes a few seconds.</div>
      </div>
    </Card>
  );
}

/** The daemon's reasons to calibrate again. */
function CalibrationWarnings({ warnings }: { warnings: string[] | undefined }) {
  if (!warnings?.length) return null;
  return (
    <ul className="cam-notes">
      {warnings.map((w) => (
        <li key={w}>{w}</li>
      ))}
    </ul>
  );
}

function ResultView({ session }: { session: CalibrationSession }) {
  const r = session.result;
  if (!r) return <ErrorNotice title="No result" error="The solve finished without a result. Try solving again." />;
  const q = rmsQuality(r.rmsErrorPx);
  const maxErr = Math.max(0.001, ...r.perViewErrorsPx);
  const [fx, , cx, , fy, cy] = r.cameraMatrix as [number, number, number, number, number, number];
  return (
    <div className="cols">
      <div className="stack-24" style={{ flex: '2 1 420px' }}>
        <Card title="Result" stack>
          <div style={{ display: 'grid', gridTemplateColumns: 'repeat(auto-fit, minmax(120px, 1fr))', gap: 12 }}>
            <div className="metric">
              <div className="cap">RMS error</div>
              <div className="big">
                {fmtNum(r.rmsErrorPx, 2)}
                <small> px</small>
              </div>
            </div>
            <div className="metric">
              <div className="cap">Views used</div>
              <div className="big">{r.numViews}</div>
            </div>
            <div className="metric">
              <div className="cap">Field of view</div>
              <div className="big">
                {fmtNum(r.fovDeg.diagonal, 0)}
                <small>° diag.</small>
              </div>
            </div>
          </div>
          <Status tone={q.tone}>{q.label}: under 0.5 px is good, under 1 px is acceptable</Status>
          <CalibrationWarnings warnings={r.warnings} />
        </Card>
        <Card title="Error per view">
          <div className="errbars" role="img" aria-label={`Reprojection error per view, highest ${fmtNum(maxErr, 2)} pixels`}>
            {r.perViewErrorsPx.map((e, i) => (
              <div key={i} title={`View ${i + 1}: ${fmtNum(e, 2)} px`} style={{ height: `${Math.max(4, (e / maxErr) * 100)}%`, background: e > 1 ? 'var(--bad)' : undefined }} />
            ))}
          </div>
          <div className="small muted" style={{ marginTop: 8 }}>
            {r.perViewErrorsPx.length} views, tallest bar {fmtNum(maxErr, 2)} px. {r.perViewErrorsPx.some((e) => e > 1) ? 'Red bars are above 1 px; consider removing those views and solving again.' : ''}
          </div>
        </Card>
      </div>
      <div className="stack-24" style={{ flex: '1 1 300px' }}>
        <Card title="Lens model">
          <Kv k="Resolution">{fmtRes(r)}</Kv>
          <Kv k="Focal length fx, fy">
            {fmtNum(fx, 1)}, {fmtNum(fy, 1)} px
          </Kv>
          <Kv k="Principal point">
            {fmtNum(cx, 1)}, {fmtNum(cy, 1)} px
          </Kv>
          <Kv k="Field of view H × V">
            {fmtNum(r.fovDeg.horizontal, 1)}° × {fmtNum(r.fovDeg.vertical, 1)}°
          </Kv>
          <Kv k="Distortion terms">{r.distCoeffs.length}</Kv>
        </Card>
      </div>
    </div>
  );
}

// ---------- page ----------

export default function CalibrationPage({ routeId }: { routeId?: string }) {
  useDocumentTitle('Calibration');
  const notify = useToast();
  const store = useLiveStore();
  const { cameras, loading, error, reload } = useCameras();
  const enabled = cameras?.filter((c) => c.config.enabled) ?? [];
  const cam = enabled.find((c) => c.id === routeId) ?? (routeId ? undefined : enabled[0]);
  const camId = cam?.id;

  // Initial session lookup (404 = none). Later changes arrive as `calibration` events.
  const [loaded, setLoaded] = useState<string | null>(null);
  const [lookupError, setLookupError] = useState<Error | undefined>(undefined);
  useEffect(() => {
    if (!camId) return;
    const ctl = new AbortController();
    setLookupError(undefined);
    api.calibrationSession(camId, { signal: ctl.signal }).then(
      (s) => {
        store.setCalibrationSession(camId, s);
        setLoaded(camId);
      },
      (e: unknown) => {
        if (ctl.signal.aborted) return;
        if (e instanceof ApiError && e.status === 404) {
          store.setCalibrationSession(camId, undefined);
          setLoaded(camId);
        } else {
          setLookupError(e instanceof Error ? e : new Error(String(e)));
        }
      },
    );
    return () => ctl.abort();
  }, [camId, store]);

  const session = useLive((s) => (camId ? s.calibration[camId] : undefined));
  const active = session && session.active ? session : undefined;
  const phase = sessionPhase(active);
  const step = calibrationStep(active);

  const [board, setBoard] = useState<CalibrationBoard>(() => defaultBoard('charuco'));
  const [auto, setAuto] = useState(true);
  const [listKey, setListKey] = useState(0);
  const [actionError, setActionError] = useState<string | undefined>(undefined);
  const [confirmCancel, setConfirmCancel] = useState(false);
  const fileRef = useRef<HTMLInputElement>(null);

  const [startSession, start] = useAction(async () => {
    if (!camId) return;
    store.setCalibrationSession(camId, await api.startCalibration(camId, board, auto));
  });
  const [solve, solving] = useAction(async () => {
    if (!camId || !active) return;
    await api.solveCalibration(camId);
    // Show "solving" right away; the daemon's `calibration` events then take over.
    store.setCalibrationSession(camId, { ...active, state: 'solving', error: null });
  });
  const [accept, accepting] = useAction(async () => {
    if (!camId) return;
    const c = await api.acceptCalibration(camId);
    store.setCalibrationSession(camId, undefined);
    setListKey((k) => k + 1);
    notify('success', `Calibration saved for ${c.width} × ${c.height}`);
  });
  const [cancelSession, cancelling] = useAction(async () => {
    if (!camId) return;
    await api.cancelCalibration(camId);
    store.setCalibrationSession(camId, undefined);
    setConfirmCancel(false);
  });
  const [pendingImport, setPendingImport] = useState<{ json: unknown; width: number; height: number } | null>(null);
  const [runImport, importing] = useAction(async (json: unknown) => {
    if (!camId) return;
    const c = await api.importCalibration(camId, json);
    setPendingImport(null);
    setListKey((k) => k + 1);
    notify('success', `Imported a ${c.width} × ${c.height} calibration`);
  });
  // Importing over an existing calibration of the same resolution replaces it, so ask first.
  const importFile = async (file: File) => {
    if (!camId) return;
    let json: unknown;
    try {
      json = JSON.parse(await file.text());
    } catch {
      setActionError('That file is not valid JSON');
      return;
    }
    const r = json as { width?: unknown; height?: unknown };
    if (typeof r.width === 'number' && typeof r.height === 'number') {
      const existing = await api.calibrations(camId).catch(() => []);
      if (existing.some((c) => c.width === r.width && c.height === r.height)) {
        setPendingImport({ json, width: r.width, height: r.height });
        return;
      }
    }
    await runImport(json);
  };

  const onSessionError = useCallback((m: string | undefined) => setActionError(m), []);
  const boardOk = Object.keys(validateBoard(board)).length === 0;
  const streaming = !!cam?.status.streaming;
  const shownError = actionError ?? errorMessage(start.error ?? solving.error ?? accepting.error ?? cancelling.error ?? importing.error ?? '');
  const hasErr = !!(actionError || start.error || solving.error || accepting.error || cancelling.error || importing.error);

  const name = cam ? cam.status.nickname || cam.id : '';
  const subtitle = active ? `${name} · ${fmtRes(active.mode)} · ${describeBoard(active.board)}` : cam ? `${name} · ${fmtRes(cam.status.mode ?? cam.config.mode)} · ${describeBoard(board)}` : 'Lens calibration for pose accuracy';

  if (error && !cameras) {
    return (
      <>
        <PageHead title="Calibration" />
        <ErrorNotice title="Cannot load the cameras" error={error} onRetry={reload} />
      </>
    );
  }
  if (!cameras) {
    return (
      <>
        <PageHead title="Calibration" />
        <Loading label={loading ? 'Loading cameras…' : 'Waiting…'} />
      </>
    );
  }
  if (enabled.length === 0 || !cam) {
    return (
      <>
        <PageHead title="Calibration" sub="Lens calibration for pose accuracy" />
        <Card>
          <div className="empty">{routeId ? `There is no camera called “${routeId}”.` : 'Set up a camera first, then come back to calibrate it.'}</div>
        </Card>
      </>
    );
  }

  const mode = cam.status.mode ?? cam.config.mode;
  return (
    <>
      <PageHead
        title="Calibration"
        sub={subtitle}
        together={phase === 'collecting' || phase === 'idle'}
        primary={
          phase === 'idle' ? (
            <Button variant="primary" onClick={() => startSession()} busy={start.pending} disabled={!boardOk || !streaming} needsDaemon>
              Start calibration
            </Button>
          ) : phase === 'collecting' && active ? (
            <Button variant="primary" onClick={() => solve()} busy={solving.pending} disabled={!canSolve(active)} needsDaemon>
              Solve with {usableViews(active)} {usableViews(active) === 1 ? 'view' : 'views'}
            </Button>
          ) : phase === 'failed' ? (
            <Button variant="primary" onClick={() => solve()} busy={solving.pending} needsDaemon>
              Solve again
            </Button>
          ) : phase === 'solved' ? (
            <Button variant="primary" onClick={() => accept()} busy={accepting.pending} needsDaemon>
              Accept and save
            </Button>
          ) : undefined
        }
      >
        {phase === 'idle' && (
          <>
            <LinkButton href={boardOk ? urls.boardSvg(board) : undefined} target="_blank" rel="noreferrer" disabled={!boardOk} needsDaemon>
              Print board
            </LinkButton>
            <Button onClick={() => fileRef.current?.click()} busy={importing.pending} needsDaemon>
              Import file
            </Button>
          </>
        )}
        {phase === 'collecting' && active && (
          <>
            <LinkButton href={urls.boardSvg(active.board)} target="_blank" rel="noreferrer" needsDaemon>
              Print board
            </LinkButton>
            <Button onClick={() => setConfirmCancel(true)} needsDaemon>
              Cancel
            </Button>
          </>
        )}
        {(phase === 'solving' || phase === 'failed') && (
          <Button onClick={() => setConfirmCancel(true)} needsDaemon>
            Cancel
          </Button>
        )}
        {phase === 'solved' && (
          <Button onClick={() => setConfirmCancel(true)} needsDaemon>
            Discard
          </Button>
        )}
      </PageHead>
      <input
        ref={fileRef}
        type="file"
        accept=".json,application/json"
        className="sr-only"
        tabIndex={-1}
        aria-label="Calibration file to import"
        onChange={(e) => {
          const f = e.target.files?.[0];
          e.target.value = '';
          if (f) importFile(f);
        }}
      />

      {enabled.length > 1 && (
        <div className="calib-camera">
          <SelectField label="Camera" value={cam.id} disabled={phase !== 'idle'} onChange={(e) => navigate('calibration', e.target.value)}>
            {enabled.map((c) => (
              <option key={c.id} value={c.id}>
                {c.status.nickname || c.id}
              </option>
            ))}
          </SelectField>
          {/* The line is always there so the steps below never move; the text only matters while a session is being captured or solved. */}
          <div className="small muted calib-lock" aria-live="polite">
            {phase === 'collecting' || phase === 'solving' || phase === 'failed' ? 'Locked while a session is running. Cancel it to pick another camera.' : ''}
          </div>
        </div>
      )}

      <Steps current={step} />

      {hasErr && (
        <div style={{ marginBottom: 16 }}>
          <div role="alert" className="notice error">
            <div className="grow">
              <div className="title">That did not work</div>
              <div className="muted">{shownError}</div>
            </div>
          </div>
        </div>
      )}
      {lookupError && <ErrorNotice title="Cannot check for a running session" error={lookupError} onRetry={() => navigate('calibration', cam.id)} />}

      {loaded !== cam.id && !lookupError ? (
        <Loading />
      ) : phase === 'idle' ? (
        <div className="cols">
          <div className="stack-24" style={{ flex: '2 1 440px' }}>
            <Card title="Calibration board" stack>
              <BoardForm board={board} onChange={setBoard} />
              <CheckRow label="Capture automatically when the board is steady" checked={auto} onChange={setAuto} />
              <BoardPreview board={board} />
              <div className="small muted">Print the board at 100 % scale (no “fit to page”), mount it flat on something stiff, and measure a square with a ruler. Enter the measured size above.</div>
              {!streaming && <div className="small warn">The camera is not streaming, so a session cannot start yet.</div>}
            </Card>
          </div>
          <div className="stack-24" style={{ flex: '1 1 320px' }}>
            <StoredCalibrations camera={cam} mode={mode} reloadKey={listKey} />
          </div>
        </div>
      ) : phase === 'collecting' && active ? (
        <CollectingView camera={cam} session={active} onError={onSessionError} />
      ) : phase === 'solving' ? (
        <SolvingView />
      ) : phase === 'failed' && active ? (
        <ErrorNotice title="The solve failed" error={active.error ?? 'No reason was given.'} />
      ) : phase === 'solved' && active ? (
        <ResultView session={active} />
      ) : null}

      {pendingImport && (
        <ConfirmDialog
          title={`Replace the ${pendingImport.width} × ${pendingImport.height} calibration?`}
          body="This camera already has a calibration at that resolution. Importing the file replaces it."
          confirmLabel="Import and replace"
          destructive
          busy={importing.pending}
          error={importing.error ? errorMessage(importing.error) : undefined}
          onCancel={() => setPendingImport(null)}
          onConfirm={() => runImport(pendingImport.json)}
        />
      )}
      {confirmCancel && (
        <ConfirmDialog
          title={phase === 'solved' ? 'Discard this calibration?' : 'Cancel calibration?'}
          body={phase === 'solved' ? 'The result is thrown away and nothing is saved. Your earlier calibration stays active.' : 'The captured views are discarded and the session ends.'}
          cancelLabel={phase === 'solved' ? 'Keep result' : phase === 'collecting' ? 'Keep capturing' : 'Keep views'}
          confirmLabel={phase === 'solved' ? 'Discard result' : 'Discard views'}
          destructive
          busy={cancelling.pending}
          onCancel={() => setConfirmCancel(false)}
          onConfirm={() => cancelSession()}
        />
      )}
    </>
  );
}
