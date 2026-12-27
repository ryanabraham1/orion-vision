import { useEffect, useMemo, useRef, useState } from 'react';
import { ApiError, api, errorMessage, urls } from '../api/client';
import type { FieldLayout, FieldModeSetting, LogLevel, NetworkInterface, NetworkSettings, NtCandidate, Settings, Status as StatusT } from '../api/types';
import { rebase } from '../lib/diff';
import { fmtUptime } from '../lib/format';
import { useAction, useAsync, useDocumentTitle } from '../lib/hooks';
import { useLive, useLiveStore } from '../state/context';
import { useUnsavedGuard } from '../lib/guard';
import { DirtyBar } from '../ui/DirtyBar';
import { ConfirmDialog } from '../ui/Modal';
import { FIELD_LIMIT_MBPS, FIELD_MODES, NETWORK_RANGES } from '../lib/network';
import { validateNumber } from '../ui/form';
import { BandwidthUsage, NoBandwidthReport } from '../ui/BandwidthUsage';
import { Button, Card, Disclosure, ErrorNotice, InlineError, Kv, LinkButton, Loading, MoreHint, PageHead, Segmented, SelectField, Status, TabPanel, Tabs, TextField, type TabSpec } from '../ui/primitives';
import { useHashTab } from '../lib/route';
import { useToast } from '../ui/Toasts';
import { ModelsTab } from '../ui/ModelsCard';
import { AddressCard, SoftwareUpdateCard } from '../ui/DeviceCards';
import { TimeSyncRows } from './Overview';

/** WPILib's 10.TE.AM.2 for a team number: no leading zeros (254 -> 10.2.54.2, 5 -> 10.0.5.2). */
export function ntAddressForTeam(team: number): string {
  return `10.${Math.floor(team / 100)}.${team % 100}.2`;
}

export function validTeam(text: string): number | null {
  const t = text.trim();
  if (!/^\d+$/.test(t)) return null;
  const n = Number(t);
  return n >= 1 && n <= 25599 ? n : null;
}

const isNumericHost = (h: string) => /^[\d.]+$/.test(h) || h.includes(':');

export type FormKey = 'team' | 'ntServer' | 'hostname' | 'fieldLayout' | 'fieldMode' | 'comp' | 'home' | 'sseHz' | 'ntHz';

/** Which form field a daemon 400 is about (its message starts with the field name), so it can show under that field instead of in the unsaved bar. */
const REJECT_FIELDS: [RegExp, FormKey][] = [
  [/ntServer/i, 'ntServer'],
  [/network\.competitionBudgetMbps/i, 'comp'],
  [/network\.homeBudgetMbps/i, 'home'],
  [/network\.sseFrameHz/i, 'sseHz'],
  [/network\.ntConvenienceHz/i, 'ntHz'],
  [/network\.fieldMode/i, 'fieldMode'],
];
export function rejectedField(e: unknown): FormKey | null {
  if (!(e instanceof ApiError) || e.status !== 400) return null;
  return REJECT_FIELDS.find(([re]) => re.test(e.message))?.[1] ?? null;
}

function fmtLink(n: NetworkInterface): string {
  const state = n.operstate === 'up' ? 'Up' : n.operstate === 'down' ? 'Down' : 'Unknown';
  if (n.operstate !== 'up' || n.speedMbps == null) return state;
  return `${state}, ${n.speedMbps >= 1000 ? `${n.speedMbps / 1000} Gbit/s` : `${n.speedMbps} Mbit/s`}`;
}

/** Every robot address the daemon tries, with a text state (and the last error) per candidate: never colour alone. */
export function CandidateList({ candidates }: { candidates: NtCandidate[] }) {
  return (
    <ul className="cand-list" aria-label="Robot addresses tried">
      {candidates.map((c) => (
        <li key={`${c.host}:${c.port}`} className="cand" data-connected={c.connected || undefined}>
          <span className={`cand-host ${isNumericHost(c.host) ? 'mono' : ''}`}>
            {c.host}
            {c.port !== 5810 && <span className="mono">:{c.port}</span>}
            {c.address && c.address !== c.host && <span className="small muted mono"> {c.address}</span>}
          </span>
          <span className="cand-state">
            {c.connected ? (
              <Status tone="ok">Connected</Status>
            ) : (
              <>
                <Status tone="neutral">Not connected</Status>
                {c.lastError && <span className="small muted">{c.lastError}</span>}
              </>
            )}
          </span>
        </li>
      ))}
    </ul>
  );
}

function NetworkRows({ status }: { status: StatusT }) {
  const nics = status.system.network ?? [];
  return (
    <>
      {nics.map((n) => (
        <div key={n.name} className="nic">
          <Kv k={`${n.name} address`}>{n.ipv4.length + n.ipv6.length === 0 ? '—' : [...n.ipv4, ...n.ipv6].map((a) => <div key={a}>{a}</div>)}</Kv>
          <Kv k={`${n.name} link`} ui>
            {fmtLink(n)}
          </Kv>
          <Kv k={`${n.name} MAC`}>{n.mac || '—'}</Kv>
        </div>
      ))}
    </>
  );
}

/** Bandwidth fields as typed. `null` = the daemon sends no `network` settings (older oriond): the card says so and nothing is sent. */
export type NetForm = { fieldMode: FieldModeSetting; comp: string; home: string; sseHz: string; ntHz: string };
export type SettingsForm = { team: string; ntServer: string; hostname: string; fieldLayout: string; net: NetForm | null };

export function toForm(s: Settings): SettingsForm {
  const n = s.network;
  return {
    team: s.teamNumber == null ? '' : String(s.teamNumber),
    ntServer: s.ntServer ?? '',
    hostname: s.hostname,
    fieldLayout: s.fieldLayout,
    net: n ? { fieldMode: n.fieldMode, comp: String(n.competitionBudgetMbps), home: n.homeBudgetMbps == null ? '' : String(n.homeBudgetMbps), sseHz: String(n.sseFrameHz), ntHz: n.ntConvenienceHz == null ? '' : String(n.ntConvenienceHz) } : null,
  };
}

const rangeText = (min: number, max: number) => `${min} to ${max}`;

/** A number field that may be left empty (meaning "no limit" / "every frame"). */
function optionalNumber(text: string, o: { min: number; max: number; integer?: boolean }): { n: number | null; error?: string } {
  if (text.trim() === '') return { n: null };
  const r = validateNumber(text, o);
  return r.error ? { n: null, error: `Enter a ${o.integer ? 'whole number' : 'number'} from ${rangeText(o.min, o.max)}, or leave empty` } : { n: r.n ?? null };
}

export function validateSettings(f: SettingsForm): Partial<Record<FormKey, string>> {
  const e: Partial<Record<FormKey, string>> = {};
  if (f.net) {
    const r = NETWORK_RANGES;
    const comp = validateNumber(f.net.comp, r.competitionBudgetMbps);
    if (comp.error) e.comp = `Enter a number from ${rangeText(r.competitionBudgetMbps.min, r.competitionBudgetMbps.max)}`;
    const home = optionalNumber(f.net.home, r.homeBudgetMbps);
    if (home.error) e.home = home.error;
    const hz = validateNumber(f.net.sseHz, { ...r.sseFrameHz, integer: true });
    if (hz.error) e.sseHz = `Enter a whole number from ${rangeText(r.sseFrameHz.min, r.sseFrameHz.max)}`;
    const nt = optionalNumber(f.net.ntHz, r.ntConvenienceHz);
    if (nt.error) e.ntHz = `Enter a rate in Hz (0 turns them off), or leave empty for every frame`;
  }
  if (f.team.trim() !== '') {
    if (!/^\d+$/.test(f.team.trim()) || Number(f.team) < 1 || Number(f.team) > 25599) e.team = 'Enter a team number from 1 to 25599, or leave empty';
  }
  if (f.ntServer.trim() !== '' && (!/^[A-Za-z0-9._:[\]-]+$/.test(f.ntServer.trim()) || f.ntServer.length > 253)) e.ntServer = 'Use a host name, IPv4 address or [IPv6], with an optional :port';
  if (!/^[A-Za-z0-9-]{1,63}$/.test(f.hostname)) e.hostname = 'Use 1 to 63 letters, digits or -';
  return e;
}

/** The `network` part of the patch: only what changed against the saved settings (every field when `base` is not given). */
function networkPatch(net: NetForm, base: NetworkSettings | undefined): Partial<NetworkSettings> | undefined {
  const want: NetworkSettings = {
    fieldMode: net.fieldMode,
    competitionBudgetMbps: Number(net.comp.replace(',', '.')),
    homeBudgetMbps: net.home.trim() === '' ? null : Number(net.home.replace(',', '.')),
    sseFrameHz: Number(net.sseHz),
    ntConvenienceHz: net.ntHz.trim() === '' ? null : Number(net.ntHz.replace(',', '.')),
  };
  if (!base) return want;
  const out: Partial<NetworkSettings> = {};
  for (const k of Object.keys(want) as (keyof NetworkSettings)[]) if (want[k] !== base[k]) (out as Record<string, unknown>)[k] = want[k];
  return Object.keys(out).length ? out : undefined;
}

export function settingsPatch(f: SettingsForm, base?: Settings): Partial<Settings> {
  const network = f.net && (base ? base.network !== undefined : true) ? networkPatch(f.net, base?.network) : undefined;
  return {
    teamNumber: f.team.trim() === '' ? null : Number(f.team),
    ntServer: f.ntServer.trim() === '' ? null : f.ntServer.trim(),
    hostname: f.hostname,
    fieldLayout: f.fieldLayout,
    ...(network ? { network: network as NetworkSettings } : {}),
  };
}

const formValue = (f: SettingsForm, k: FormKey): string => {
  if (k === 'team' || k === 'ntServer' || k === 'hostname' || k === 'fieldLayout') return f[k];
  if (!f.net) return '';
  return k === 'fieldMode' ? f.net.fieldMode : f.net[k];
};

function robotReport(fms: boolean | null | undefined): string {
  if (fms === true) return 'Robot reports: connected to a field';
  if (fms === false) return 'Robot reports: not connected to a field';
  return 'Robot reports: nothing yet (robot code does not publish the field state, or the robot is not connected)';
}

/** Field mode, budgets and the advanced rates, with the live usage readout on top. */
function BandwidthCard({ form, setForm, errors, fms }: { form: SettingsForm; setForm: (f: SettingsForm) => void; errors: Partial<Record<FormKey, string>>; fms: boolean | null | undefined }) {
  const net = form.net;
  const set = (patch: Partial<NetForm>) => net && setForm({ ...form, net: { ...net, ...patch } });
  const comp = net ? Number(net.comp.replace(',', '.')) : NaN;
  return (
    <Card title="Network bandwidth" stack>
      {net && (
        <>
          <div className="small muted">
            <MoreHint more="The vision pipeline, NetworkTables and recording are never slowed.">
              Orion keeps camera previews and dashboard traffic under a budget. The field radio allows each team {FIELD_LIMIT_MBPS} Mbit/s, shared with the robot.
            </MoreHint>
          </div>
          <BandwidthUsage />
        </>
      )}
      {!net ? (
        <NoBandwidthReport />
      ) : (
        <>
          <Segmented legend="Field mode" name="field-mode" value={net.fieldMode} onChange={(v) => set({ fieldMode: v })} describedBy="fm-desc fm-robot" options={FIELD_MODES.map((m) => ({ value: m.value, label: m.label }))}>
            <div id="fm-desc" className="seg-desc small muted">
              {FIELD_MODES.find((m) => m.value === net.fieldMode)?.help}
            </div>
            <div id="fm-robot" className="small muted fm-robot">
              {robotReport(fms)}
            </div>
            {errors.fieldMode && <div className="field-error">{errors.fieldMode}</div>}
          </Segmented>
          <div className="form-grid">
            <TextField
              label="Field budget (Mbit/s)"
              inputMode="decimal"
              autoComplete="off"
              className="mono"
              value={net.comp}
              error={errors.comp}
              hint={
                <>
                  Used while field mode is on. Keep it below the {FIELD_LIMIT_MBPS} Mbit/s field limit.
                  {!errors.comp && comp >= FIELD_LIMIT_MBPS && <span className="warn"> This is at or above the field limit.</span>}
                </>
              }
              more="The robot shares the same limit, so leave it room."
              onChange={(e) => set({ comp: e.target.value })}
            />
            <TextField
              label="Home budget (Mbit/s)"
              inputMode="decimal"
              autoComplete="off"
              className="mono"
              value={net.home}
              error={errors.home}
              placeholder="No limit"
              hint="Used while field mode is off. Empty = no limit."
              onChange={(e) => set({ home: e.target.value })}
            />
          </div>
          <Disclosure label="Advanced" forceOpen={!!(errors.sseHz || errors.ntHz)} className="advanced">
            <div className="form-grid bw-adv">
              <TextField
                label="Dashboard event rate (per second)"
                inputMode="numeric"
                autoComplete="off"
                className="mono"
                value={net.sseHz}
                error={errors.sseHz}
                hint="Tag updates per second to each open dashboard, per camera."
                more="Lower uses less bandwidth but moves the tag outlines less smoothly. 1 to 30."
                onChange={(e) => set({ sseHz: e.target.value })}
              />
              <TextField
                label="NetworkTables convenience rate (Hz)"
                inputMode="decimal"
                autoComplete="off"
                className="mono"
                value={net.ntHz}
                error={errors.ntHz}
                placeholder="Every frame"
                hint="How often the extra topics (pose, tag ids, fps …) are published. Empty = every frame, 0 = off."
                more="The observation topic your robot code reads is always published every frame."
                onChange={(e) => set({ ntHz: e.target.value })}
              />
            </div>
          </Disclosure>
        </>
      )}
    </Card>
  );
}

// ---------- logs ----------

const LEVELS: LogLevel[] = ['debug', 'info', 'warn', 'error'];

function fmtLogTime(ms: number): string {
  const d = new Date(ms);
  return d.toLocaleTimeString([], { hour12: false });
}

function LogViewer() {
  const store = useLiveStore();
  const logs = useLive((s) => s.logs);
  const [level, setLevel] = useState<LogLevel>('info');
  const [follow, setFollow] = useState(true);
  const boxRef = useRef<HTMLDivElement>(null);
  const initial = useAsync(async (signal) => {
    const r = await api.logs(500, { signal });
    store.seedLogs(r.lines);
    return r.lines.length;
  }, 'logs');
  const min = LEVELS.indexOf(level);
  const shown = useMemo(() => logs.filter((l) => LEVELS.indexOf(l.level) >= min).slice(-300), [logs, min]);
  useEffect(() => {
    if (follow && boxRef.current) boxRef.current.scrollTop = boxRef.current.scrollHeight;
  }, [shown, follow]);
  return (
    <Card title="Logs" stack live>
      <div style={{ display: 'flex', flexWrap: 'wrap', gap: '8px 16px', alignItems: 'flex-end' }}>
        <div style={{ width: 160 }}>
          <SelectField label="Show" value={level} onChange={(e) => setLevel(e.target.value as LogLevel)}>
            <option value="debug">Everything</option>
            <option value="info">Info and above</option>
            <option value="warn">Warnings and errors</option>
            <option value="error">Errors only</option>
          </SelectField>
        </div>
        <label className="check left">
          <input type="checkbox" checked={follow} onChange={(e) => setFollow(e.target.checked)} />
          Follow new lines
        </label>
        <div style={{ marginLeft: 'auto' }}>
          <LinkButton href={urls.logs()} download="orion-logs.zip" needsDaemon>
            Download logs
          </LinkButton>
        </div>
      </div>
      <div className="small muted">The download also holds older log files, the system log and the current settings: attach it when you ask for help.</div>
      {initial.error && logs.length === 0 ? (
        <ErrorNotice error={initial.error} title="Cannot load the log" onRetry={initial.reload} />
      ) : (
        // A scrollable region must be reachable by keyboard, otherwise its overflow is unreadable without a mouse.
        // eslint-disable-next-line jsx-a11y/no-noninteractive-tabindex
        <div ref={boxRef} className="logbox" role="log" aria-label="Coprocessor log" aria-live="off" tabIndex={0}>
          {shown.length === 0 ? (
            <div className="muted">{initial.loading ? 'Loading…' : 'No log lines at this level.'}</div>
          ) : (
            shown.map((l, i) => (
              <div key={`${l.tsMs}-${l.seq ?? i}`} className={`l lvl-${l.level}`}>
                <span className="muted">{fmtLogTime(l.tsMs)}</span>
                <span>{l.level === 'warn' ? 'WARN' : l.level.toUpperCase().slice(0, 5)}</span>
                <span className="m">{l.msg}</span>
              </div>
            ))
          )}
        </div>
      )}
    </Card>
  );
}

// ---------- page ----------

function layoutNameFromFile(name: string): string {
  return name.replace(/\.json$/i, '').replace(/[^A-Za-z0-9_.-]+/g, '-').replace(/^[.-]+/, '').slice(0, 64) || 'custom';
}

type Confirm = 'restart' | 'reboot' | 'import' | 'delete-layout' | null;

type SettingsTab = 'robot' | 'field' | 'models' | 'device' | 'diagnostics';
const SETTINGS_TAB_IDS: readonly SettingsTab[] = ['robot', 'field', 'models', 'device', 'diagnostics'];

export default function SettingsPage() {
  useDocumentTitle('Settings');
  const [tab, setTab] = useHashTab(SETTINGS_TAB_IDS, 'robot');
  const notify = useToast();
  const status = useLive((s) => s.status);
  const settings = useAsync((signal) => api.settings({ signal }), 'settings');
  const fields = useAsync<FieldLayout[]>((signal) => api.fields(false, { signal }), 'fields');
  const base = settings.data;
  const [form, setForm] = useState<SettingsForm | null>(null);
  const [prevBase, setPrevBase] = useState<Settings | undefined>(undefined);
  if (base && prevBase !== base) {
    setPrevBase(base);
    setForm(toForm(base));
  }
  const [confirm, setConfirm] = useState<Confirm>(null);
  const [confirmError, setConfirmError] = useState<string | undefined>(undefined);
  const [pendingImport, setPendingImport] = useState<File | null>(null);
  // The daemon validates too: a 400 that names a field is shown under that field until its text changes.
  const [rejected, setRejected] = useState<{ key: FormKey; value: string; message: string } | null>(null);
  const importRef = useRef<HTMLInputElement>(null);
  const layoutRef = useRef<HTMLInputElement>(null);

  const errors = form ? validateSettings(form) : {};
  if (form && rejected && formValue(form, rejected.key) === rejected.value && !errors[rejected.key]) errors[rejected.key] = rejected.message;
  const dirty = !!(base && form && JSON.stringify(toForm(base)) !== JSON.stringify(form));
  const valid = Object.keys(errors).length === 0;
  useUnsavedGuard(dirty);

  const [save, saving] = useAction(async () => {
    if (!form) return;
    let s: Settings;
    try {
      s = await api.saveSettings(settingsPatch(form, base));
    } catch (e) {
      const key = rejectedField(e);
      if (key) setRejected({ key, value: formValue(form, key), message: (e as ApiError).message.replace(/^network\.\w+:\s*/, '') });
      throw e;
    }
    setRejected(null);
    // What was typed while the save ran is not in the answer: it stays, unsaved.
    setPrevBase(s);
    setForm((f) => f && rebase(form, f, toForm(s)));
    settings.setData(s);
    notify('success', 'Settings saved');
  });
  const [upload, uploading] = useAction(async (file: File) => {
    let json: unknown;
    try {
      json = JSON.parse(await file.text());
    } catch {
      throw new Error('That file is not valid JSON');
    }
    const name = layoutNameFromFile(file.name);
    const l = await api.uploadField(name, json);
    fields.reload();
    setForm((f) => (f ? { ...f, fieldLayout: l.name } : f));
    notify('success', `Layout “${l.name}” uploaded. Save changes to use it.`);
  });
  const [run, running] = useAction(async (kind: Exclude<Confirm, null>) => {
    if (kind === 'restart') {
      await api.restart();
      notify('success', 'Restarting the vision software. The dashboard reconnects by itself.');
    } else if (kind === 'reboot') {
      await api.reboot();
      notify('success', 'Rebooting the device. The dashboard reconnects when it is back.');
    } else if (kind === 'import') {
      if (!pendingImport) return;
      const r = await api.importConfig(pendingImport);
      notify('success', `Imported ${r.calibrations} calibrations and ${r.fields} field layouts`);
      settings.reload();
      fields.reload();
    } else if (kind === 'delete-layout') {
      if (!form) return;
      await api.deleteField(form.fieldLayout);
      setForm({ ...form, fieldLayout: base?.fieldLayout ?? form.fieldLayout });
      fields.reload();
      notify('success', 'Layout deleted');
    }
    setConfirm(null);
    setPendingImport(null);
  });
  const doConfirm = async () => {
    if (!confirm) return;
    setConfirmError(undefined);
    await run(confirm);
  };
  useEffect(() => {
    if (running.error) setConfirmError(errorMessage(running.error));
  }, [running.error]);

  const selectedLayout = fields.data?.find((l) => l.name === form?.fieldLayout);
  const canDeleteLayout = !!selectedLayout && !selectedLayout.builtin && selectedLayout.name !== base?.fieldLayout;
  const teamN = form ? validTeam(form.team) : null;
  const derived = teamN != null ? ntAddressForTeam(teamN) : '10.TE.AM.2';
  const nt = status?.nt;
  const candidates = nt?.candidates ?? [];

  const idBase = 'settings';
  const has = (...keys: FormKey[]) => keys.some((k) => !!errors[k]);
  const tabs: TabSpec<SettingsTab>[] = [
    { id: 'robot', label: 'Robot', flagged: has('team', 'ntServer', 'fieldMode', 'comp', 'home', 'sseHz', 'ntHz') },
    { id: 'field', label: 'Field', flagged: has('fieldLayout') },
    { id: 'models', label: 'Models' },
    { id: 'device', label: 'Device', flagged: has('hostname') },
    { id: 'diagnostics', label: 'Diagnostics' },
  ];

  const confirmText: Record<Exclude<Confirm, null>, { title: string; body: string; label: string }> = {
    restart: { title: 'Restart the vision software?', body: 'Detection and any recording stop while it restarts, usually for a few seconds.', label: 'Restart software' },
    reboot: { title: 'Reboot the device?', body: 'The whole coprocessor restarts. Detection and recording stop for about a minute. The dashboard reconnects when it is back.', label: 'Reboot device' },
    import: { title: 'Import settings?', body: `This replaces the current settings, camera setups and calibrations with the contents of ${pendingImport?.name ?? 'the file'}.`, label: 'Import and replace' },
    'delete-layout': { title: `Delete the layout “${form?.fieldLayout ?? ''}”?`, body: 'The file is removed from the coprocessor.', label: 'Delete layout' },
  };

  return (
    <>
      <PageHead title="Settings" sub="Robot, device and software" />

      {settings.error && !base ? (
        <ErrorNotice title="Cannot load the settings" error={settings.error} onRetry={settings.reload} />
      ) : !form ? (
        <Loading label="Loading settings…" />
      ) : (
        <>
          <Tabs label="Settings sections" idBase={idBase} tabs={tabs} value={tab} onChange={setTab} />

          <TabPanel idBase={idBase} id="robot" active={tab === 'robot'}>
            <div className="cols">
              <div className="stack-24">
                <Card title="Robot" stack>
                  <div className="form-grid">
                    <TextField
                      label="Team number"
                      inputMode="numeric"
                      autoComplete="off"
                      value={form.team}
                      error={errors.team}
                      hint={teamN != null ? `Robot address: ${derived}` : 'Enter 1 to 25599 to find the robot (10.TE.AM.2)'}
                      onChange={(e) => setForm({ ...form, team: e.target.value })}
                      placeholder="e.g. 3256"
                    />
                    <TextField
                      label="Robot address"
                      hint="Optional. Overrides the team number."
                      more="The dashboard then talks only to this host or address: host, a.b.c.d or [v6], each with an optional :port."
                      autoComplete="off"
                      spellCheck={false}
                      value={form.ntServer}
                      error={errors.ntServer}
                      onChange={(e) => setForm({ ...form, ntServer: e.target.value })}
                      placeholder={derived}
                    />
                  </div>
                </Card>
                <BandwidthCard form={form} setForm={setForm} errors={errors} fms={status?.network?.fieldMode.fmsAttached} />
              </div>
              <div className="stack-24">
                <Card title="Robot connection" live>
                  <Kv k="Status" ui>
                    {nt ? nt.connected ? <Status tone="ok">Connected</Status> : <Status tone="warn">Not connected</Status> : '—'}
                  </Kv>
                  <Kv k="Connected address">{nt?.connected ? (nt.connectedAddress ?? nt.server ?? '—') : '—'}</Kv>
                  <Kv k="Found by" ui>
                    {nt?.discovery === 'explicit' ? 'Robot address' : nt?.discovery === 'team' ? `Team number${nt.teamNumber ? ` ${nt.teamNumber}` : ''}` : nt?.discovery === 'none' ? 'Nothing set: enter a team number' : '—'}
                  </Kv>
                  {nt?.protocol && <Kv k="Protocol" ui>{nt.protocol}</Kv>}
                  {nt?.lastError && !nt.connected && <Kv k="Last error" ui>{nt.lastError}</Kv>}
                  {candidates.length > 1 ? (
                    // Open by itself while nothing is connected: that is when the list is the diagnosis.
                    <Disclosure label={`${candidates.length} addresses tried`} forceOpen={!nt?.connected} className="cand-disclosure">
                      <div className="cand-block">
                        <div className="small muted">Every address is tried on each reconnect; the first to answer is kept.</div>
                        <CandidateList candidates={candidates} />
                      </div>
                    </Disclosure>
                  ) : (
                    candidates.length === 1 && (
                      <div className="cand-block">
                        <div className="small muted">{nt?.discovery === 'explicit' ? 'The address in use' : 'The address tried'}</div>
                        <CandidateList candidates={candidates} />
                      </div>
                    )
                  )}
                </Card>
              </div>
            </div>
          </TabPanel>

          <TabPanel idBase={idBase} id="field" active={tab === 'field'}>
            <div className="tab-narrow stack-24">
              <Card title="Field layout" stack>
                <SelectField label="Layout in use" hint="Where every tag is on the field. Used for the robot pose and by map-guided search." value={form.fieldLayout} onChange={(e) => setForm({ ...form, fieldLayout: e.target.value })}>
                  {fields.data
                    ? fields.data.map((l) => (
                        <option key={l.name} value={l.name}>
                          {l.name}
                          {l.builtin ? '' : ' (custom)'}
                        </option>
                      ))
                    : <option value={form.fieldLayout}>{form.fieldLayout}</option>}
                  {fields.data && !fields.data.some((l) => l.name === form.fieldLayout) && <option value={form.fieldLayout}>{form.fieldLayout}</option>}
                </SelectField>
                {fields.error && <ErrorNotice title="Cannot load the field layouts" error={fields.error} onRetry={fields.reload} />}
                <div style={{ display: 'flex', flexWrap: 'wrap', gap: 8 }}>
                  <Button onClick={() => layoutRef.current?.click()} busy={uploading.pending} needsDaemon>
                    Upload layout file
                  </Button>
                  {canDeleteLayout && (
                    <Button variant="danger" needsDaemon onClick={() => setConfirm('delete-layout')}>
                      Delete this layout
                    </Button>
                  )}
                </div>
                <InlineError error={uploading.error} />
                <div className="small muted">Upload a WPILib field layout JSON file (2026 or 2027 format). It appears in the list under the file name. Robots on WPILib 2027 measure from the field centre: use a layout ending in “-centered” or a 2027 file.</div>
                <input
                  ref={layoutRef}
                  type="file"
                  accept=".json,application/json"
                  className="sr-only"
                  tabIndex={-1}
                  aria-label="Field layout file to upload"
                  onChange={(e) => {
                    const f = e.target.files?.[0];
                    e.target.value = '';
                    if (f) upload(f);
                  }}
                />
              </Card>
            </div>
          </TabPanel>

          <TabPanel idBase={idBase} id="models" active={tab === 'models'}>
            <ModelsTab active={tab === 'models'} />
          </TabPanel>

          <TabPanel idBase={idBase} id="device" active={tab === 'device'}>
            <div className="cols">
              <div className="stack-24">
                <Card title="Device" stack>
                  <TextField label="Device name" autoComplete="off" spellCheck={false} value={form.hostname} error={errors.hostname} hint="Used as the host name on the network." onChange={(e) => setForm({ ...form, hostname: e.target.value })} />
                </Card>
                <AddressCard team={base?.teamNumber ?? null} />
                <Card title="Settings and backup">
                  <div className="row-item">
                    <div className="grow">
                      <div className="t">Export settings</div>
                      <div className="small muted">Save all settings, camera setups and calibrations to a file.</div>
                    </div>
                    <LinkButton href={urls.exportConfig()} download="orion-config.zip" needsDaemon>
                      Export
                    </LinkButton>
                  </div>
                  <div className="row-item">
                    <div className="grow">
                      <div className="t">Import settings</div>
                      <div className="small muted">Load settings from an exported file. Replaces what is here now.</div>
                    </div>
                    <Button onClick={() => importRef.current?.click()} needsDaemon>
                      Import
                    </Button>
                    <input
                      ref={importRef}
                      type="file"
                      accept=".zip,application/zip"
                      className="sr-only"
                      tabIndex={-1}
                      aria-label="Settings file to import"
                      onChange={(e) => {
                        const f = e.target.files?.[0];
                        e.target.value = '';
                        if (f) {
                          setPendingImport(f);
                          setConfirm('import');
                        }
                      }}
                    />
                  </div>
                </Card>
              </div>
              <div className="stack-24">
                <SoftwareUpdateCard active={tab === 'device'} />
                <Card title="Restart">
                  <div className="row-item">
                    <div className="grow">
                      <div className="t">Restart vision software</div>
                      <div className="small muted">Stops detection and recording while it restarts.</div>
                    </div>
                    <Button needsDaemon onClick={() => setConfirm('restart')}>
                      Restart software
                    </Button>
                  </div>
                  <div className="row-item">
                    <div className="grow">
                      <div className="t">Reboot device</div>
                      <div className="small muted">Restarts the whole coprocessor. The dashboard reconnects when it is back.</div>
                    </div>
                    <Button needsDaemon onClick={() => setConfirm('reboot')}>
                      Reboot device
                    </Button>
                  </div>
                </Card>
              </div>
            </div>
          </TabPanel>

          <TabPanel idBase={idBase} id="diagnostics" active={tab === 'diagnostics'}>
            <div className="cols">
              <div className="stack-24">
                <LogViewer />
                <Card title="Network" live>
                  <Kv k="Hostname" ui>
                    {status ? `${status.hostname}.local` : '—'}
                  </Kv>
                  <Kv k="Dashboard address">{window.location.host || '—'}</Kv>
                  {status && <NetworkRows status={status} />}
                  {status?.otherDevices?.map((o) => (
                    <Kv key={o.id} k={`Coprocessor ${o.name || o.id}`} ui>
                      {o.version}, {o.cameras.length ? `cameras ${o.cameras.join(', ')}` : 'no cameras'}
                    </Kv>
                  ))}
                </Card>
              </div>
              <div className="stack-24">
                <Card title="Time sync" live>
                  {status ? <TimeSyncRows status={status} /> : <Loading />}
                </Card>
                <Card title="Software" live>
                  {status ? (
                    <>
                      {status.system.deviceModel && (
                        <Kv k="Device" ui>
                          {status.system.deviceModel}
                        </Kv>
                      )}
                      <Kv k="Version">{status.version}</Kv>
                      <Kv k="Build">{status.gitSha}</Kv>
                      <Kv k="Detector" ui>
                        {status.simdBackend}
                      </Kv>
                      <Kv k="Uptime">{fmtUptime(status.uptimeS)}</Kv>
                    </>
                  ) : (
                    <Loading />
                  )}
                </Card>
              </div>
            </div>
          </TabPanel>
        </>
      )}
      <DirtyBar dirty={dirty} saving={saving.pending} error={dirty && saving.error && !rejectedField(saving.error) ? errorMessage(saving.error) : undefined} problem={valid ? undefined : 'Fix the highlighted fields to save.'} onSave={() => save()} onDiscard={() => {
          saving.clear();
          if (base) setForm(toForm(base));
        }} label="Unsaved settings" />
      {confirm && (
        <ConfirmDialog
          title={confirmText[confirm].title}
          body={confirmText[confirm].body}
          confirmLabel={confirmText[confirm].label}
          destructive={confirm !== 'restart'}
          busy={running.pending}
          error={confirmError}
          onCancel={() => {
            setConfirm(null);
            setConfirmError(undefined);
            setPendingImport(null);
          }}
          onConfirm={doConfirm}
        />
      )}
    </>
  );
}
