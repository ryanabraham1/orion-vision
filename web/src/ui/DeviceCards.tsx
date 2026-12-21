import { useEffect, useRef, useState } from 'react';
import { ApiError, api, errorMessage } from '../api/client';
import type { NetworkAddress, UpdateStatus } from '../api/types';
import { useAction, useAsync } from '../lib/hooks';
import { useLive, useOffline } from '../state/context';
import { ConfirmDialog } from './Modal';
import { Button, Card, ErrorNotice, InlineError, Kv, Loading, Segmented, Status, TextField } from './primitives';
import { useToast } from './Toasts';

const RESULT: Record<'succeeded' | 'rolled_back' | 'failed', { tone: 'ok' | 'warn' | 'bad'; text: (to: string) => string }> = {
  succeeded: { tone: 'ok', text: (to) => `Updated to ${to}` },
  rolled_back: { tone: 'warn', text: (to) => `The update to ${to} did not work. The previous version is back.` },
  failed: { tone: 'bad', text: (to) => `The update to ${to} failed` },
};

/** Installs a release file. The coprocessor checks it, and goes back by itself when the new version does not start. */
export function SoftwareUpdateCard({ active }: { active: boolean }) {
  const version = useLive((s) => s.status?.version);
  const offline = useOffline();
  const notify = useToast();
  // Loaded again when the version changes or the connection comes back: both happen during an update.
  const update = useAsync<UpdateStatus>((signal) => api.updateStatus({ signal }), `update-${version ?? ''}-${offline}`);
  const [file, setFile] = useState<File | null>(null);
  const [progress, setProgress] = useState<number | null>(null);
  const [error, setError] = useState<string | undefined>(undefined);
  const input = useRef<HTMLInputElement>(null);
  const u = update.data;
  const installing = u?.state === 'installing';
  const { reload } = update;
  useEffect(() => {
    if (!installing || offline || !active) return;
    const t = setInterval(reload, 2000);
    return () => clearInterval(t);
  }, [installing, offline, active, reload]);

  const install = async () => {
    if (!file) return;
    setError(undefined);
    setProgress(0);
    try {
      update.setData(await api.installUpdate(file, { onProgress: setProgress }));
      setFile(null);
      notify('success', 'Installing the update. The dashboard reconnects by itself.');
    } catch (e) {
      setError(errorMessage(e));
    } finally {
      setProgress(null);
    }
  };
  const [dismiss, dismissing] = useAction(async () => update.setData(await api.dismissUpdate()));
  const result = u && (u.state === 'succeeded' || u.state === 'rolled_back' || u.state === 'failed') ? RESULT[u.state] : null;
  const pct = progress == null ? 0 : Math.round(progress * 100);
  return (
    <Card title="Software update" stack>
      <Kv k="Installed version">{version ?? '—'}</Kv>
      {result && (
        <div className={`notice ${result.tone === 'bad' ? 'error' : result.tone === 'warn' ? 'warn' : ''}`} role="status">
          <div className="grow">
            <div className="title">{result.text(u?.to ?? 'the new version')}</div>
            {u?.message && <div className="muted">Reason: {u.message}</div>}
          </div>
          <Button size="sm" onClick={() => dismiss()} busy={dismissing.pending} needsDaemon>
            Hide result
          </Button>
        </div>
      )}
      <InlineError error={dismissing.error} />
      {update.error && !u && !offline ? (
        <ErrorNotice title="Cannot load the update state" error={update.error} onRetry={reload} />
      ) : !u ? (
        <Loading />
      ) : installing ? (
        <div role="status">
          <Status tone="neutral">Installing {u.to}…</Status>
          <div className="small muted">Do not switch the robot off. If the new version does not start, the old one comes back by itself. This can take two minutes.</div>
        </div>
      ) : !u.supported ? (
        <div className="small muted">Not available here: {u.reason}.</div>
      ) : (
        <>
          <div>
            <Button onClick={() => input.current?.click()} needsDaemon>
              Choose release file
            </Button>
          </div>
          <div className="small muted">
            The file <span className="mono">orion-vision-…-linux-arm64.tar.gz</span> from the releases page. Settings, calibrations and recordings are kept.
          </div>
        </>
      )}
      <input
        ref={input}
        type="file"
        accept=".gz,.tgz,application/gzip"
        className="sr-only"
        tabIndex={-1}
        aria-label="Release file to install"
        onChange={(e) => {
          const f = e.target.files?.[0];
          e.target.value = '';
          if (f) setFile(f);
        }}
      />
      {file && (
        <ConfirmDialog
          title="Install this version?"
          body={
            <>
              <span className="mono">{file.name}</span> is installed over {version ?? 'the current version'}. Detection and recording stop for about a minute.
              {progress != null && (
                <span className="update-progress">
                  <span className="small" aria-live="polite">
                    {pct >= 100 ? 'Checking the file…' : 'Uploading…'} <span className="mono">{pct} %</span>
                  </span>
                  <span className="bar" role="progressbar" aria-label="Release upload" aria-valuemin={0} aria-valuemax={100} aria-valuenow={pct}>
                    <span style={{ width: `${pct}%`, background: 'var(--text)' }} />
                  </span>
                </span>
              )}
            </>
          }
          confirmLabel="Install"
          busy={progress != null}
          error={error}
          onCancel={() => {
            if (progress != null) return;
            setFile(null);
            setError(undefined);
          }}
          onConfirm={install}
        />
      )}
    </Card>
  );
}

const HOST_MIN = 6;
const HOST_MAX = 19;

export function addressFor(team: number, host: number): string {
  return `10.${Math.floor(team / 100)}.${team % 100}.${host}`;
}

/** DHCP or a fixed 10.TE.AM.x address (SD-card image only). */
export function AddressCard({ team }: { team: number | null }) {
  const offline = useOffline();
  const address = useAsync<NetworkAddress>((signal) => api.address({ signal }), `address-${offline}`);
  const a = address.data;
  const [mode, setMode] = useState<'dhcp' | 'static'>('dhcp');
  const [host, setHost] = useState('11');
  const [seen, setSeen] = useState<NetworkAddress | undefined>(undefined);
  if (a && a !== seen) {
    setSeen(a);
    if (a.mode === 'static' || a.mode === 'dhcp') setMode(a.mode);
    if (a.host != null) setHost(String(a.host));
  }
  const [confirm, setConfirm] = useState(false);
  const [moved, setMoved] = useState<string | null>(null);
  const [apply, applying] = useAction(async () => {
    try {
      const r = await api.saveAddress(mode === 'dhcp' ? { mode } : { mode, host: Number(host) });
      setMoved(r.address ?? 'dhcp');
    } catch (e) {
      // The network can change before the answer is through.
      if (!(e instanceof ApiError) || !e.isNetwork) throw e;
      setMoved(mode === 'dhcp' ? 'dhcp' : team != null ? addressFor(team, Number(host)) : 'dhcp');
    }
    setConfirm(false);
  });
  const hostOk = /^\d+$/.test(host.trim()) && Number(host) >= HOST_MIN && Number(host) <= HOST_MAX;
  const same = !!a && a.mode === mode && (mode === 'dhcp' || (a.team === team && a.host === Number(host)));
  const target = mode === 'static' && team != null && hostOk ? addressFor(team, Number(host)) : null;
  return (
    <Card title="Network address" stack>
      {address.error && !a && !offline ? (
        <ErrorNotice title="Cannot load the address" error={address.error} onRetry={address.reload} />
      ) : !a ? (
        <Loading />
      ) : !a.supported ? (
        <div className="small muted">Not available here: {a.reason}.</div>
      ) : (
        <>
          <Segmented
            legend="Address"
            name="address-mode"
            value={mode}
            onChange={setMode}
            describedBy="address-desc"
            options={[
              { value: 'dhcp', label: 'Automatic (DHCP)' },
              { value: 'static', label: 'Fixed' },
            ]}
          >
            <div id="address-desc" className="seg-desc small muted">
              {mode === 'dhcp'
                ? 'The robot radio hands out the address. Reachable by its device name.'
                : 'Always the same address, also when the radio hands out none. Recommended for competition.'}
              {a.mode === 'custom' && ' The network is set up by hand now; Apply replaces that.'}
            </div>
          </Segmented>
          {mode === 'static' && (
            <TextField
              label="Last number of the address"
              inputMode="numeric"
              autoComplete="off"
              className="mono"
              value={host}
              error={hostOk ? undefined : `Enter a whole number from ${HOST_MIN} to ${HOST_MAX}`}
              hint={team == null ? 'Set and save the team number on the Robot tab first.' : target ? `Address: ${target}` : undefined}
              more="Every coprocessor on the robot needs its own number."
              onChange={(e) => setHost(e.target.value)}
            />
          )}
          <div>
            <Button onClick={() => setConfirm(true)} disabled={same || (mode === 'static' && target == null)} needsDaemon>
              Apply address
            </Button>
          </div>
        </>
      )}
      {moved && (
        <div className="notice" role="status">
          <div className="grow">
            <div className="title">The address is changing</div>
            <div className="muted">
              {moved === 'dhcp' ? (
                'Open the dashboard by its device name if it does not come back here.'
              ) : (
                <>
                  Open the dashboard at <a href={`http://${moved}:${window.location.port || '80'}/`}>{moved}</a>.
                </>
              )}
            </div>
          </div>
        </div>
      )}
      {confirm && (
        <ConfirmDialog
          title="Change the network address?"
          body={target ? `The coprocessor moves to ${target}. This page loses its connection.` : 'The coprocessor asks the radio for an address. This page may lose its connection.'}
          confirmLabel="Change address"
          busy={applying.pending}
          error={applying.error ? errorMessage(applying.error) : undefined}
          onCancel={() => {
            applying.clear();
            setConfirm(false);
          }}
          onConfirm={() => apply()}
        />
      )}
    </Card>
  );
}
