import { useEffect, useState } from 'react';
import { api, errorMessage, isAbort } from '../api/client';
import { useDocumentVisible } from '../lib/hooks';
import { useOffline } from '../state/context';
import { Button, Card } from './primitives';

/** Live sharpness while somebody turns the lens: the number to maximise, against the best one so far. */
export function FocusCard({ camera, streaming, active }: { camera: string; streaming: boolean; active: boolean }) {
  const [on, setOn] = useState(false);
  const [value, setValue] = useState<number | null>(null);
  const [best, setBest] = useState(0);
  const [error, setError] = useState<string | undefined>(undefined);
  const visible = useDocumentVisible();
  const offline = useOffline();
  const running = on && active && visible && !offline;
  useEffect(() => {
    if (!running) return;
    const ctl = new AbortController();
    void (async () => {
      while (!ctl.signal.aborted) {
        const next = performance.now() + 100; // at most 10 a second; the daemon waits for a new frame
        try {
          const f = await api.focus(camera, { signal: ctl.signal });
          if (ctl.signal.aborted) return;
          setValue(f.sharpness);
          setBest((b) => Math.max(b, f.sharpness));
          setError(undefined);
        } catch (e) {
          if (ctl.signal.aborted || isAbort(e)) return;
          setError(errorMessage(e));
          await new Promise((r) => setTimeout(r, 1000));
        }
        await new Promise((r) => setTimeout(r, Math.max(0, next - performance.now())));
      }
    })();
    return () => ctl.abort();
  }, [running, camera]);
  const pct = value != null && best > 0 ? Math.round((value / best) * 100) : 0;
  return (
    <Card title="Focus" stack>
      <div className="small muted">
        Point the camera at a tag or calibration board and hold both still. Turn the lens until the bar stays full: past the sharpest point it drops again.
      </div>
      {on && (
        <div className="focus-readout">
          <div className="bar tall" role="meter" aria-label="Sharpness compared with the best so far" aria-valuemin={0} aria-valuemax={100} aria-valuenow={pct}>
            <div style={{ width: `${pct}%`, background: 'var(--text)' }} />
          </div>
          <div className="mono">
            {value == null ? '—' : value.toFixed(1)} <span className="muted">best {best.toFixed(1)}</span>
          </div>
        </div>
      )}
      {on && error && <div className="field-error">{error}</div>}
      <div style={{ display: 'flex', gap: 8 }}>
        <Button
          needsDaemon
          disabled={!on && !streaming}
          onClick={() => {
            setValue(null);
            setBest(0);
            setError(undefined);
            setOn(!on);
          }}
        >
          {on ? 'Stop focus check' : 'Start focus check'}
        </Button>
        {on && <Button onClick={() => setBest(value ?? 0)}>Reset best</Button>}
      </div>
    </Card>
  );
}
