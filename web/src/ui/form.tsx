import { createContext, useCallback, useContext, useEffect, useId, useMemo, useRef, useState, type ReactNode } from 'react';
import { fmtNum } from '../lib/format';
import { MoreHint } from './primitives';

// ---- form validity: Save is disabled while any field holds text that is not a valid value ----

type Validity = { set: (key: string, invalid: boolean) => void; count: number };
const VCtx = createContext<Validity | null>(null);

/** Scopes nest: an inner scope (one tab) counts its own fields and also reports them to the outer one (the whole form). */
export function FormScope({ children, onInvalidCount }: { children: ReactNode; onInvalidCount?: (n: number) => void }) {
  const parent = useContext(VCtx);
  const parentSet = parent?.set;
  const [bad, setBad] = useState<ReadonlySet<string>>(new Set());
  const set = useCallback((key: string, invalid: boolean) => {
    parentSet?.(key, invalid);
    setBad((prev) => {
      if (prev.has(key) === invalid) return prev;
      const next = new Set(prev);
      if (invalid) next.add(key);
      else next.delete(key);
      return next;
    });
  }, [parentSet]);
  const count = bad.size;
  useEffect(() => onInvalidCount?.(count), [count, onInvalidCount]);
  const value = useMemo(() => ({ set, count }), [set, count]);
  return <VCtx.Provider value={value}>{children}</VCtx.Provider>;
}

function useReportValidity(invalid: boolean) {
  const key = useId();
  const ctx = useContext(VCtx);
  const set = ctx?.set;
  useEffect(() => {
    set?.(key, invalid);
    return () => set?.(key, false);
  }, [set, key, invalid]);
}

// ---- number input ----

function show(v: number, decimals?: number): string {
  if (!Number.isFinite(v)) return '';
  return decimals != null ? String(Number(v.toFixed(decimals))) : String(Number(v.toPrecision(10)));
}

export type NumInputProps = {
  id: string;
  value: number;
  onChange: (n: number) => void;
  min?: number;
  max?: number;
  step?: number | 'any';
  decimals?: number;
  integer?: boolean;
  disabled?: boolean;
  compact?: boolean;
  'aria-describedby'?: string;
  'aria-label'?: string;
  onInvalidText?: (msg: string | undefined) => void;
};

export function validateNumber(text: string, o: { min?: number; max?: number; integer?: boolean }): { n?: number; error?: string } {
  const t = text.trim().replace('−', '-').replace(',', '.');
  if (t === '' || !/^[-+]?(\d+\.?\d*|\.\d+)(e[-+]?\d+)?$/i.test(t)) return { error: 'Enter a number' };
  const n = Number(t);
  if (!Number.isFinite(n)) return { error: 'Enter a number' };
  if (o.integer && !Number.isInteger(n)) return { error: 'Enter a whole number' };
  if (o.min != null && n < o.min) return { error: `At least ${fmtNum(o.min, o.integer ? 0 : 3).replace(/\.?0+$/, '')}` };
  if (o.max != null && n > o.max) return { error: `At most ${fmtNum(o.max, o.integer ? 0 : 3).replace(/\.?0+$/, '')}` };
  return { n };
}

/** Text-backed number input: keeps what the user typed, only commits valid values, flags invalid ones. */
export function NumInput({ id, value, onChange, min, max, step = 'any', decimals, integer, disabled, compact, onInvalidText, ...aria }: NumInputProps) {
  const [text, setText] = useState(() => show(value, decimals));
  const [error, setError] = useState<string | undefined>(undefined);
  const committed = useRef(value);
  if (committed.current !== value) {
    // changed from outside (discard, reload): follow it unless the text already means that value
    committed.current = value;
    const parsed = validateNumber(text, { min, max, integer });
    if (parsed.n !== value) {
      setText(show(value, decimals));
      setError(undefined);
    }
  }
  useReportValidity(!!error);
  useEffect(() => onInvalidText?.(error), [error, onInvalidText]);
  return (
    <input
      id={id}
      className={`input mono ${compact ? 'compact' : ''}`}
      type="text"
      inputMode="decimal"
      autoComplete="off"
      spellCheck={false}
      value={text}
      disabled={disabled}
      aria-invalid={error ? true : undefined}
      data-step={step}
      title={error}
      {...aria}
      onChange={(e) => {
        const t = e.target.value;
        setText(t);
        const r = validateNumber(t, { min, max, integer });
        setError(r.error);
        if (r.n !== undefined) {
          committed.current = r.n;
          onChange(r.n);
        }
      }}
      onBlur={() => {
        if (!error) setText(show(committed.current, decimals));
      }}
    />
  );
}

// ---- rows in the "key … value" card style ----

export function RowField({ label, children, error, hint, more, stacked = false, below }: { label: ReactNode; children: (p: { id: string; describedBy?: string }) => ReactNode; error?: string; hint?: ReactNode; /** Longer help shown after "More". */ more?: ReactNode; /** Label above a full-width control instead of beside a 112 px one. */ stacked?: boolean; /** A second control across the whole row, between the value and the help text (a slider). */ below?: ReactNode }) {
  const id = useId();
  const eid = `${id}-e`;
  return (
    <div className={`kv edit ${stacked ? 'stacked' : ''}`}>
      <label htmlFor={id}>{label}</label>
      <span>{children({ id, describedBy: error ? eid : undefined })}</span>
      {below && <span className="row-below">{below}</span>}
      {hint && !error && (
        <span className="row-note muted">
          <MoreHint more={more}>{hint}</MoreHint>
        </span>
      )}
      {error && (
        <span id={eid} className="row-note field-error">
          {error}
        </span>
      )}
    </div>
  );
}

export function RowNum({ label, hint, more, ...p }: { label: ReactNode; hint?: ReactNode; more?: ReactNode } & Omit<NumInputProps, 'id' | 'onInvalidText' | 'compact'>) {
  const [err, setErr] = useState<string | undefined>(undefined);
  return (
    <RowField label={label} hint={hint} more={more} error={err}>
      {({ id, describedBy }) => <NumInput id={id} compact aria-describedby={describedBy} onInvalidText={setErr} {...p} />}
    </RowField>
  );
}

/**
 * A number with a slider under it, for a value that is tuned by feel between two ends (a threshold). The number field is
 * the row's labelled control and takes exact values; the slider moves in `step`s and both show the same value.
 */
export function RowRange({ label, sliderLabel, hint, more, value, onChange, min, max, step, decimals, disabled }: { label: ReactNode; /** Accessible name of the slider, e.g. "Confidence, slider". */ sliderLabel: string; hint?: ReactNode; more?: ReactNode; value: number; onChange: (n: number) => void; min: number; max: number; step: number; decimals?: number; disabled?: boolean }) {
  const [err, setErr] = useState<string | undefined>(undefined);
  const snap = (n: number) => (decimals != null ? Number(n.toFixed(decimals)) : n);
  return (
    <RowField
      label={label}
      hint={hint}
      more={more}
      error={err}
      below={<input type="range" className="row-range" aria-label={sliderLabel} min={min} max={max} step={step} value={Number.isFinite(value) ? value : min} disabled={disabled} onChange={(e) => onChange(snap(Number(e.target.value)))} />}
    >
      {({ id, describedBy }) => <NumInput id={id} compact aria-describedby={describedBy} onInvalidText={setErr} value={value} onChange={onChange} min={min} max={max} decimals={decimals} disabled={disabled} />}
    </RowField>
  );
}

export function RowSelect({ label, value, onChange, options, disabled, hint, more }: { label: ReactNode; value: string; onChange: (v: string) => void; options: { value: string; label: string }[]; disabled?: boolean; hint?: ReactNode; more?: ReactNode }) {
  return (
    <RowField label={label} hint={hint} more={more}>
      {({ id }) => (
        <select id={id} className="select compact" value={value} disabled={disabled} onChange={(e) => onChange(e.target.value)}>
          {options.map((o) => (
            <option key={o.value} value={o.value}>
              {o.label}
            </option>
          ))}
        </select>
      )}
    </RowField>
  );
}

export function RowCheck({ label, checked, onChange, disabled }: { label: ReactNode; checked: boolean; onChange: (v: boolean) => void; disabled?: boolean }) {
  return (
    <RowField label={label}>
      {({ id }) => (
        // The visible label is the row's <label htmlFor>; this one only enlarges the tap area to 44 px and adds no text.
        // eslint-disable-next-line jsx-a11y/label-has-associated-control
        <label className="hit">
          <input id={id} type="checkbox" checked={checked} disabled={disabled} onChange={(e) => onChange(e.target.checked)} />
        </label>
      )}
    </RowField>
  );
}

/**
 * An on/off switch row (role="switch") for a setting that deserves more weight than a checkbox. The state is
 * also spelled out ("On" / "Off") beside the control, so it never relies on position or colour alone.
 */
export function RowSwitch({ label, checked, onChange, disabled, hint, more, className = '' }: { label: ReactNode; checked: boolean; onChange: (v: boolean) => void; disabled?: boolean; hint?: ReactNode; more?: ReactNode; className?: string }) {
  const hid = useId();
  return (
    <RowField label={label} hint={hint ? <span id={hid}>{hint}</span> : undefined} more={more}>
      {({ id }) => (
        <span className={`switch-ctl ${className}`}>
          <span className="switch-state" aria-hidden="true">
            {checked ? 'On' : 'Off'}
          </span>
          {/* The visible label is the row's <label htmlFor>; this one only enlarges the tap area to 44 px and adds no text. */}
          {/* eslint-disable-next-line jsx-a11y/label-has-associated-control */}
          <label className="hit switch-hit">
            <input id={id} className="switch" type="checkbox" role="switch" checked={checked} disabled={disabled} aria-describedby={hint ? hid : undefined} onChange={(e) => onChange(e.target.checked)} />
          </label>
        </span>
      )}
    </RowField>
  );
}

export function RowText({ label, value, onChange, placeholder, error, hint, more }: { label: ReactNode; value: string; onChange: (v: string) => void; placeholder?: string; error?: string; hint?: ReactNode; more?: ReactNode }) {
  return (
    <RowField label={label} error={error} hint={hint} more={more} stacked>
      {({ id, describedBy }) => <input id={id} className="input mono" value={value} placeholder={placeholder} aria-invalid={error ? true : undefined} aria-describedby={describedBy} onChange={(e) => onChange(e.target.value)} />}
    </RowField>
  );
}

/**
 * Top line of an "Advanced" section: how many values differ from the defaults, and a way back to them.
 * Reset only changes the draft; it is saved (or discarded) like any other edit.
 */
export function DefaultsBar({ changed, total, onReset, what = 'values' }: { changed: number; total: number; onReset: () => void; what?: string }) {
  return (
    <div className="defaults-bar small">
      <span className="muted">{changed === 0 ? `All ${total} ${what} at their defaults.` : `${changed} of ${total} ${what} changed from the default.`}</span>
      {changed > 0 && (
        <button type="button" className="more-btn" onClick={onReset}>
          Reset to defaults
        </button>
      )}
    </div>
  );
}

/** "Advanced detection · 3 changed": the count is part of the label so a tuned section is visible while closed. */
export function changedLabel(label: string, changed: number): ReactNode {
  return (
    <>
      {label}
      {changed > 0 && (
        <>
          {' '}
          <span className="muted changed-count">· {changed} changed</span>
        </>
      )}
    </>
  );
}
