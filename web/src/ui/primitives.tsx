import { useId, useState, type ButtonHTMLAttributes, type InputHTMLAttributes, type ReactNode, type SelectHTMLAttributes } from 'react';
import { errorMessage } from '../api/client';
import { IconChevron } from './icons';

type Tone = 'ok' | 'warn' | 'bad' | 'rec' | 'neutral';

export function StatusDot({ tone }: { tone: Tone }) {
  return <span aria-hidden="true" className={`dot ${tone === 'neutral' ? '' : tone}`} />;
}

/** Colour is never the only signal: the label always says it too. */
export function Status({ tone, children }: { tone: Tone; children: ReactNode }) {
  return (
    <span className={`status ${tone}`}>
      <StatusDot tone={tone} />
      <span>{children}</span>
    </span>
  );
}

export function Spinner({ label }: { label?: string }) {
  return (
    <span role="status" aria-label={label ?? 'Loading'} className="spinner" />
  );
}

type BtnProps = ButtonHTMLAttributes<HTMLButtonElement> & {
  variant?: 'primary' | 'secondary' | 'danger';
  size?: 'md' | 'sm';
  busy?: boolean;
};

export function Button({ variant = 'secondary', size = 'md', busy, className, children, disabled, type = 'button', ...rest }: BtnProps) {
  const cls = ['btn', variant === 'primary' ? 'primary' : '', variant === 'danger' ? 'danger' : '', size === 'sm' ? 'small' : '', className ?? '']
    .filter(Boolean)
    .join(' ');
  return (
    <button type={type} className={cls} disabled={disabled || busy} aria-busy={busy || undefined} {...rest}>
      {busy && <span aria-hidden="true" className="spinner" />}
      {children}
    </button>
  );
}

export function LinkButton({ href, variant = 'secondary', children, ...rest }: { href: string; variant?: 'primary' | 'secondary'; children: ReactNode } & Omit<React.AnchorHTMLAttributes<HTMLAnchorElement>, 'href'>) {
  return (
    <a href={href} className={`btn ${variant === 'primary' ? 'primary' : ''}`} {...rest}>
      {children}
    </a>
  );
}

export function Card({ title, aside, children, className = '', flush = false, stack = false, ...rest }: { title?: ReactNode; aside?: ReactNode; children: ReactNode; className?: string; flush?: boolean; stack?: boolean } & Omit<React.HTMLAttributes<HTMLElement>, 'title'>) {
  return (
    <section className={`card ${flush ? 'flush' : ''} ${stack ? 'stack' : ''} ${className}`} {...rest}>
      {(title || aside) && (
        <div className="card-head">
          {title && <h2>{title}</h2>}
          {aside}
        </div>
      )}
      {children}
    </section>
  );
}

export function Kv({ k, children, ui }: { k: ReactNode; children: ReactNode; ui?: boolean }) {
  return (
    <div className="kv">
      <span>{k}</span>
      <span className={ui ? 'ui' : undefined}>{children}</span>
    </div>
  );
}

/**
 * Page title row. `primary` is the page's one main action: it stays in the title row on phones,
 * while `children` (secondary actions) drop to their own row below.
 */
export function PageHead({ title, sub, children, primary }: { title: ReactNode; sub?: ReactNode; children?: ReactNode; primary?: ReactNode }) {
  return (
    <header className="page-head">
      <div className="ph-title">
        <h1>{title}</h1>
        {sub && <div className="sub">{sub}</div>}
      </div>
      {(children || primary) && (
        <div className="page-actions">
          {children && <div className="ph-secondary">{children}</div>}
          {primary && <div className="ph-primary">{primary}</div>}
        </div>
      )}
    </header>
  );
}

/** Show/hide block with a real button (aria-expanded). Closed content is not rendered. */
export function Disclosure({ label, closedLabel, openLabel, children, className = '' }: { label?: ReactNode; closedLabel?: ReactNode; openLabel?: ReactNode; children: ReactNode; className?: string }) {
  const [open, setOpen] = useState(false);
  const id = useId();
  return (
    <div className={`disclosure ${className}`}>
      <button type="button" className="disclosure-btn" aria-expanded={open} aria-controls={id} onClick={() => setOpen((o) => !o)}>
        <IconChevron open={open} />
        <span>{open ? (openLabel ?? label) : (closedLabel ?? label)}</span>
      </button>
      {open && (
        <div id={id} className="disclosure-body">
          {children}
        </div>
      )}
    </div>
  );
}

export function Field({ label, hint, error, children, htmlFor }: { label: ReactNode; hint?: ReactNode; error?: string; children: (ids: { id: string; describedBy?: string; invalid: boolean }) => ReactNode; htmlFor?: string }) {
  const gen = useId();
  const id = htmlFor ?? gen;
  const hid = `${id}-hint`;
  const eid = `${id}-err`;
  const describedBy = [hint ? hid : '', error ? eid : ''].filter(Boolean).join(' ') || undefined;
  return (
    <div className="field">
      <label htmlFor={id}>{label}</label>
      {children({ id, describedBy, invalid: !!error })}
      {hint && !error && (
        <span id={hid} className="hint">
          {hint}
        </span>
      )}
      {error && (
        <span id={eid} className="field-error">
          {error}
        </span>
      )}
    </div>
  );
}

export function TextField({ label, hint, error, className = '', ...rest }: { label: ReactNode; hint?: ReactNode; error?: string } & InputHTMLAttributes<HTMLInputElement>) {
  return (
    <Field label={label} hint={hint} error={error} htmlFor={rest.id}>
      {({ id, describedBy, invalid }) => <input id={id} className={`input ${className}`} aria-describedby={describedBy} aria-invalid={invalid || undefined} {...rest} />}
    </Field>
  );
}

export function SelectField({ label, hint, error, children, ...rest }: { label: ReactNode; hint?: ReactNode; error?: string; children: ReactNode } & SelectHTMLAttributes<HTMLSelectElement>) {
  return (
    <Field label={label} hint={hint} error={error} htmlFor={rest.id}>
      {({ id, describedBy, invalid }) => (
        <select id={id} className="select" aria-describedby={describedBy} aria-invalid={invalid || undefined} {...rest}>
          {children}
        </select>
      )}
    </Field>
  );
}

export function CheckRow({ label, checked, onChange, disabled, hint }: { label: ReactNode; checked: boolean; onChange: (v: boolean) => void; disabled?: boolean; hint?: ReactNode }) {
  return (
    <div>
      <label className="check">
        <span>{label}</span>
        <input type="checkbox" checked={checked} disabled={disabled} onChange={(e) => onChange(e.target.checked)} />
      </label>
      {hint && <div className="small muted">{hint}</div>}
    </div>
  );
}

export function ErrorNotice({ error, title = 'Something went wrong', onRetry, retryLabel = 'Try again' }: { error: unknown; title?: string; onRetry?: () => void; retryLabel?: string }) {
  return (
    <div role="alert" className="notice error">
      <div className="grow">
        <div className="title">{title}</div>
        <div className="muted">{errorMessage(error)}</div>
      </div>
      {onRetry && (
        <Button size="sm" onClick={onRetry}>
          {retryLabel}
        </Button>
      )}
    </div>
  );
}

export function InlineError({ error }: { error: unknown }) {
  if (!error) return null;
  return (
    <div role="alert" className="field-error" style={{ fontSize: 13, lineHeight: '20px' }}>
      {errorMessage(error)}
    </div>
  );
}

export function Loading({ label = 'Loading…' }: { label?: string }) {
  return (
    <div className="empty" role="status" aria-live="polite" style={{ display: 'flex', gap: 12, justifyContent: 'center', alignItems: 'center' }}>
      <span aria-hidden="true" className="spinner" />
      <span>{label}</span>
    </div>
  );
}

export function Skeleton({ h = 20, w = '100%' }: { h?: number; w?: number | string }) {
  return <div aria-hidden="true" className="skeleton" style={{ height: h, width: w }} />;
}
