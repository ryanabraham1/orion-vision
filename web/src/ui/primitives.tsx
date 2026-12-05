import { useEffect, useId, useRef, useState, type ButtonHTMLAttributes, type KeyboardEvent, type InputHTMLAttributes, type ReactNode, type SelectHTMLAttributes } from 'react';
import { errorMessage } from '../api/client';
import { useOffline, useStale } from '../state/context';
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

/**
 * Neutral "Stale · last update 12 s ago" label that replaces status chips while the connection is down.
 * On very narrow phones CSS shows the shorter "Stale · 12 s ago" (data-short) instead, so the label never wraps onto a second line
 * (which would make the card taller the moment the connection drops).
 */
export function StaleTag() {
  const { text, agoS } = useStale();
  const short = agoS != null && agoS < 3600 ? text.replace('last update ', '') : undefined;
  return (
    <span className="status neutral stale-tag" role="status">
      <StatusDot tone="neutral" />
      <span className="st-full" data-short={short}>
        {text}
      </span>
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
  /** The action talks to the daemon: disabled while the connection is down. */
  needsDaemon?: boolean;
};

export const OFFLINE_HINT = 'Not available while disconnected from the coprocessor';

export function Button({ variant = 'secondary', size = 'md', busy, needsDaemon, className, children, disabled, type = 'button', title, ...rest }: BtnProps) {
  const offline = useOffline() && !!needsDaemon;
  const cls = ['btn', variant === 'primary' ? 'primary' : '', variant === 'danger' ? 'danger' : '', size === 'sm' ? 'small' : '', className ?? '']
    .filter(Boolean)
    .join(' ');
  return (
    <button type={type} className={cls} disabled={disabled || busy || offline} aria-busy={busy || undefined} title={offline ? OFFLINE_HINT : title} {...rest}>
      {busy && <span aria-hidden="true" className="spinner" />}
      {children}
    </button>
  );
}

/** A link styled as a button. `disabled` (or `needsDaemon` while offline) makes it inert: no href, aria-disabled, out of the tab order. */
export function LinkButton({ href, variant = 'secondary', children, disabled, needsDaemon, className = '', title, ...rest }: { href: string | undefined; variant?: 'primary' | 'secondary'; children: ReactNode; disabled?: boolean; needsDaemon?: boolean } & Omit<React.AnchorHTMLAttributes<HTMLAnchorElement>, 'href'>) {
  const offline = useOffline() && !!needsDaemon;
  const off = disabled || offline;
  return (
    <a href={off ? undefined : href} role={off ? 'link' : undefined} aria-disabled={off || undefined} title={offline ? OFFLINE_HINT : title} className={`btn ${variant === 'primary' ? 'primary' : ''} ${className}`.trim()} {...rest}>
      {children}
    </a>
  );
}

/**
 * `live` marks a card that shows data streamed from the daemon: while the connection is down its
 * content is dimmed (CSS, `.shell[data-stale]`) and `aside` is replaced by the neutral stale label.
 */
export function Card({ title, aside, children, className = '', flush = false, stack = false, live = false, ...rest }: { title?: ReactNode; aside?: ReactNode; children: ReactNode; className?: string; flush?: boolean; stack?: boolean; live?: boolean } & Omit<React.HTMLAttributes<HTMLElement>, 'title'>) {
  const offline = useOffline();
  const stale = live && offline;
  return (
    <section className={`card ${flush ? 'flush' : ''} ${stack ? 'stack' : ''} ${live ? 'live' : ''} ${className}`} data-stale={stale || undefined} {...rest}>
      {(title || aside || stale) && (
        <div className="card-head">
          {title && <h2>{title}</h2>}
          {stale ? <StaleTag /> : aside}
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
export function PageHead({ title, sub, children, primary, together = false }: { title: ReactNode; sub?: ReactNode; children?: ReactNode; primary?: ReactNode; /** On phones keep primary and secondary actions in one row below the title instead of splitting them. */ together?: boolean }) {
  return (
    <header className={`page-head ${together ? 'together' : ''}`}>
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
export function Disclosure({ label, closedLabel, openLabel, children, className = '', forceOpen = false, defaultOpen = false }: { label?: ReactNode; closedLabel?: ReactNode; openLabel?: ReactNode; children: ReactNode; className?: string; /** Stays open while true (a field inside needs attention). */ forceOpen?: boolean; defaultOpen?: boolean }) {
  const [open, setOpen] = useState(defaultOpen);
  // A field inside needs attention: open it and keep it open (a later click cannot hide the problem, and the section does not collapse mid-edit).
  if (forceOpen && !open) setOpen(true);
  const id = useId();
  return (
    <div className={`disclosure ${className}`}>
      <button type="button" className="disclosure-btn" aria-expanded={open} aria-controls={id} onClick={() => !forceOpen && setOpen(!open)}>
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

/**
 * A short hint with the full explanation one click away. Keeps every form row to one line of help by default;
 * the longer text is plain page text once opened (no hover-only tooltip, so it works on touch and with a screen reader).
 */
export function MoreHint({ children, more }: { children: ReactNode; more?: ReactNode }) {
  const [open, setOpen] = useState(false);
  if (!more) return <>{children}</>;
  return (
    <>
      {children}{' '}
      {open && <>{more} </>}
      <button type="button" className="more-btn" aria-expanded={open} onClick={() => setOpen(!open)}>
        {open ? 'Less' : 'More'}
      </button>
    </>
  );
}

export function Field({ label, hint, more, error, children, htmlFor }: { label: ReactNode; hint?: ReactNode; /** Longer help shown after "More". */ more?: ReactNode; error?: string; children: (ids: { id: string; describedBy?: string; invalid: boolean }) => ReactNode; htmlFor?: string }) {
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
        <span className="hint">
          <span id={hid}>{hint}</span>
          {more && (
            <>
              {' '}
              <MoreHint more={more}>{null}</MoreHint>
            </>
          )}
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

export function TextField({ label, hint, more, error, className = '', ...rest }: { label: ReactNode; hint?: ReactNode; more?: ReactNode; error?: string } & InputHTMLAttributes<HTMLInputElement>) {
  return (
    <Field label={label} hint={hint} more={more} error={error} htmlFor={rest.id}>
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

// ---------- tabs ----------

export type TabSpec<T extends string> = { id: T; label: ReactNode; /** A field on this tab needs attention (shown as a mark and in the accessible name). */ flagged?: boolean };

/**
 * WAI-ARIA tabs with automatic activation: arrow keys, Home and End move between tabs. Panels stay mounted
 * (hidden), so typed-but-unsaved text and validity survive a tab switch; a tab holding an invalid field is flagged.
 */
export function Tabs<T extends string>({ label, tabs, value, onChange, idBase }: { label: string; tabs: TabSpec<T>[]; value: T; onChange: (t: T) => void; idBase: string }) {
  const refs = useRef<Record<string, HTMLButtonElement | null>>({});
  const onKey = (e: KeyboardEvent<HTMLButtonElement>, i: number) => {
    let j: number | null = null;
    if (e.key === 'ArrowRight') j = (i + 1) % tabs.length;
    else if (e.key === 'ArrowLeft') j = (i - 1 + tabs.length) % tabs.length;
    else if (e.key === 'Home') j = 0;
    else if (e.key === 'End') j = tabs.length - 1;
    if (j === null) return;
    e.preventDefault();
    const t = tabs[j]!;
    onChange(t.id);
    refs.current[t.id]?.focus();
  };
  return (
    <div className="tabs" role="tablist" aria-label={label}>
      {tabs.map((t, i) => (
        <button
          key={t.id}
          ref={(el) => {
            refs.current[t.id] = el;
          }}
          type="button"
          role="tab"
          id={`${idBase}-tab-${t.id}`}
          aria-selected={t.id === value}
          aria-controls={`${idBase}-panel-${t.id}`}
          tabIndex={t.id === value ? 0 : -1}
          className="tab"
          onClick={() => onChange(t.id)}
          onKeyDown={(e) => onKey(e, i)}
        >
          {t.label}
          {t.flagged && (
            <>
              {' '}
              <span className="tab-flag">
                <span aria-hidden="true">!</span>
                <span className="sr-only">(needs attention)</span>
              </span>
            </>
          )}
        </button>
      ))}
    </div>
  );
}

export function TabPanel({ idBase, id, active, children, className = '' }: { idBase: string; id: string; active: boolean; children: ReactNode; className?: string }) {
  return (
    <div role="tabpanel" id={`${idBase}-panel-${id}`} aria-labelledby={`${idBase}-tab-${id}`} hidden={!active} className={`tab-panel ${className}`}>
      {children}
    </div>
  );
}

// ---------- segmented choice ----------

/**
 * One choice out of a few, shown side by side (native radios, so arrow keys and screen readers work as usual).
 * Only the selected option's description is shown, under the control.
 */
export function Segmented<T extends string>({ legend, name, options, value, onChange, describedBy, children }: { legend: ReactNode; name: string; options: { value: T; label: ReactNode; tag?: ReactNode }[]; value: T; onChange: (v: T) => void; describedBy?: string; /** Below the segments: usually the selected option's description. */ children?: ReactNode }) {
  return (
    <fieldset className="segmented" aria-describedby={describedBy}>
      <legend>{legend}</legend>
      <div className="seg-row">
        {options.map((o) => (
          <label key={o.value} className="seg" data-selected={o.value === value || undefined}>
            <input type="radio" name={name} value={o.value} checked={o.value === value} onChange={() => onChange(o.value)} />
            <span className="seg-t">{o.label}</span>
            {o.tag && (
              <>
                {' '}
                <span className="seg-tag">{o.tag}</span>
              </>
            )}
          </label>
        ))}
      </div>
      {children}
    </fieldset>
  );
}

// ---------- overflow menu ----------

export type MenuItem = { label: string; onSelect: () => void; danger?: boolean; needsDaemon?: boolean };

/** A "⋯" button with a short menu of rarely used actions (WAI-ARIA menu button: arrows, Escape, click outside). */
export function MenuButton({ label, items }: { label: string; items: MenuItem[] }) {
  const [open, setOpen] = useState(false);
  const offline = useOffline();
  const btn = useRef<HTMLButtonElement>(null);
  const menu = useRef<HTMLDivElement>(null);
  const id = useId();
  const enabled = () => Array.from(menu.current?.querySelectorAll<HTMLButtonElement>('[role="menuitem"]:not(:disabled)') ?? []);
  useEffect(() => {
    if (!open) return;
    enabled()[0]?.focus();
    const away = (e: MouseEvent) => {
      const t = e.target as Node;
      if (!menu.current?.contains(t) && !btn.current?.contains(t)) setOpen(false);
    };
    document.addEventListener('mousedown', away);
    return () => document.removeEventListener('mousedown', away);
  }, [open]);
  const close = (focus = true) => {
    setOpen(false);
    if (focus) btn.current?.focus();
  };
  const onKey = (e: KeyboardEvent<HTMLDivElement>) => {
    const list = enabled();
    const i = list.indexOf(document.activeElement as HTMLButtonElement);
    if (e.key === 'Escape') {
      e.preventDefault();
      close();
    } else if (e.key === 'ArrowDown' || e.key === 'ArrowUp') {
      e.preventDefault();
      if (!list.length) return;
      const j = e.key === 'ArrowDown' ? (i + 1) % list.length : (i - 1 + list.length) % list.length;
      list[j]!.focus();
    } else if (e.key === 'Tab') {
      close(false);
    }
  };
  return (
    <div className="menu-wrap">
      <button ref={btn} type="button" className="btn icon-btn" aria-label={label} aria-haspopup="menu" aria-expanded={open} aria-controls={open ? id : undefined} onClick={() => setOpen(!open)}>
        <span aria-hidden="true">⋯</span>
      </button>
      {open && (
        <div ref={menu} id={id} role="menu" aria-label={label} className="menu" tabIndex={-1} onKeyDown={onKey}>
          {items.map((it) => {
            const off = !!it.needsDaemon && offline;
            return (
              <button
                key={it.label}
                type="button"
                role="menuitem"
                className={`menu-item ${it.danger ? 'danger' : ''}`}
                disabled={off}
                title={off ? OFFLINE_HINT : undefined}
                onClick={() => {
                  close();
                  it.onSelect();
                }}
              >
                {it.label}
              </button>
            );
          })}
        </div>
      )}
    </div>
  );
}
