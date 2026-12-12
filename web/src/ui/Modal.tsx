import { useRef, type ReactNode } from 'react';
import { useFocusTrap } from '../lib/focus';
import { Button } from './primitives';

/** Accessible modal: focus moves in, Tab is trapped, Escape closes, focus returns on close. */
export function Modal({ title, children, onClose, role = 'dialog', form = false }: { title: string; children: ReactNode; onClose: () => void; role?: 'dialog' | 'alertdialog'; /** A dialog with fields to fill in: wider, scrolls when taller than the window, and a click beside it does not throw the typed text away. */ form?: boolean }) {
  const ref = useRef<HTMLDivElement>(null);
  useFocusTrap(ref, true, onClose);
  return (
    <div className="scrim" role="presentation" onMouseDown={(e) => !form && e.target === e.currentTarget && onClose()}>
      <div ref={ref} className={`modal ${form ? 'form' : ''}`} role={role} aria-modal="true" aria-label={title}>
        <h2>{title}</h2>
        {children}
      </div>
    </div>
  );
}

export function ConfirmDialog({ title, body, confirmLabel, cancelLabel = 'Cancel', onConfirm, onCancel, destructive = false, busy = false, error, local = false }: { title: string; body: ReactNode; confirmLabel: string; cancelLabel?: string; onConfirm: () => void; onCancel: () => void; destructive?: boolean; busy?: boolean; error?: string; /** The confirmed action does not talk to the daemon (e.g. leaving the page). */ local?: boolean }) {
  return (
    <Modal title={title} onClose={onCancel} role="alertdialog">
      <div className="muted">{body}</div>
      {error && (
        <div role="alert" className="field-error" style={{ fontSize: 13, lineHeight: '20px' }}>
          {error}
        </div>
      )}
      <div className="actions">
        <Button data-autofocus onClick={onCancel}>
          {cancelLabel}
        </Button>
        <Button variant={destructive ? 'danger' : 'primary'} className={destructive ? 'solid' : ''} busy={busy} needsDaemon={!local} onClick={onConfirm}>
          {confirmLabel}
        </Button>
      </div>
    </Modal>
  );
}
