import { createContext, useCallback, useContext, useMemo, useState, type ReactNode } from 'react';
import { IconClose } from './icons';

type Toast = { id: number; kind: 'success' | 'error'; text: string };
type Notify = (kind: Toast['kind'], text: string) => void;

const Ctx = createContext<Notify>(() => {});
let seq = 0;

export function ToastProvider({ children }: { children: ReactNode }) {
  const [items, setItems] = useState<Toast[]>([]);
  const dismiss = useCallback((id: number) => setItems((l) => l.filter((t) => t.id !== id)), []);
  const notify = useCallback<Notify>(
    (kind, text) => {
      const id = ++seq;
      setItems((l) => [...l.slice(-3), { id, kind, text }]);
      setTimeout(() => dismiss(id), kind === 'error' ? 9000 : 4500);
    },
    [dismiss],
  );
  const value = useMemo(() => notify, [notify]);
  return (
    <Ctx.Provider value={value}>
      {children}
      <div className="toasts">
        {/* Both live regions exist from the start so screen readers announce later insertions. */}
        <div aria-live="polite" style={{ display: 'contents' }}>
          {items
            .filter((t) => t.kind === 'success')
            .map((t) => (
              <ToastView key={t.id} t={t} onClose={dismiss} />
            ))}
        </div>
        <div aria-live="assertive" style={{ display: 'contents' }}>
          {items
            .filter((t) => t.kind === 'error')
            .map((t) => (
              <ToastView key={t.id} t={t} onClose={dismiss} />
            ))}
        </div>
      </div>
    </Ctx.Provider>
  );
}

function ToastView({ t, onClose }: { t: Toast; onClose: (id: number) => void }) {
  return (
    <div className={`toast ${t.kind}`}>
      <span aria-hidden="true" className={`dot ${t.kind === 'error' ? 'bad' : 'ok'}`} style={{ marginTop: 6 }} />
      <span className="grow">{t.text}</span>
      <button type="button" className="icon-btn" style={{ width: 28, height: 28, margin: '-4px -6px -4px 0' }} aria-label="Dismiss" onClick={() => onClose(t.id)}>
        <IconClose />
      </button>
    </div>
  );
}

export function useToast(): Notify {
  return useContext(Ctx);
}
