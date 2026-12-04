import { useEffect, useRef, type RefObject } from 'react';

const FOCUSABLE = 'button:not([disabled]), [href], input:not([disabled]), select:not([disabled]), textarea:not([disabled]), [tabindex]:not([tabindex="-1"])';

// The control the user last pressed. Dialogs opened from a file picker (Import) or after an async step find
// <body> as the active element; focus then goes back to this control instead of being lost.
let lastOpener: HTMLElement | null = null;
if (typeof document !== 'undefined') {
  const remember = (e: Event) => {
    const t = (e.target as Element | null)?.closest?.<HTMLElement>('button, a[href], [role="button"], summary');
    if (t && !t.closest('[role="dialog"], [role="alertdialog"]')) lastOpener = t;
  };
  document.addEventListener('click', remember, true);
  document.addEventListener('keydown', (e) => (e.key === 'Enter' || e.key === ' ') && remember(e), true);
}

/** Where focus returns when a dialog closes: the element that had focus, else the last pressed control, else the page. */
function focusReturnTarget(prev: HTMLElement | null): HTMLElement | null {
  const usable = (el: HTMLElement | null) => (el && el !== document.body && el.isConnected ? el : null);
  return usable(prev) ?? usable(lastOpener) ?? document.getElementById('main');
}

/**
 * While `active`: focus moves into `ref`, Tab is trapped inside it, Escape calls `onClose`, and
 * focus returns to the previously focused element when it stops. Shared by dialogs and the phone menu.
 */
export function useFocusTrap(ref: RefObject<HTMLElement | null>, active: boolean, onClose: () => void) {
  const closeRef = useRef(onClose);
  useEffect(() => {
    closeRef.current = onClose;
  });
  useEffect(() => {
    if (!active) return;
    const prev = focusReturnTarget(document.activeElement as HTMLElement | null);
    const root = ref.current;
    const first = root?.querySelector<HTMLElement>('[data-autofocus]') ?? root?.querySelector<HTMLElement>(FOCUSABLE);
    first?.focus();
    const onKey = (e: KeyboardEvent) => {
      if (e.key === 'Escape') {
        e.stopPropagation();
        closeRef.current();
      } else if (e.key === 'Tab' && root) {
        const items = [...root.querySelectorAll<HTMLElement>(FOCUSABLE)];
        if (items.length === 0) return;
        const a = items[0]!;
        const z = items[items.length - 1]!;
        if (e.shiftKey && document.activeElement === a) {
          e.preventDefault();
          z.focus();
        } else if (!e.shiftKey && document.activeElement === z) {
          e.preventDefault();
          a.focus();
        }
      }
    };
    document.addEventListener('keydown', onKey, true);
    return () => {
      document.removeEventListener('keydown', onKey, true);
      const back = prev?.isConnected ? prev : focusReturnTarget(null); // the opener may be gone (deleted row)
      back?.focus?.({ preventScroll: true });
    };
  }, [ref, active]);
}
