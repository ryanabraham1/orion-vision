import { useEffect, useState, type ReactNode } from 'react';
import { createPortal } from 'react-dom';
import { useOffline } from '../state/context';
import { Button } from './primitives';

/**
 * The one "unsaved changes" pattern, used by Cameras, Settings and Recordings. It sits at the bottom
 * of the viewport (sticky) while there is something to save, a save is running or a save failed.
 */
export function DirtyBar({
  dirty,
  saving = false,
  error,
  problem,
  onSave,
  onDiscard,
  label = 'Unsaved changes',
}: {
  dirty: boolean;
  saving?: boolean;
  /** Message of a failed save. */
  error?: string;
  /** Why saving is not possible yet (invalid field), shown instead of the default message. */
  problem?: ReactNode;
  onSave: () => void;
  onDiscard: () => void;
  label?: string;
}) {
  // The bar lives in a slot at the bottom of the page shell so it is sticky at the viewport edge on every page.
  const [slot, setSlot] = useState<HTMLElement | null>(null);
  useEffect(() => setSlot(document.getElementById('dirty-slot')), []);
  const offline = useOffline();
  if (!dirty && !error) return null;
  const bar = (
    <div className="dirty-bar" role="group" aria-label={label}>
      <div className="grow" role="status">
        {error ? (
          <span className="bad" role="alert">
            Could not save: {error}
          </span>
        ) : offline ? (
          'Disconnected from the coprocessor. Saving works again when it is back.'
        ) : problem ? (
          problem
        ) : (
          'You have unsaved changes.'
        )}
      </div>
      <Button onClick={onDiscard} disabled={saving}>
        Discard
      </Button>
      <Button variant="primary" onClick={onSave} busy={saving} disabled={!dirty || !!problem} needsDaemon>
        Save changes
      </Button>
    </div>
  );
  return slot ? createPortal(bar, slot) : bar;
}
