import { useEffect, useRef, useState } from 'react';
import { isDirty } from '../lib/guard';
import { useLive } from '../state/context';
import { Button } from './primitives';

/** Replaced in tests: jsdom cannot reload. */
export const page = { reload: () => window.location.reload() };

/**
 * The dashboard is part of oriond, so after an update the open page is the old one talking to a new daemon. Reloads by
 * itself, unless there are unsaved changes: then it says so and leaves the moment to the user.
 */
export function VersionReload() {
  const build = useLive((s) => (s.status ? `${s.status.version} ${s.status.gitSha}` : null));
  const version = useLive((s) => s.status?.version);
  const first = useRef<string | null>(null);
  const [outdated, setOutdated] = useState(false);
  useEffect(() => {
    if (!build) return;
    if (first.current === null) first.current = build;
    if (first.current === build) return setOutdated(false); // rolled back
    if (isDirty()) setOutdated(true);
    else page.reload();
  }, [build]);
  if (!outdated) return null;
  return (
    <div className="notice warn version-notice" role="alert">
      <div className="grow">
        <div className="title">Orion was updated to {version}</div>
        <div className="muted">This page is still the old version. Save or discard your changes, then reload.</div>
      </div>
      <Button size="sm" onClick={() => page.reload()}>
        Reload
      </Button>
    </div>
  );
}
