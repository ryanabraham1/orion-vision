import { useEffect } from 'react';
import { api } from '../api/client';
import type { RobotPose } from '../api/types';
import { useAsync } from '../lib/hooks';

/** Top-down field with the tag positions and the robot (position + heading). */
export function FieldMap({ layout, pose }: { layout: string | undefined; pose: RobotPose | null }) {
  const { data, error, reload } = useAsync((signal) => (layout ? api.field(layout, { signal }) : Promise.resolve(undefined)), `field:${layout ?? ''}`);
  useEffect(() => {
    if (error) {
      const t = setTimeout(reload, 15_000);
      return () => clearTimeout(t);
    }
  }, [error, reload]);
  const L = data?.fieldLengthM ?? 16.54;
  const W = data?.fieldWidthM ?? 8.21;
  const pad = 0.5;
  const heading = pose ? (pose.yawDeg * Math.PI) / 180 : 0;
  return (
    <div className="fieldmap">
      <span className="label">{data ? `Field map · ${data.name}` : 'Field map'}</span>
      <svg viewBox={`${-pad} ${-pad} ${L + 2 * pad} ${W + 2 * pad}`} preserveAspectRatio="xMidYMid meet" role="img" aria-label={pose ? `Robot at x ${pose.x.toFixed(2)} metres, y ${pose.y.toFixed(2)} metres` : 'Field map, no robot pose'}>
        <g transform={`translate(0 ${W}) scale(1 -1)`}>
          <rect x="0" y="0" width={L} height={W} fill="none" stroke="var(--border)" strokeWidth="0.06" />
          {data?.tags.map((t) => (
            <circle key={t.id} cx={t.pose.x} cy={t.pose.y} r="0.16" fill="var(--text-2)" opacity="0.7" />
          ))}
          {pose && (
            <g transform={`translate(${pose.x} ${pose.y}) rotate(${(heading * 180) / Math.PI})`}>
              <circle r="0.32" fill="var(--text)" />
              <path d="M0.2 0 L0.9 0" stroke="var(--text)" strokeWidth="0.12" strokeLinecap="round" />
            </g>
          )}
        </g>
      </svg>
    </div>
  );
}
