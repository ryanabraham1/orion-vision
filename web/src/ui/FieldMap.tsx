import { useEffect, useRef, useState } from 'react';
import { api } from '../api/client';
import type { RobotPose } from '../api/types';
import { useAsync } from '../lib/hooks';

const PAD = { l: 38, r: 14, t: 34, b: 26 };

/** Top-down field with the AprilTags and the robot (position + heading), drawn in screen pixels so marker sizes stay fixed. */
export function FieldMap({ layout, pose }: { layout: string | undefined; pose: RobotPose | null }) {
  const { data, error, reload } = useAsync((signal) => (layout ? api.field(layout, { signal }) : Promise.resolve(undefined)), `field:${layout ?? ''}`);
  useEffect(() => {
    if (error) {
      const t = setTimeout(reload, 15_000);
      return () => clearTimeout(t);
    }
  }, [error, reload]);
  const box = useRef<HTMLDivElement>(null);
  const [size, setSize] = useState({ w: 320, h: 200 });
  useEffect(() => {
    const el = box.current;
    if (!el || typeof ResizeObserver === 'undefined') return;
    const ro = new ResizeObserver(([e]) => {
      if (!e) return;
      setSize({ w: Math.max(160, Math.round(e.contentRect.width)), h: Math.max(120, Math.round(e.contentRect.height)) });
    });
    ro.observe(el);
    return () => ro.disconnect();
  }, []);

  const L = data?.fieldLengthM ?? 16.54;
  const W = data?.fieldWidthM ?? 8.21;
  const aw = size.w - PAD.l - PAD.r;
  const ah = size.h - PAD.t - PAD.b;
  const s = Math.min(aw / L, ah / W);
  const fw = L * s;
  const fh = W * s;
  const ox = PAD.l + (aw - fw) / 2;
  const oy = PAD.t + (ah - fh) / 2;
  // Lowest coordinates on the field: zero, or minus half the field when the centre is the origin.
  const x0 = data?.origin === 'center' ? -L / 2 : 0;
  const y0 = data?.origin === 'center' ? -W / 2 : 0;
  const px = (x: number) => ox + (x - x0) * s;
  const py = (y: number) => oy + (W - (y - y0)) * s;
  const label = pose ? `Robot at x ${pose.x.toFixed(2)} metres, y ${pose.y.toFixed(2)} metres, heading ${pose.yawDeg.toFixed(0)} degrees` : 'Field map, no robot pose';
  return (
    <div className="fm-root">
      <div ref={box} className="fieldmap">
        <span className="label">{data ? `Field map · ${data.name}` : 'Field map'}</span>
        <svg viewBox={`0 0 ${size.w} ${size.h}`} width={size.w} height={size.h} role="img" aria-label={label}>
          <rect x={ox} y={oy} width={fw} height={fh} fill="var(--surface)" stroke="var(--border)" strokeWidth="1" />
          {data?.tags.map((t) => (
            <circle key={t.id} cx={px(t.pose.x)} cy={py(t.pose.y)} r="2.5" fill="var(--text-2)" />
          ))}
          {/* edge labels: the field is L m long (bottom edge) and W m wide (left edge) */}
          <g className="fm-ticks" fill="var(--text-2)" fontSize="12" fontFamily="var(--font-mono)">
            <text x={ox} y={oy + fh + 16} textAnchor="start">
              {x0 ? x0.toFixed(1) : 0}
            </text>
            <text x={ox + fw} y={oy + fh + 16} textAnchor="end">
              {(x0 + L).toFixed(1)} m
            </text>
            <text x={ox - 8} y={oy + 14} textAnchor="end">
              {(y0 + W).toFixed(1)}
            </text>
            <text x={ox - 8} y={oy + fh - 2} textAnchor="end">
              {y0 ? y0.toFixed(1) : 0}
            </text>
          </g>
          {pose && (
            <g transform={`translate(${px(pose.x)} ${py(pose.y)}) rotate(${-pose.yawDeg})`}>
              <path d="M0 0 L19 0" stroke="var(--text)" strokeWidth="3" strokeLinecap="round" />
              <path d="M17 -5.5 L26 0 L17 5.5 Z" fill="var(--text)" stroke="var(--text)" strokeWidth="1" strokeLinejoin="round" />
              <circle r="6" fill="var(--text)" stroke="var(--surface)" strokeWidth="2" />
            </g>
          )}
        </svg>
      </div>
      <div className="fm-legend small muted" aria-hidden="true">
        <span>
          <svg width="22" height="14" viewBox="0 0 22 14">
            <path d="M6 7 L14 7" stroke="var(--text)" strokeWidth="2.5" strokeLinecap="round" />
            <path d="M13 3 L21 7 L13 11 Z" fill="var(--text)" />
            <circle cx="6" cy="7" r="4.5" fill="var(--text)" />
          </svg>
          Robot, arrow = heading
        </span>
        <span>
          <svg width="10" height="14" viewBox="0 0 10 14">
            <circle cx="5" cy="7" r="2.5" fill="var(--text-2)" />
          </svg>
          AprilTag
        </span>
      </div>
    </div>
  );
}
