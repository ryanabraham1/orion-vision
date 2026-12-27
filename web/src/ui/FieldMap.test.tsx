import { render, screen } from '@testing-library/react';
import { afterEach, expect, it, vi } from 'vitest';
import { api } from '../api/client';
import type { FieldLayout, RobotPose } from '../api/types';
import { FieldMap } from './FieldMap';

afterEach(() => vi.restoreAllMocks());

const zero = { x: 0, y: 0, z: 0, rollDeg: 0, pitchDeg: 0, yawDeg: 0 };

/** Where the robot is drawn, as a fraction of the field's drawn width and height. */
async function robotAt(layout: Partial<FieldLayout>, x: number, y: number) {
  vi.spyOn(api, 'field').mockResolvedValue({ name: 'f', builtin: true, fieldLengthM: 16, fieldWidthM: 8, tags: [{ id: 1, pose: zero }], ...layout });
  const { container, unmount } = render(<FieldMap layout={`f-${layout.origin}`} pose={{ ...zero, x, y } as RobotPose} />);
  await screen.findByText('Field map · f');
  const rect = container.querySelector('svg[role=img] rect')!;
  const n = (k: string) => Number(rect.getAttribute(k));
  const [, tx, ty] = container.querySelector('svg[role=img] g[transform]')!.getAttribute('transform')!.match(/translate\(([-\d.]+) ([-\d.]+)\)/)!;
  const ticks = [...container.querySelectorAll('.fm-ticks text')].map((t) => t.textContent!.trim());
  unmount();
  return { at: [(Number(tx) - n('x')) / n('width'), (Number(ty) - n('y')) / n('height')], ticks };
}

it('draws a corner-origin and a centre-origin layout on the field', async () => {
  const corner = await robotAt({ origin: 'blue-corner' }, 4, 2);
  expect(corner.at[0]).toBeCloseTo(0.25);
  expect(corner.at[1]).toBeCloseTo(0.75);
  expect(corner.ticks).toEqual(['0', '16.0 m', '8.0', '0']);
  const center = await robotAt({ origin: 'center' }, -4, -2);
  expect(center.at[0]).toBeCloseTo(0.25);
  expect(center.at[1]).toBeCloseTo(0.75);
  expect(center.ticks).toEqual(['-8.0', '8.0 m', '4.0', '-4.0']);
});
