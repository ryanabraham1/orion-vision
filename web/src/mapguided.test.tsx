import { screen, waitFor, within } from '@testing-library/react';
import { afterEach, describe, expect, it, vi } from 'vitest';
import { setup } from './test/harness';
import { MockDaemon } from '../mock/daemon';

afterEach(() => vi.unstubAllGlobals());

const FRONT = 'usb-0:1.2';
const HASH = `#/cameras/${encodeURIComponent(FRONT)}`;
const putsTo = (d: MockDaemon, part: string) => d.calls.filter((c) => c.method === 'PUT' && c.path.includes(part));

describe('map-guided detection and weighted pose settings', () => {
  it('shows the map-guided line in the tracking readout', async () => {
    const { pump } = await setup({ hash: HASH, before: (d) => (d.trackingPin = 'tracked') });
    await pump(500);
    const card = await screen.findByRole('region', { name: 'Tag tracking status' });
    const row = within(card).getByText('Map-guided').closest('.kv') as HTMLElement;
    expect(row).not.toBeNull();
    expect(row.textContent).toMatch(/robot pose · \d+ predicted · \d+ followed · off by 1\.4 px/);
  });

  it('the Map-guided switch saves tracking.mapGuided, and weighted solve saves pose.weightedSolve', async () => {
    const { daemon, user } = await setup({ hash: HASH });
    const sw = await screen.findByRole('switch', { name: 'Map-guided' });
    expect(sw).toBeChecked();
    await user.click(sw);
    const ws = screen.getByRole('switch', { name: 'Weighted solve' });
    expect(ws).toBeChecked();
    await user.click(ws);
    await user.click(screen.getByRole('button', { name: 'Save changes' }));
    await waitFor(() => expect(putsTo(daemon, '/config')).toHaveLength(1));
    expect(putsTo(daemon, '/config')[0]!.body).toEqual({ tracking: { mapGuided: false }, pose: { weightedSolve: false } });
  });

  it('an older daemon without the fields shows neither switch', async () => {
    await setup({
      hash: HASH,
      before: (d) => {
        for (const c of d.cams) {
          delete c.config.tracking!.mapGuided;
          delete c.config.pose.weightedSolve;
        }
      },
    });
    await screen.findByLabelText('Max tag distance (m)');
    expect(screen.queryByRole('switch', { name: 'Map-guided' })).not.toBeInTheDocument();
    expect(screen.queryByRole('switch', { name: 'Weighted solve' })).not.toBeInTheDocument();
  });

  it('the overview pose card shows the uncertainty sent to the robot', async () => {
    const { pump } = await setup({ hash: '#/' });
    await pump(500);
    const card = (await screen.findByRole('heading', { name: 'Robot pose' })).closest('section')!;
    await waitFor(() => expect(card.querySelector('.pose-sd')?.textContent).toMatch(/±1\.2 cm x, ±1\.8 cm y, ±0\.5° heading \(from corner accuracy\)/));
  });
});

describe('map-trusted mode (experimental)', () => {
  it('is off by default, shown under Map-guided, and saves tracking.mapTrusted', async () => {
    const { daemon, user } = await setup({ hash: HASH });
    const sw = await screen.findByRole('switch', { name: 'Trust the map (experimental)' });
    expect(sw).not.toBeChecked();
    await user.click(sw);
    await user.click(screen.getByRole('button', { name: 'Save changes' }));
    await waitFor(() => expect(putsTo(daemon, '/config')).toHaveLength(1));
    expect(putsTo(daemon, '/config')[0]!.body).toEqual({ tracking: { mapTrusted: true } });
  });

  it('the readout line shows whether the last frame ran trusted', async () => {
    const { pump } = await setup({
      hash: HASH,
      before: (d) => {
        d.trackingPin = 'tracked';
        for (const c of d.cams) c.config.tracking!.mapTrusted = true;
      },
    });
    await pump(500);
    const card = await screen.findByRole('region', { name: 'Tag tracking status' });
    const row = within(card).getByText('Map-guided').closest('.kv') as HTMLElement;
    expect(row.textContent).toMatch(/· trusted/);
  });

  it('an older daemon without mapTrusted shows no switch', async () => {
    await setup({
      hash: HASH,
      before: (d) => {
        for (const c of d.cams) delete c.config.tracking!.mapTrusted;
      },
    });
    await screen.findByRole('switch', { name: 'Map-guided' });
    expect(screen.queryByRole('switch', { name: 'Trust the map (experimental)' })).not.toBeInTheDocument();
  });
});
