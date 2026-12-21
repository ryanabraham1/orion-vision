import { screen, waitFor, within } from '@testing-library/react';
import { afterEach, describe, expect, it, vi } from 'vitest';
import { setup } from './test/harness';
import { MockDaemon } from '../mock/daemon';

afterEach(() => vi.unstubAllGlobals());

const FRONT = 'usb-0:1.2';
const HASH = `#/cameras/${encodeURIComponent(FRONT)}`;
const SPEED = `${HASH}?tab=speed`;
const STATS = `${HASH}?tab=stats`;
const putsTo = (d: MockDaemon, part: string) => d.calls.filter((c) => c.method === 'PUT' && c.path.includes(part));

describe('map-guided detection and weighted pose settings', () => {
  it('shows the map-guided line in the tracking readout', async () => {
    const { pump } = await setup({ hash: STATS, before: (d) => (d.trackingPin = 'tracked') });
    await pump(500);
    const card = await screen.findByRole('region', { name: 'Tag tracking status' });
    const row = within(card).getByText('Map-guided').closest('.kv') as HTMLElement;
    expect(row).not.toBeNull();
    expect(row.textContent).toMatch(/robot pose · \d+ predicted · \d+ followed · off by 1\.4 px/);
  });

  it('turning map-guided off saves tracking.mapGuided = false, and weighted solve saves pose.weightedSolve', async () => {
    const { daemon, user } = await setup({ hash: SPEED });
    expect(await screen.findByRole('switch', { name: 'Map-guided search' })).toBeChecked();
    await user.click(screen.getByRole('switch', { name: 'Map-guided search' }));
    expect(screen.getByRole('switch', { name: 'Tag tracking' })).toBeChecked();
    await user.click(screen.getByRole('tab', { name: 'Mounting & pose' }));
    const ws = screen.getByRole('switch', { name: 'Weighted solve' });
    expect(ws).toBeChecked();
    await user.click(ws);
    await user.click(screen.getByRole('button', { name: 'Save changes' }));
    await waitFor(() => expect(putsTo(daemon, '/config')).toHaveLength(1));
    expect(putsTo(daemon, '/config')[0]!.body).toEqual({ tracking: { mapGuided: false }, pose: { weightedSolve: false } });
  });

  it('an older daemon without the fields offers no map modes and no weighted solve', async () => {
    const { user } = await setup({
      hash: SPEED,
      before: (d) => {
        for (const c of d.cams) {
          delete c.config.tracking!.mapGuided;
          delete c.config.pose.weightedSolve;
        }
      },
    });
    expect(await screen.findByRole('switch', { name: 'Tag tracking' })).toBeChecked();
    expect(screen.queryByRole('switch', { name: 'Map-guided search' })).not.toBeInTheDocument();
    expect(screen.queryByRole('switch', { name: /^Map-trusted/ })).not.toBeInTheDocument();
    await user.click(screen.getByRole('tab', { name: 'Mounting & pose' }));
    expect(screen.getByLabelText('Max tag distance (m)')).toBeInTheDocument();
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
  it('is off by default, marked experimental, and saves tracking.mapTrusted', async () => {
    const { daemon, user } = await setup({ hash: SPEED });
    const trusted = await screen.findByRole('switch', { name: 'Map-trusted search Experimental' });
    expect(trusted).not.toBeChecked();
    expect(screen.getByText(/Leave off for competition/)).toBeInTheDocument();
    await user.click(trusted);
    await user.click(screen.getByRole('button', { name: 'Save changes' }));
    await waitFor(() => expect(putsTo(daemon, '/config')).toHaveLength(1));
    expect(putsTo(daemon, '/config')[0]!.body).toEqual({ tracking: { mapTrusted: true } });
  });

  it('needs map-guided: turning that off turns map-trusted off with it', async () => {
    const { daemon, user } = await setup({ hash: SPEED, before: (d) => (d.cams[0]!.config.tracking!.mapTrusted = true) });
    const trusted = () => screen.getByRole('switch', { name: /^Map-trusted search/ });
    expect(await screen.findByRole('switch', { name: /^Map-trusted search/ })).toBeChecked();
    await user.click(screen.getByRole('switch', { name: 'Map-guided search' }));
    expect(trusted()).not.toBeChecked();
    expect(trusted()).toBeDisabled();
    expect(screen.getByText('Needs map-guided search.')).toBeInTheDocument();
    await user.click(screen.getByRole('button', { name: 'Save changes' }));
    await waitFor(() => expect(putsTo(daemon, '/config')).toHaveLength(1));
    expect(putsTo(daemon, '/config')[0]!.body).toEqual({ tracking: { mapGuided: false, mapTrusted: false } });
    // back on: map-trusted stays off until it is asked for again
    await user.click(screen.getByRole('switch', { name: 'Map-guided search' }));
    expect(trusted()).toBeEnabled();
    expect(trusted()).not.toBeChecked();
  });

  it('the readout line shows whether the last frame ran trusted', async () => {
    const { pump } = await setup({
      hash: STATS,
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

  it('an older daemon without mapTrusted does not offer it', async () => {
    await setup({
      hash: SPEED,
      before: (d) => {
        for (const c of d.cams) delete c.config.tracking!.mapTrusted;
      },
    });
    await screen.findByRole('switch', { name: 'Map-guided search' });
    expect(screen.queryByRole('switch', { name: /^Map-trusted/ })).not.toBeInTheDocument();
  });

  it('warns on the Overview camera card while a camera is set to map-trusted', async () => {
    await setup({ hash: '#/', before: (d) => (d.cams[0]!.config.tracking!.mapTrusted = true) });
    expect(await screen.findByText('Map-trusted (experimental)')).toBeInTheDocument();
  });

  it('shows no such warning by default', async () => {
    await setup({ hash: '#/' });
    await screen.findAllByText('Calibrated');
    expect(screen.queryByText('Map-trusted (experimental)')).not.toBeInTheDocument();
  });
});
