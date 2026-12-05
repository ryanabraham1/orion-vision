import { act, fireEvent, render, screen, waitFor, within } from '@testing-library/react';
import { afterEach, describe, expect, it, vi } from 'vitest';
import { fmtOffset } from './lib/format';
import { setup } from './test/harness';
import { CpuLoad, poseState } from './pages/Overview';
import type { CameraStatus } from './api/types';
import type { MockDaemon } from '../mock/daemon';

afterEach(() => vi.unstubAllGlobals());

const nb = (t: string) => t.replace(/\u00a0/g, ' ');
const FRONT = 'usb-0:1.2';
const callsTo = (d: MockDaemon, method: string, part: string) => d.calls.filter((c) => c.method === method && c.path.includes(part));

function media(matching: (q: string) => boolean) {
  vi.stubGlobal('matchMedia', (query: string) => ({ matches: matching(query), media: query, onchange: null, addEventListener() {}, removeEventListener() {}, addListener() {}, removeListener() {}, dispatchEvent: () => false }));
}

describe('advanced detection settings', () => {
  it('are closed by default, open on demand and keep the basics visible', async () => {
    const { user } = await setup({ hash: `#/cameras/${encodeURIComponent(FRONT)}?tab=detection` });
    await screen.findByLabelText('Tag size (mm)');
    expect(screen.getByLabelText('Only these tag IDs')).toBeInTheDocument();
    const toggle = screen.getByRole('button', { name: /Advanced detection/ });
    expect(toggle).toHaveAttribute('aria-expanded', 'false');
    for (const l of ['Max bit errors', 'Min margin', 'Min tag side (px)', 'Sharpening', 'Blur sigma', 'Detector threads']) expect(screen.queryByLabelText(l)).not.toBeInTheDocument();
    await user.click(toggle);
    expect(toggle).toHaveAttribute('aria-expanded', 'true');
    for (const l of ['Max bit errors', 'Min margin', 'Min tag side (px)', 'Sharpening', 'Blur sigma', 'Detector threads']) expect(screen.getByLabelText(l)).toBeInTheDocument();
    await user.click(toggle);
    expect(screen.queryByLabelText('Detector threads')).not.toBeInTheDocument();
  });

  it('saves a change made inside the disclosure', async () => {
    const { daemon, user } = await setup({ hash: `#/cameras/${encodeURIComponent(FRONT)}?tab=detection` });
    await user.click(await screen.findByRole('button', { name: /Advanced detection/ }));
    const bits = screen.getByLabelText('Max bit errors');
    await user.clear(bits);
    await user.type(bits, '2');
    await user.click(await screen.findByRole('button', { name: 'Save changes' }));
    await waitFor(() => expect(callsTo(daemon, 'PUT', '/config')).toHaveLength(1));
    expect(callsTo(daemon, 'PUT', '/config')[0]!.body).toEqual({ detector: { maxHamming: 2 } });
  });
});

describe('unsaved changes guard', () => {
  async function dirtySettings() {
    const ctx = await setup({ hash: '#/settings' });
    const team = await screen.findByLabelText('Team number');
    await ctx.user.clear(team);
    await ctx.user.type(team, '254');
    await screen.findByRole('group', { name: 'Unsaved settings' });
    return ctx;
  }

  it('asks before following a navigation link, and lets the user stay or leave', async () => {
    const { user } = await dirtySettings();
    await user.click(screen.getByRole('link', { name: 'Cameras' }));
    let dialog = screen.getByRole('alertdialog', { name: 'Leave without saving?' });
    expect(window.location.hash).toBe('#/settings');
    await user.click(within(dialog).getByRole('button', { name: 'Keep editing' }));
    expect(screen.queryByRole('alertdialog')).not.toBeInTheDocument();
    expect(screen.getByLabelText('Team number')).toHaveValue('254'); // edits are still there
    await user.click(screen.getByRole('link', { name: 'Cameras' }));
    dialog = screen.getByRole('alertdialog', { name: 'Leave without saving?' });
    await user.click(within(dialog).getByRole('button', { name: 'Discard and leave' }));
    await waitFor(() => expect(window.location.hash).toBe('#/cameras'));
    expect(await screen.findByRole('heading', { name: 'Camera setup' })).toBeInTheDocument();
  });

  it('does not ask when nothing changed', async () => {
    const { user } = await setup({ hash: '#/settings' });
    await screen.findByLabelText('Team number');
    await user.click(screen.getByRole('link', { name: 'Overview' }));
    expect(screen.queryByRole('alertdialog')).not.toBeInTheDocument();
    await waitFor(() => expect(window.location.hash).toBe('#/'));
  });

  it('holds back switching to another camera tile while camera edits are unsaved', async () => {
    const { user } = await setup({ hash: `#/cameras/${encodeURIComponent(FRONT)}` });
    const dist = await screen.findByLabelText('Max tag distance (m)');
    await user.clear(dist);
    await user.type(dist, '7.5');
    await user.click(screen.getByRole('button', { name: /^rear/ }));
    expect(screen.getByRole('alertdialog', { name: 'Leave without saving?' })).toBeInTheDocument();
    expect(window.location.hash).toBe(`#/cameras/${encodeURIComponent(FRONT)}`);
  });

  it('asks the browser before the tab closes, only while something is unsaved', async () => {
    const { user } = await setup({ hash: '#/settings' });
    const team = await screen.findByLabelText('Team number');
    const clean = new Event('beforeunload', { cancelable: true });
    window.dispatchEvent(clean);
    expect(clean.defaultPrevented).toBe(false);
    await user.clear(team);
    await user.type(team, '254');
    const dirty = new Event('beforeunload', { cancelable: true });
    window.dispatchEvent(dirty);
    expect(dirty.defaultPrevented).toBe(true);
  });

  it('uses the same bottom bar for the recording settings', async () => {
    const { user } = await setup({ hash: '#/recordings' });
    const limit = await screen.findByLabelText('Storage limit (GB)');
    expect(screen.queryByRole('group', { name: 'Unsaved recording settings' })).not.toBeInTheDocument();
    await user.clear(limit);
    await user.type(limit, '25');
    const bar = await screen.findByRole('group', { name: 'Unsaved recording settings' });
    expect(within(bar).getByRole('button', { name: 'Save changes' })).toBeEnabled();
    expect(within(bar).getByRole('button', { name: 'Discard' })).toBeEnabled();
    await user.click(screen.getByRole('link', { name: 'Settings' }));
    expect(screen.getByRole('alertdialog', { name: 'Leave without saving?' })).toBeInTheDocument();
  });
});

describe('recording indicator', () => {
  it('shows a REC pill on every page and a banner on the overview while recording', async () => {
    const { daemon, user, pump } = await setup();
    expect(screen.queryByRole('link', { name: /Recording in progress/ })).not.toBeInTheDocument();
    expect(screen.queryByRole('region', { name: 'Recording in progress' })).not.toBeInTheDocument();
    await user.click(await screen.findByRole('button', { name: 'Start recording' }));
    expect(daemon.recording.active).toBe(true);
    await pump(2000);
    const pill = await screen.findByRole('link', { name: /Recording in progress, 0:0\d/ });
    expect(pill).toHaveTextContent(/REC\s*0:0\d/);
    expect(pill).toHaveAttribute('href', '#/recordings');
    expect(screen.getByRole('region', { name: 'Recording in progress' })).toBeInTheDocument();
    // still there on another page
    await user.click(screen.getByRole('link', { name: 'Settings' }));
    expect(await screen.findByRole('link', { name: /Recording in progress/ })).toBeInTheDocument();
    await user.click(screen.getByRole('link', { name: 'Overview' }));
    await user.click(await screen.findByRole('button', { name: 'Stop recording' }));
    await waitFor(() => expect(screen.queryByRole('link', { name: /Recording in progress/ })).not.toBeInTheDocument());
    expect(screen.queryByRole('region', { name: 'Recording in progress' })).not.toBeInTheDocument();
  });
});

describe('confirmations for destructive actions', () => {
  it('asks before importing settings (it replaces them) and before discarding a calibration result', async () => {
    const { daemon, user } = await setup({ hash: '#/settings' });
    await screen.findByLabelText('Team number');
    const file = new File(['zip'], 'backup.zip', { type: 'application/zip' });
    await user.upload(screen.getByLabelText('Settings file to import'), file);
    const dialog = screen.getByRole('alertdialog', { name: 'Import settings?' });
    expect(dialog).toHaveTextContent('replaces the current settings');
    expect(callsTo(daemon, 'POST', '/system/import')).toHaveLength(0);
    await user.click(within(dialog).getByRole('button', { name: 'Cancel' }));
    expect(callsTo(daemon, 'POST', '/system/import')).toHaveLength(0);
  });

  it('asks before an imported calibration replaces one at the same resolution', async () => {
    const { daemon, user } = await setup({ hash: `#/calibration/${encodeURIComponent(FRONT)}` });
    await screen.findByRole('button', { name: 'Start calibration' });
    const cal = daemon.cams.find((c) => c.id === FRONT)!.calibrations[0]!;
    const file = new File([JSON.stringify(cal)], 'cal.json', { type: 'application/json' });
    await user.upload(screen.getByLabelText('Calibration file to import'), file);
    const dialog = await screen.findByRole('alertdialog', { name: /Replace the 1600 × 1200 calibration\?/ });
    expect(callsTo(daemon, 'PUT', '/calibrations')).toHaveLength(0);
    await user.click(within(dialog).getByRole('button', { name: 'Cancel' }));
    expect(callsTo(daemon, 'PUT', '/calibrations')).toHaveLength(0);
    await user.upload(screen.getByLabelText('Calibration file to import'), file);
    await user.click(within(await screen.findByRole('alertdialog')).getByRole('button', { name: 'Import and replace' }));
    await waitFor(() => expect(callsTo(daemon, 'PUT', '/calibrations')).toHaveLength(1));
  });

  it('asks before deleting a recording', async () => {
    const { daemon, user } = await setup({ hash: '#/recordings' });
    await user.click(await screen.findByRole('button', { name: 'Delete qm41' }));
    expect(screen.getByRole('alertdialog')).toBeInTheDocument();
    expect(callsTo(daemon, 'DELETE', '/recordings')).toHaveLength(0);
  });
});

describe('overview', () => {
  it('opens every camera card with a one-line pose state', async () => {
    await setup();
    for (const name of ['front', 'rear']) {
      const card = await screen.findByRole('region', { name: `Camera ${name}` });
      expect(within(card).getByLabelText('Pose state')).toHaveTextContent(/^(Pose valid|No pose: .+)$/);
      expect(['ok', 'warn', 'bad', 'neutral']).toContain(card.getAttribute('data-tone'));
    }
  });

  const base = { streaming: true, connected: true, poseValid: false, calibrated: true, tagsSeen: 2 } as CameraStatus;
  it('explains why there is no pose', () => {
    expect(poseState({ ...base, poseValid: true })).toEqual({ tone: 'ok', text: 'Pose valid' });
    expect(poseState({ ...base, calibrated: false })).toEqual({ tone: 'warn', text: 'No pose: not calibrated' });
    expect(poseState({ ...base, tagsSeen: 0 })).toEqual({ tone: 'neutral', text: 'No pose: no tags in view' });
    expect(poseState({ ...base, streaming: false })).toEqual({ tone: 'bad', text: 'No pose: camera not streaming' });
    expect(poseState({ ...base, streaming: false, connected: false }).text).toBe('No pose: camera disconnected');
  });

  it('summarises 16 cores as mean/max and lists them only on request', async () => {
    const load = Array.from({ length: 16 }, (_, i) => (i === 9 ? 1 : 0.1));
    const { user } = { user: (await import('@testing-library/user-event')).default.setup() };
    render(<CpuLoad load={load} freqMHz={[]} />);
    expect(screen.getByText('mean 16% · max 100%')).toBeInTheDocument();
    expect(screen.getByRole('meter', { name: 'Mean CPU load' })).toHaveAttribute('aria-valuenow', '16');
    expect(screen.queryByRole('meter', { name: 'Core 3 load' })).not.toBeInTheDocument();
    await user.click(screen.getByRole('button', { name: 'Show cores' }));
    expect(screen.getAllByRole('meter', { name: /^Core \d+ load$/ })).toHaveLength(16);
    expect(screen.getByRole('button', { name: 'Hide cores' })).toHaveAttribute('aria-expanded', 'true');
  });

  it('prints "Not throttled" as plain text and the clock offset readably', async () => {
    await setup();
    const row = (await screen.findByText('Throttling')).parentElement!;
    expect(within(row).getByText('Not throttled')).toBeInTheDocument();
    expect(row.querySelector('.ok, .warn, .bad, .status')).toBeNull();
    expect(screen.getAllByText(/^[+−]\d+\.\d{3} s$/).length).toBeGreaterThan(0);
  });

  it('formats clock offsets in the unit that reads best', () => {
    expect(nb(fmtOffset(1284019337))).toBe('+1284.019 s');
    expect(nb(fmtOffset(-12345))).toBe('−12.345 ms');
    expect(nb(fmtOffset(850))).toBe('+850 µs');
    expect(fmtOffset(null)).toBe('—');
  });
});

describe('phone layout', () => {
  it('opens the menu as a dialog over a scrim, traps focus, closes on Escape and returns focus', async () => {
    media((q) => q.includes('max-width: 899px'));
    const { user } = await setup();
    const button = screen.getByRole('button', { name: 'Menu' });
    expect(screen.queryByRole('dialog', { name: 'Menu' })).not.toBeInTheDocument();
    await user.click(button);
    const dialog = screen.getByRole('dialog', { name: 'Menu' });
    expect(button).toHaveAttribute('aria-expanded', 'true');
    expect(dialog).toContainElement(document.activeElement as HTMLElement);
    expect(document.querySelector('.sheet-scrim')).not.toBeNull();
    // Tab never leaves the sheet
    for (let i = 0; i < 12; i++) {
      await user.tab();
      expect(dialog).toContainElement(document.activeElement as HTMLElement);
    }
    await user.keyboard('{Escape}');
    expect(screen.queryByRole('dialog', { name: 'Menu' })).not.toBeInTheDocument();
    expect(button).toHaveFocus();
  });

  it('closes the menu when a destination is chosen or the scrim is tapped', async () => {
    media((q) => q.includes('max-width: 899px'));
    const { user } = await setup();
    await user.click(screen.getByRole('button', { name: 'Menu' }));
    await user.click(within(screen.getByRole('dialog', { name: 'Menu' })).getByRole('link', { name: 'Recordings' }));
    expect(screen.queryByRole('dialog', { name: 'Menu' })).not.toBeInTheDocument();
    await user.click(screen.getByRole('button', { name: 'Menu' }));
    fireEvent.click(document.querySelector('.sheet-scrim')!);
    expect(screen.queryByRole('dialog', { name: 'Menu' })).not.toBeInTheDocument();
  });

  it('lists recordings as stacked rows with their own actions on phones', async () => {
    media((q) => q.includes('max-width: 639px') || q.includes('max-width: 899px'));
    await setup({ hash: '#/recordings' });
    const list = await screen.findByRole('list', { name: 'Saved recordings' });
    expect(screen.queryByRole('table')).not.toBeInTheDocument();
    const rows = within(list).getAllByRole('listitem');
    expect(rows.length).toBeGreaterThan(3);
    expect(within(rows[0]!).getByRole('button', { name: /^Delete / })).toBeInTheDocument();
    expect(within(rows[0]!).getByRole('link', { name: /^Download / })).toBeInTheDocument();
    expect(within(rows[0]!).getByText(/Synced|No robot clock/)).toBeInTheDocument();
  });

  it('keeps the primary action in the title row and secondary actions apart', async () => {
    await setup({ hash: `#/cameras/${encodeURIComponent(FRONT)}` });
    const head = (await screen.findByRole('heading', { name: 'Camera setup' })).closest('header')!;
    expect(head.querySelector('.ph-primary')).toHaveTextContent('Calibrate');
    expect(head.querySelector('.ph-secondary')).toHaveTextContent('Snapshot');
  });
});

describe('connection loss', () => {
  it('shows the banner as soon as the browser reports the network is gone', async () => {
    const { es } = await setup();
    await screen.findByRole('region', { name: 'Camera front' });
    expect(screen.queryByText(/Disconnected from coprocessor/)).not.toBeInTheDocument();
    act(() => void window.dispatchEvent(new Event('offline')));
    expect(await screen.findByRole('alert')).toHaveTextContent('Disconnected from coprocessor');
    expect(es()).toBeDefined();
  });
});
