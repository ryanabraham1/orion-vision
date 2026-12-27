import { act, fireEvent, screen, waitFor, within } from '@testing-library/react';
import { afterEach, describe, expect, it, vi } from 'vitest';
import { CandidateList, ntAddressForTeam } from './pages/Settings';
import { isNewCamera } from './pages/Cameras';
import { parseHash } from './lib/route';
import { setup } from './test/harness';
import type { MockDaemon } from '../mock/daemon';
import type { CalibrationSession, NtCandidate } from './api/types';

afterEach(() => vi.unstubAllGlobals());

const FRONT = 'usb-0:1.2';
const calls = (d: MockDaemon, method: string, part: string) => d.calls.filter((c) => c.method === method && c.path.includes(part));

describe('address', () => {
  it('opens a page from an address with a bare or cut-off "%"', () => {
    expect(parseHash('#/cameras/a%20b')).toEqual({ page: 'cameras', id: 'a b' });
    expect(parseHash('#/cameras/100%')).toEqual({ page: 'cameras', id: '100%' });
  });
});

describe('first load focus', () => {
  it('leaves focus on the page body so the first Tab reaches the skip link, then the sidebar', async () => {
    const { user } = await setup();
    await screen.findByRole('region', { name: 'Camera front' });
    expect(document.activeElement).toBe(document.body);
    await user.tab();
    expect(document.activeElement).toBe(screen.getByRole('link', { name: 'Skip to content' }));
    await user.tab();
    expect(document.querySelector('aside')!.contains(document.activeElement)).toBe(true); // the sidebar comes next
  });

  it('moves focus to the main region only when the route changes', async () => {
    await setup();
    await screen.findByRole('region', { name: 'Camera front' });
    expect(document.activeElement).not.toBe(screen.getByRole('main'));
    act(() => {
      window.location.hash = '#/recordings';
      window.dispatchEvent(new HashChangeEvent('hashchange'));
    });
    await screen.findByText('Saved recordings');
    expect(document.activeElement).toBe(screen.getByRole('main'));
  });
});

describe('dialog labels say what they do', () => {
  async function collecting() {
    const ctx = await setup({ hash: `#/calibration/${encodeURIComponent(FRONT)}` });
    await ctx.user.click(await screen.findByRole('button', { name: 'Start calibration' }));
    await screen.findByRole('button', { name: /^Solve with/ });
    return ctx;
  }

  it('cancelling a calibration offers "Keep capturing" (default focus) and "Discard views"', async () => {
    const { user, daemon } = await collecting();
    await user.click(screen.getByRole('button', { name: 'Cancel' }));
    const dlg = screen.getByRole('alertdialog', { name: 'Cancel calibration?' });
    const keep = within(dlg).getByRole('button', { name: 'Keep capturing' });
    expect(keep).toHaveFocus();
    expect(within(dlg).getByRole('button', { name: 'Discard views' })).toBeInTheDocument();
    expect(within(dlg).queryByRole('button', { name: 'Cancel' })).not.toBeInTheDocument();
    expect(within(dlg).queryByRole('button', { name: 'Cancel calibration' })).not.toBeInTheDocument();
    await user.click(keep);
    expect(screen.queryByRole('alertdialog')).not.toBeInTheDocument();
    expect(daemon.cams.find((c) => c.id === FRONT)!.session).not.toBeNull();
  });

  it('the solved result offers "Keep result" and "Discard result"', async () => {
    const { user, daemon, pump } = await collecting();
    const cam = daemon.cams.find((c) => c.id === FRONT)!;
    const add = (daemon as unknown as { addCapture: (s: CalibrationSession, i: number) => void }).addCapture.bind(daemon);
    for (let i = 0; i < 8; i++) add(cam.session!, i * 9);
    await pump(200);
    await user.click(await screen.findByRole('button', { name: /^Solve with/ }));
    await pump(100);
    await pump(2500);
    await screen.findByRole('button', { name: 'Accept and save' });
    await user.click(screen.getByRole('button', { name: /^Discard$/ }));
    const dlg = screen.getByRole('alertdialog');
    expect(within(dlg).getByRole('button', { name: 'Keep result' })).toHaveFocus();
    expect(within(dlg).getByRole('button', { name: 'Discard result' })).toBeInTheDocument();
  });

  it('returns focus to the Import button after the file picker and the confirmation', async () => {
    const { user } = await setup({ hash: '#/settings?tab=device' });
    const importBtn = await screen.findByRole('button', { name: 'Import' });
    await user.click(importBtn);
    importBtn.blur(); // a native file picker leaves <body> focused
    const input = screen.getByLabelText('Settings file to import');
    fireEvent.change(input, { target: { files: [new File(['PK'], 'cfg.zip', { type: 'application/zip' })] } });
    const dlg = await screen.findByRole('alertdialog', { name: 'Import settings?' });
    await user.click(within(dlg).getByRole('button', { name: 'Cancel' }));
    expect(importBtn).toHaveFocus();
  });
});

describe('automatic capture is live', () => {
  it('toggles on the daemon mid-session and says so in text', async () => {
    const { user, daemon } = await setup({ hash: `#/calibration/${encodeURIComponent(FRONT)}` });
    await user.click(await screen.findByRole('button', { name: 'Start calibration' }));
    await screen.findByRole('button', { name: /^Solve with/ });
    const box = screen.getByRole('checkbox', { name: 'Capture automatically when steady' });
    expect(box).toBeEnabled();
    expect(box).toBeChecked();
    expect(screen.getByText('Automatic capture is on for this session.')).toBeInTheDocument();
    await user.click(box);
    await waitFor(() => expect(calls(daemon, 'PUT', '/calibration/session')).toHaveLength(1));
    expect(calls(daemon, 'PUT', '/calibration/session')[0]!.body).toEqual({ autoCapture: false });
    expect(await screen.findByText('Automatic capture is off for this session.')).toBeInTheDocument();
    expect(screen.getByRole('checkbox', { name: 'Capture automatically when steady' })).not.toBeChecked();
    expect(daemon.cams.find((c) => c.id === FRONT)!.session!.autoCapture).toBe(false);
  });

  it('reports a refusal from the daemon and keeps the old value', async () => {
    const { user, daemon } = await setup({ hash: `#/calibration/${encodeURIComponent(FRONT)}` });
    await user.click(await screen.findByRole('button', { name: 'Start calibration' }));
    await screen.findByRole('button', { name: /^Solve with/ });
    daemon.faults.push({ match: '/calibration/session', method: 'PUT', once: true, res: { status: 409, json: { error: { code: 'not_collecting', message: 'the session is no longer collecting views' } } } });
    await user.click(screen.getByRole('checkbox', { name: 'Capture automatically when steady' }));
    expect((await screen.findAllByText('the session is no longer collecting views')).length).toBeGreaterThan(0);
    expect(screen.getByRole('checkbox', { name: 'Capture automatically when steady' })).toBeChecked();
  });
});

describe('robot connection (discovery, candidates)', () => {
  it('lists every candidate with a text state and the last error, and the connected address', async () => {
    const { user } = await setup({ hash: '#/settings' });
    const card = (await screen.findByRole('heading', { name: 'Robot connection' })).closest('section')!;
    // folded away while connected
    expect(within(card).queryByRole('list', { name: 'Robot addresses tried' })).not.toBeInTheDocument();
    await user.click(within(card).getByRole('button', { name: '9 addresses tried' }));
    expect(within(card).getByText('Connected address').nextElementSibling).toHaveTextContent('10.32.56.2:5810');
    expect(within(card).getByText('Found by').nextElementSibling).toHaveTextContent('Team number 3256');
    const list = within(card).getByRole('list', { name: 'Robot addresses tried' });
    const rows = within(list).getAllByRole('listitem');
    expect(rows).toHaveLength(9);
    expect(rows[0]).toHaveTextContent('10.32.56.2');
    expect(rows[0]).toHaveTextContent('Connected');
    expect(rows[1]).toHaveTextContent('172.22.11.2');
    expect(rows[1]).toHaveTextContent('Not connected');
    expect(rows[1]).toHaveTextContent(/timed out|resolving|refused|resolve/);
    expect(rows[2]).toHaveTextContent('roboRIO-3256-FRC.local');
  });

  it('shows the connected address in the sidebar status', async () => {
    await setup({ hash: '#/' });
    const side = await screen.findByRole('group', { name: 'Robot and clock status' });
    await waitFor(() => expect(side).toHaveTextContent('10.32.56.2:5810'));
  });

  it('says why nothing is connected when the robot is off', async () => {
    const { daemon, pump } = await setup({ hash: '#/settings', before: (d) => (d.robotUp = false) });
    const card = (await screen.findByRole('heading', { name: 'Robot connection' })).closest('section')!;
    expect(within(card).getAllByText('Not connected').length).toBeGreaterThan(2);
    expect(within(card).queryByText('Connected')).not.toBeInTheDocument();
    daemon.robotUp = true;
    await pump(500);
    await waitFor(() => expect(within(card).getAllByText('Connected').length).toBeGreaterThan(0));
  });

  it('renders a bare list for older daemons without candidates', () => {
    const none: NtCandidate[] = [];
    expect(CandidateList({ candidates: none })).toBeTruthy();
  });

  it('derives the address from the team number without leading zeros and validates 1..25599', async () => {
    expect(ntAddressForTeam(254)).toBe('10.2.54.2');
    expect(ntAddressForTeam(3256)).toBe('10.32.56.2');
    expect(ntAddressForTeam(5)).toBe('10.0.5.2');
    expect(ntAddressForTeam(25599)).toBe('10.255.99.2');
    const { user } = await setup({ hash: '#/settings' });
    const team = await screen.findByLabelText('Team number');
    await user.clear(team);
    await user.type(team, '254');
    expect(screen.getByText('Robot address: 10.2.54.2')).toBeInTheDocument();
    await user.clear(team);
    await user.type(team, '25600');
    expect(screen.getByText('Enter a team number from 1 to 25599, or leave empty')).toBeInTheDocument();
    expect(screen.getByRole('button', { name: 'Save changes' })).toBeDisabled();
    await user.clear(team);
    await user.type(team, '0');
    expect(screen.getByText('Enter a team number from 1 to 25599, or leave empty')).toBeInTheDocument();
  });

  it("shows the daemon's 400 for the robot address under the field and says the address overrides the team", async () => {
    const { user, daemon } = await setup({ hash: '#/settings' });
    expect(await screen.findByText(/Overrides the team number/)).toBeInTheDocument();
    const addr = screen.getByLabelText('Robot address');
    await user.type(addr, '10.300.1.2');
    await user.click(await screen.findByRole('button', { name: 'Save changes' }));
    const msg = await screen.findByText(/ntServer: "10\.300\.1\.2" is not a valid IPv4 address/);
    expect(msg).toHaveClass('field-error');
    expect(addr).toHaveAttribute('aria-invalid', 'true');
    expect(daemon.settings.ntServer).toBeNull();
    expect(screen.getByRole('button', { name: 'Save changes' })).toBeDisabled(); // same text, same refusal
    await user.clear(addr);
    await user.type(addr, '10.2.54.2');
    expect(screen.queryByText(/not a valid IPv4/)).not.toBeInTheDocument();
    await user.click(screen.getByRole('button', { name: 'Save changes' }));
    await waitFor(() => expect(daemon.settings.ntServer).toBe('10.2.54.2'));
  });

  it('accepts a bracketed IPv6 robot address, as the help text says', async () => {
    const { user, daemon } = await setup({ hash: '#/settings' });
    const addr = await screen.findByLabelText('Robot address');
    await user.type(addr, '[[fd00::2]:5811'); // "[[" types one bracket
    expect(addr).toHaveValue('[fd00::2]:5811');
    await user.click(await screen.findByRole('button', { name: 'Save changes' }));
    await waitFor(() => expect(daemon.settings.ntServer).toBe('[fd00::2]:5811'));
  });
});

describe('system info on Settings and Overview', () => {
  it('shows device model, addresses and link on Settings', async () => {
    await setup({ hash: '#/settings' });
    expect(await screen.findByText('Orange Pi 5')).toBeInTheDocument();
    expect(screen.getByText('eth0 address').nextElementSibling).toHaveTextContent('10.32.56.11/24');
    expect(screen.getByText('eth0 link').nextElementSibling).toHaveTextContent('Up, 1 Gbit/s');
    expect(screen.getByText('eth0 MAC').nextElementSibling).toHaveTextContent('c2:5b:3e:91:07:aa');
  });

  it('keeps hostname and detector name in the UI font, numbers and the build hash in mono', async () => {
    await setup({ hash: '#/settings' });
    const host = (await screen.findByText('Hostname')).nextElementSibling!;
    expect(host).toHaveClass('ui');
    expect(screen.getByText('Detector').nextElementSibling).toHaveClass('ui');
    expect(screen.getByText('Build').nextElementSibling).not.toHaveClass('ui');
  });

  it('shows the throttle threshold next to the CPU temperature, and copes without it', async () => {
    await setup();
    const row = (await screen.findByText('CPU temperature')).nextElementSibling!;
    expect(row).toHaveTextContent('61 °C');
    expect(row).toHaveTextContent('throttles at 85 °C');
  });
});

describe('configured flag', () => {
  it('tells a new camera from a disabled one', () => {
    const base = { id: 'x', config: { enabled: false } } as never;
    expect(isNewCamera({ ...(base as object), configured: false } as never)).toBe(true);
    expect(isNewCamera({ ...(base as object), configured: true } as never)).toBe(false);
    expect(isNewCamera(base)).toBe(true); // older daemon: falls back to "not enabled"
    expect(isNewCamera({ id: 'y', config: { enabled: true } } as never)).toBe(false);
  });

  it('shows "New camera found / Not set up" for an unconfigured device and "Disabled" for a saved, switched-off camera', async () => {
    const { user, daemon } = await setup({ hash: '#/cameras' });
    const tiles = await screen.findByRole('group', { name: 'Cameras' });
    expect(within(tiles).getByText('New camera found')).toBeInTheDocument();
    expect(within(tiles).getByText('Not set up')).toBeInTheDocument();
    expect(within(tiles).queryByText('Disabled')).not.toBeInTheDocument();
    // switch the rear camera off: saved config, enabled false
    await user.click(within(tiles).getByRole('button', { name: /rear/ }));
    const enabled = await screen.findByRole('switch', { name: 'Enabled' });
    await user.click(enabled);
    await user.click(await screen.findByRole('button', { name: 'Save changes' }));
    await waitFor(() => expect(daemon.cams.find((c) => c.id === 'usb-0:1.3')!.config.enabled).toBe(false));
    await waitFor(() => expect(within(screen.getByRole('group', { name: 'Cameras' })).getByText('Disabled')).toBeInTheDocument());
    expect(within(screen.getByRole('group', { name: 'Cameras' })).getAllByText('New camera found')).toHaveLength(1);
    // its settings stay editable (not the first-time setup card)
    expect(screen.queryByText('Set up this camera')).not.toBeInTheDocument();
    expect(screen.getByRole('switch', { name: 'Enabled' })).toBeInTheDocument();
  });
});

describe('recording log sync comes from the list', () => {
  it('uses the file fields and does not fetch the sidecar JSON', async () => {
    const { daemon } = await setup({ hash: '#/recordings' });
    expect(await screen.findByText('Sync with robot log')).toBeInTheDocument();
    const offset = await screen.findByLabelText(/^Offset /);
    expect(offset).toHaveTextContent('31.201 s'); // videoStartServerUs of the first file
    expect(daemon.calls.filter((c) => /\/files\//.test(c.path))).toHaveLength(0);
  });

  it('falls back to the sidecar when the list has no sync fields (older daemon)', async () => {
    const { daemon } = await setup({
      hash: '#/recordings',
      before: (d) => {
        for (const r of d.recordings) for (const f of r.files) {
          delete f.startServerUs;
          delete f.startSynced;
          delete f.videoStartServerUs;
          delete f.startMonoUs;
        }
      },
    });
    const offset = await screen.findByLabelText(/^Offset /);
    expect(offset).toHaveTextContent('31.184 s');
    expect(daemon.calls.filter((c) => /\/files\//.test(c.path)).length).toBeGreaterThan(0);
  });

  it('says there is no robot clock when the first file was not synced', async () => {
    const { user } = await setup({ hash: '#/recordings' });
    await user.click(await screen.findByRole('button', { name: 'pit-test' }));
    expect(await screen.findByText('No robot clock while recording. Timestamps are local only.')).toBeInTheDocument();
  });
});

describe('disconnected', () => {
  it('disables the Calibrate link like the other daemon actions', async () => {
    const { es } = await setup({ hash: `#/cameras/${encodeURIComponent(FRONT)}` });
    const link = await screen.findByRole('link', { name: 'Calibrate' });
    expect(link).toHaveAttribute('href');
    act(() => es().fail());
    await screen.findByRole('alert');
    const off = screen.getByText('Calibrate');
    expect(off).toHaveAttribute('aria-disabled', 'true');
    expect(off).not.toHaveAttribute('href');
  });
});
