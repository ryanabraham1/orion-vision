import { act, screen, waitFor, within } from '@testing-library/react';
import { afterEach, beforeEach, describe, expect, it, vi } from 'vitest';
import { FakeXMLHttpRequest, setup } from './test/harness';
import { page } from './ui/VersionReload';

const FRONT = 'usb-0:1.2';
const CAM = `#/cameras/${encodeURIComponent(FRONT)}`;
const reload = vi.fn();
beforeEach(() => {
  page.reload = reload;
});
afterEach(() => {
  vi.unstubAllGlobals();
  reload.mockReset();
});

const release = (bytes = [0x1f, 0x8b, 8, 0]) => new File([new Uint8Array(bytes)], 'orion-vision-v1.0.0-linux-arm64.tar.gz', { type: 'application/gzip' });

describe('device warnings', () => {
  it('shows what is wrong with the coprocessor on the Overview, and the other coprocessors under Diagnostics', async () => {
    const { daemon, pump } = await setup({
      before: (d) => {
        d.warnings = ["Another coprocessor is also named 'orion'"];
        d.otherDevices = [{ id: 'aa', name: 'orion', version: '0.9.2', cameras: ['rear'] }];
      },
    });
    expect(await screen.findByText("Another coprocessor is also named 'orion'")).toBeInTheDocument();
    daemon.warnings = [];
    await pump(1100);
    expect(screen.queryByText('This coprocessor needs attention')).not.toBeInTheDocument();
    window.location.hash = '#/settings?tab=diagnostics';
    expect(await screen.findByText('0.9.2, cameras rear')).toBeInTheDocument();
  });

  it('a camera paused or limited by robot code is not shown as a fault', async () => {
    await setup({
      before: (d) => {
        d.robotPaused = ['front'];
        d.robotFpsLimit = { rear: 10 };
      },
    });
    const card = await screen.findByRole('region', { name: 'Camera front' });
    expect(within(card).getByText('Paused by robot code')).toBeInTheDocument();
  });
});

describe('software update', () => {
  it('uploads the release, follows it and reloads the page for the new dashboard', async () => {
    const { daemon, user, pump } = await setup({ hash: '#/settings?tab=device' });
    await user.upload(await screen.findByLabelText('Release file to install'), release());
    const dlg = await screen.findByRole('alertdialog', { name: 'Install this version?' });
    expect(within(dlg).getByText('orion-vision-v1.0.0-linux-arm64.tar.gz')).toBeInTheDocument();
    await user.click(within(dlg).getByRole('button', { name: 'Install' }));
    expect(await screen.findByText('Installing v1.0.0…')).toBeInTheDocument();
    expect(FakeXMLHttpRequest.sent[0]!.headers['X-Orion-Request']).toBe('1');
    expect(reload).not.toHaveBeenCalled();
    await pump(4000);
    await waitFor(() => expect(reload).toHaveBeenCalled());
    expect(await screen.findByText('Updated to v1.0.0')).toBeInTheDocument();
    await user.click(screen.getByRole('button', { name: 'Hide result' }));
    await waitFor(() => expect(screen.queryByText('Updated to v1.0.0')).not.toBeInTheDocument());
    expect(daemon.calls.some((c) => c.method === 'DELETE' && c.path.endsWith('/system/update'))).toBe(true);
  });

  it('says why a file was refused and changes nothing', async () => {
    const { daemon, user } = await setup({ hash: '#/settings?tab=device' });
    await user.upload(await screen.findByLabelText('Release file to install'), release([1, 2, 3]));
    await user.click(within(await screen.findByRole('alertdialog')).getByRole('button', { name: 'Install' }));
    expect(await screen.findByText(/not a release archive/)).toBeInTheDocument();
    expect(daemon.update.state).toBe('idle');
  });

  it('shows a rolled-back update with the reason; a device that cannot update says why', async () => {
    const a = await setup({
      hash: '#/settings?tab=device',
      before: (d) => {
        d.update = { ...d.update, state: 'rolled_back', from: '0.9.2', to: 'v1.0.0', message: 'it did not start' };
      },
    });
    expect(await screen.findByText('The update to v1.0.0 did not work. The previous version is back.')).toBeInTheDocument();
    expect(screen.getByText('Reason: it did not start')).toBeInTheDocument();
    a.unmount();
    await setup({
      hash: '#/settings?tab=device',
      before: (d) => {
        d.update = { ...d.update, supported: false, reason: 'oriond is not running as root' };
        d.address = { ...d.address, supported: false, reason: 'no orion-set-ip' };
      },
    });
    expect(await screen.findByText('Not available here: oriond is not running as root.')).toBeInTheDocument();
    expect(await screen.findByText('Not available here: no orion-set-ip.')).toBeInTheDocument();
    expect(screen.queryByRole('button', { name: 'Choose release file' })).not.toBeInTheDocument();
  });

  it('never throws unsaved changes away: asks for the reload instead', async () => {
    const { daemon, user, pump } = await setup({ hash: '#/settings?tab=device' });
    await user.type(await screen.findByLabelText('Device name'), 'x');
    daemon.version = '1.0.0';
    await pump(1100);
    expect(await screen.findByText('Orion was updated to 1.0.0')).toBeInTheDocument();
    expect(reload).not.toHaveBeenCalled();
    await user.click(screen.getByRole('button', { name: 'Reload' }));
    expect(reload).toHaveBeenCalledTimes(1);
  });
});

describe('network address', () => {
  it('sets a fixed address from the team number and links to it', async () => {
    const { daemon, user } = await setup({ hash: '#/settings?tab=device', before: (d) => (d.settings.teamNumber = 1234) });
    await user.click(await screen.findByRole('radio', { name: 'Fixed' }));
    const host = screen.getByLabelText('Last number of the address');
    await user.clear(host);
    await user.type(host, '20');
    expect(screen.getByRole('button', { name: 'Apply address' })).toBeDisabled();
    await user.clear(host);
    await user.type(host, '12');
    expect(screen.getByText('Address: 10.12.34.12')).toBeInTheDocument();
    await user.click(screen.getByRole('button', { name: 'Apply address' }));
    await user.click(screen.getByRole('button', { name: 'Change address' }));
    expect(await screen.findByRole('link', { name: '10.12.34.12' })).toBeInTheDocument();
    expect(daemon.address).toMatchObject({ mode: 'static', team: 1234, host: 12 });
  });

  it('needs a team number for a fixed address', async () => {
    const { user } = await setup({ hash: '#/settings?tab=device', before: (d) => (d.settings.teamNumber = null) });
    await user.click(await screen.findByRole('radio', { name: 'Fixed' }));
    expect(screen.getByText('Set and save the team number on the Robot tab first.')).toBeInTheDocument();
    expect(screen.getByRole('button', { name: 'Apply address' })).toBeDisabled();
  });
});

describe('focus and calibration', () => {
  it('polls the sharpness only while the focus check runs', async () => {
    const { daemon, user } = await setup({ hash: CAM });
    const polls = () => daemon.calls.filter((c) => c.path.endsWith('/focus')).length;
    await user.click(await screen.findByRole('button', { name: 'Start focus check' }));
    await waitFor(() => expect(polls()).toBeGreaterThan(2));
    expect(screen.getByRole('meter', { name: /Sharpness/ })).toHaveAttribute('aria-valuenow', '100');
    await user.click(screen.getByRole('button', { name: 'Stop focus check' }));
    const n = polls();
    await act(async () => new Promise((r) => setTimeout(r, 350)));
    expect(polls()).toBeLessThanOrEqual(n + 1);
    expect(screen.queryByRole('meter', { name: /Sharpness/ })).not.toBeInTheDocument();
  });

  it('shows the reasons to calibrate again next to a saved calibration', async () => {
    await setup({
      hash: `#/calibration/${encodeURIComponent(FRONT)}`,
      before: (d) => {
        for (const c of d.cams) for (const k of c.calibrations) k.warnings = ['Only 7 views were used'];
      },
    });
    expect((await screen.findAllByText('Only 7 views were used')).length).toBeGreaterThan(0);
  });
});

it('downloads the logs as one file from the coprocessor', async () => {
  await setup({ hash: '#/settings?tab=diagnostics' });
  expect(await screen.findByRole('link', { name: 'Download logs' })).toHaveAttribute('href', '/api/v1/system/logs.zip');
});
