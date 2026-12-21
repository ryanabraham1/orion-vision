import { act, fireEvent, screen, waitFor, within } from '@testing-library/react';
import { afterEach, describe, expect, it, vi } from 'vitest';
import { FakeEventSource, setup } from './test/harness';
import type { CalibrationSession } from './api/types';
import type { MockDaemon } from './../mock/daemon';

afterEach(() => vi.unstubAllGlobals());

const FRONT = 'usb-0:1.2';
const callsTo = (d: MockDaemon, method: string, part: string) => d.calls.filter((c) => c.method === method && c.path.includes(part));

describe('overview', () => {
  it('shows a card per enabled camera with live numbers, plus robot and time sync state', async () => {
    await setup();
    const front = await screen.findByRole('region', { name: 'Camera front' });
    expect(within(front).getByText('Calibrated')).toBeInTheDocument();
    expect(within(front).getByText('tags in view')).toBeInTheDocument();
    const rear = screen.getByRole('region', { name: 'Camera rear' });
    expect(within(rear).getByText('Not calibrated')).toBeInTheDocument();
    expect(screen.queryByRole('region', { name: /cam2/ })).not.toBeInTheDocument(); // detected-but-not-enabled camera
    expect(await screen.findByText('Robot connected')).toBeInTheDocument();
    expect(screen.getByText('Clock synced')).toBeInTheDocument();
    expect(screen.getAllByText('UDP time server').length).toBeGreaterThan(0);
  });

  it('shows an error with a working retry when the camera list fails to load', async () => {
    await setup({
      hash: '#/',
      before: (d) => d.faults.push({ match: '/api/v1/cameras', method: 'GET', once: true, res: { status: 500, json: { error: { code: 'internal', message: 'disk on fire' } } } }),
    });
    const alert = await screen.findByRole('alert');
    expect(alert).toHaveTextContent('Cannot load the cameras');
    expect(alert).toHaveTextContent('disk on fire');
    fireEvent.click(within(alert).getByRole('button', { name: 'Try again' }));
    expect(await screen.findByRole('region', { name: 'Camera front' })).toBeInTheDocument();
  });

  it('starts and stops a recording from the primary button', async () => {
    const { daemon, user, pump } = await setup();
    const start = await screen.findByRole('button', { name: 'Start recording' });
    await user.click(start);
    expect(await screen.findByRole('button', { name: 'Stop recording' })).toBeInTheDocument();
    expect(callsTo(daemon, 'POST', '/recording/start')).toHaveLength(1);
    expect(daemon.recording.active).toBe(true);
    await pump(1000);
    await user.click(screen.getByRole('button', { name: 'Stop recording' }));
    expect(await screen.findByRole('button', { name: 'Start recording' })).toBeInTheDocument();
    expect(callsTo(daemon, 'POST', '/recording/stop')).toHaveLength(1);
    expect(daemon.recordings[0]!.durationS).toBeGreaterThan(0);
  });

  it('shows the daemon error when recording cannot start', async () => {
    const { daemon, user } = await setup();
    daemon.faults.push({ match: '/recording/start', once: true, res: { status: 507, json: { error: { code: 'cannot_record', message: 'disk full' } } } });
    await user.click(await screen.findByRole('button', { name: 'Start recording' }));
    expect(await screen.findByText('disk full')).toBeInTheDocument();
    expect(screen.getByRole('button', { name: 'Start recording' })).toBeEnabled();
  });
});

describe('connection', () => {
  it('shows the disconnected banner, retries on demand and clears when live again', async () => {
    const { es, user, pump } = await setup();
    await screen.findByRole('region', { name: 'Camera front' });
    expect(screen.queryByText(/Disconnected from coprocessor/)).not.toBeInTheDocument();
    act(() => es().fail());
    const banner = await screen.findByRole('alert');
    expect(banner).toHaveTextContent('Disconnected from coprocessor');
    expect(banner).toHaveTextContent(/Retrying in \d s/);
    expect(screen.getAllByText('Disconnected').length).toBeGreaterThan(0);
    const before = FakeEventSource.instances.length;
    await user.click(within(banner).getByRole('button', { name: 'Retry now' }));
    expect(FakeEventSource.instances.length).toBe(before + 1);
    await act(async () => es().open());
    await pump(300);
    await waitFor(() => expect(screen.queryByText(/Disconnected from coprocessor/)).not.toBeInTheDocument());
    expect(screen.getByText('Robot connected')).toBeInTheDocument();
  });
});

describe('theme', () => {
  it('follows the system by default and persists a manual choice', async () => {
    const { user } = await setup();
    expect(document.documentElement.dataset.theme).toBeUndefined();
    expect(screen.getByRole('button', { name: 'System' })).toHaveAttribute('aria-pressed', 'true');
    await user.click(screen.getByRole('button', { name: 'Dark' }));
    expect(document.documentElement.dataset.theme).toBe('dark');
    expect(localStorage.getItem('orion.theme')).toBe('dark');
    expect(screen.getByRole('button', { name: 'Dark' })).toHaveAttribute('aria-pressed', 'true');
    await user.click(screen.getByRole('button', { name: 'Light' }));
    expect(document.documentElement.dataset.theme).toBe('light');
    expect(localStorage.getItem('orion.theme')).toBe('light');
    await user.click(screen.getByRole('button', { name: 'System' }));
    expect(document.documentElement.dataset.theme).toBeUndefined();
    expect(localStorage.getItem('orion.theme')).toBeNull();
  });

  it('restores a stored choice on load', async () => {
    localStorage.setItem('orion.theme', 'dark');
    await setup();
    expect(document.documentElement.dataset.theme).toBe('dark');
    expect(screen.getByRole('button', { name: 'Dark' })).toHaveAttribute('aria-pressed', 'true');
  });
});

describe('settings', () => {
  it('saves changed settings and reports success', async () => {
    const { daemon, user } = await setup({ hash: '#/settings' });
    const team = await screen.findByLabelText('Team number');
    expect(screen.queryByRole('group', { name: 'Unsaved settings' })).not.toBeInTheDocument(); // nothing to save yet
    await user.clear(team);
    await user.type(team, '254');
    const save = await screen.findByRole('button', { name: 'Save changes' });
    expect(save).toBeEnabled();
    expect(screen.getByText('You have unsaved changes.')).toBeInTheDocument();
    await user.click(save);
    await waitFor(() => expect(daemon.settings.teamNumber).toBe(254));
    expect(await screen.findByText('Settings saved')).toBeInTheDocument();
    expect(callsTo(daemon, 'PUT', '/settings')[0]!.body).toEqual({ teamNumber: 254, ntServer: null, hostname: 'orion-1', fieldLayout: '2026-welded' });
    await waitFor(() => expect(screen.queryByRole('button', { name: 'Save changes' })).not.toBeInTheDocument());
  });

  it('blocks invalid input and surfaces server-side rejection', async () => {
    const { daemon, user } = await setup({ hash: '#/settings' });
    const team = await screen.findByLabelText('Team number');
    await user.clear(team);
    await user.type(team, 'abc');
    expect(screen.getByText(/Enter a team number from 1 to 25599/)).toBeInTheDocument();
    expect(await screen.findByRole('button', { name: 'Save changes' })).toBeDisabled();
    expect(screen.getByText('Fix the highlighted fields to save.')).toBeInTheDocument();
    await user.clear(team);
    await user.type(team, '3256');
    const host = screen.getByLabelText('Device name');
    await user.clear(host);
    await user.type(host, 'robot-2');
    daemon.faults.push({ match: '/settings', method: 'PUT', once: true, res: { status: 507, json: { error: { code: 'storage', message: 'settings applied but NOT saved: read-only file system' } } } });
    await user.click(screen.getByRole('button', { name: 'Save changes' }));
    const alert = await screen.findByRole('alert');
    expect(alert).toHaveTextContent('Could not save');
    expect(alert).toHaveTextContent('read-only file system');
    expect(screen.getByRole('button', { name: 'Save changes' })).toBeEnabled(); // still dirty: user can retry
  });

  it('asks before rebooting and shows why it was refused', async () => {
    const { daemon, user } = await setup({ hash: '#/settings?tab=device', root: false });
    await user.click(await screen.findByRole('button', { name: 'Reboot device' }));
    const dialog = screen.getByRole('alertdialog', { name: 'Reboot the device?' });
    expect(callsTo(daemon, 'POST', '/system/reboot')).toHaveLength(0);
    await user.click(within(dialog).getByRole('button', { name: 'Reboot device' }));
    expect(await within(dialog).findByText(/not running as root/)).toBeInTheDocument();
    await user.click(within(dialog).getByRole('button', { name: 'Cancel' }));
    expect(screen.queryByRole('alertdialog')).not.toBeInTheDocument();
  });

  it('restarts the software after confirmation', async () => {
    const { daemon, user } = await setup({ hash: '#/settings?tab=device' });
    await user.click(await screen.findByRole('button', { name: 'Restart software' }));
    await user.click(within(screen.getByRole('alertdialog')).getByRole('button', { name: 'Restart software' }));
    await waitFor(() => expect(daemon.restarts).toBe(1));
    expect(await screen.findByText(/Restarting the vision software/)).toBeInTheDocument();
  });
});

describe('recordings', () => {
  it('lists recordings, confirms deletion, and deletes', async () => {
    const { daemon, user } = await setup({ hash: '#/recordings' });
    const del = await screen.findByRole('button', { name: 'Delete qm41' });
    await user.click(del);
    const dialog = screen.getByRole('alertdialog', { name: 'Delete qm41?' });
    await user.click(within(dialog).getByRole('button', { name: 'Cancel' }));
    expect(callsTo(daemon, 'DELETE', '/recordings')).toHaveLength(0);
    expect(screen.getByRole('button', { name: 'Delete qm41' })).toBeInTheDocument();
    await user.click(screen.getByRole('button', { name: 'Delete qm41' }));
    await user.click(within(screen.getByRole('alertdialog')).getByRole('button', { name: 'Delete recording' }));
    await waitFor(() => expect(screen.queryByRole('button', { name: 'Delete qm41' })).not.toBeInTheDocument());
    expect(daemon.recordings.find((r) => r.id === '20261122-153000')).toBeUndefined();
  });

  it('shows the log sync offset (video start in robot time) of the selected recording', async () => {
    await setup({ hash: '#/recordings' });
    expect(await screen.findByLabelText('Offset 31.201 s')).toBeInTheDocument();
    expect(screen.getByText(/6 recordings/)).toBeInTheDocument();
  });

  it('shows the running recording with a timer', async () => {
    const { user, pump } = await setup({ hash: '#/recordings' });
    await screen.findByText('Saved recordings');
    await user.type(screen.getByLabelText('Label (optional)'), 'qm42');
    await user.click(screen.getByRole('button', { name: 'Start recording' }));
    const banner = await screen.findByRole('region', { name: 'Recording in progress' });
    expect(banner).toHaveTextContent('Recording qm42');
    await pump(5000);
    expect(within(banner).getByRole('timer')).toHaveTextContent(/0:0[4-9]/);
  });
});

describe('camera setup', () => {
  it('tracks dirty state, saves a minimal patch, and reports a nickname conflict', async () => {
    const { daemon, user } = await setup({ hash: `#/cameras/${encodeURIComponent(FRONT)}` });
    const dist = await screen.findByLabelText('Max tag distance (m)');
    expect(screen.queryByText('You have unsaved changes.')).not.toBeInTheDocument();
    await user.clear(dist);
    await user.type(dist, '7.5');
    expect(screen.getByText('You have unsaved changes.')).toBeInTheDocument();
    await user.click(screen.getByRole('button', { name: 'Save changes' }));
    await waitFor(() => expect(screen.queryByText('You have unsaved changes.')).not.toBeInTheDocument());
    const put = callsTo(daemon, 'PUT', '/config');
    expect(put).toHaveLength(1);
    expect(put[0]!.path).toBe('/api/v1/cameras/usb-0%3A1.2/config');
    expect(put[0]!.body).toEqual({ pose: { maxTagDistanceM: 7.5 } });
    // rename to a taken name
    const name = screen.getByLabelText('Name');
    await user.clear(name);
    await user.type(name, 'rear');
    await user.click(screen.getByRole('button', { name: 'Save changes' }));
    expect(await screen.findByText(/nickname 'rear' is already used/)).toBeInTheDocument();
    // discard restores the saved value
    await user.click(screen.getByRole('button', { name: 'Discard' }));
    expect(screen.getByLabelText('Name')).toHaveValue('front');
  });

  it('refuses to save a value outside the allowed range', async () => {
    const { user } = await setup({ hash: `#/cameras/${encodeURIComponent(FRONT)}?tab=pose` });
    const dist = await screen.findByLabelText('Max tag distance (m)');
    await user.clear(dist);
    await user.type(dist, '9'); // valid change: the save bar appears
    await user.click(screen.getByRole('tab', { name: 'Detection' }));
    await user.click(screen.getByRole('button', { name: /Advanced detection/ }));
    const threads = screen.getByLabelText('Detector threads');
    await user.clear(threads);
    await user.type(threads, '99');
    expect(screen.getByText('At most 8')).toBeInTheDocument();
    expect(screen.getByRole('button', { name: 'Save changes' })).toBeDisabled();
    expect(screen.getByText('Fix the highlighted fields to save.')).toBeInTheDocument();
    await user.clear(threads);
    await user.type(threads, '4');
    expect(screen.getByRole('button', { name: 'Save changes' })).toBeEnabled();
  });

  it('applies camera controls immediately and shows the result', async () => {
    const { daemon } = await setup({ hash: `#/cameras/${encodeURIComponent(FRONT)}` });
    const gain = await screen.findByLabelText(/^Gain/);
    fireEvent.change(gain, { target: { value: '3' } });
    await waitFor(() => expect(callsTo(daemon, 'PUT', '/controls')).toHaveLength(1), { timeout: 2000 });
    expect(callsTo(daemon, 'PUT', '/controls')[0]!.body).toEqual({ gain: 3 });
    expect(await screen.findByText('Applied')).toBeInTheDocument();
  });

  it('offers set-up for a newly detected camera', async () => {
    const { daemon, user } = await setup({ hash: `#/cameras/${encodeURIComponent('usb-0:1.4')}` });
    expect(await screen.findByRole('heading', { name: 'Set up this camera' })).toBeInTheDocument();
    const name = screen.getByLabelText('Name');
    await user.clear(name);
    await user.type(name, 'left');
    await user.click(screen.getByRole('button', { name: 'Set up camera' }));
    await waitFor(() => expect(daemon.cams.find((c) => c.id === 'usb-0:1.4')!.config).toMatchObject({ enabled: true, nickname: 'left' }));
    expect(await screen.findByLabelText('Tag size (mm)')).toBeInTheDocument();
  });
});

describe('calibration flow', () => {
  async function toCollecting() {
    const ctx = await setup({ hash: `#/calibration/${encodeURIComponent(FRONT)}` });
    const startBtn = await screen.findByRole('button', { name: 'Start calibration' });
    await ctx.user.click(startBtn);
    await screen.findByRole('button', { name: /^Solve with/ });
    return ctx;
  }
  const front = (d: MockDaemon) => d.cams.find((c) => c.id === FRONT)!;
  const addCaptures = (d: MockDaemon, n: number) => {
    const add = (d as unknown as { addCapture: (s: CalibrationSession, i: number) => void }).addCapture.bind(d);
    for (let i = 0; i < n; i++) add(front(d).session!, i * 9);
  };

  it('runs choose board → capture → solve → review → accept', async () => {
    const { daemon, user, pump } = await toCollecting();
    // step 2
    expect(screen.getByRole('listitem', { current: 'step' })).toHaveTextContent('Capture views');
    expect(callsTo(daemon, 'POST', '/calibration/session')).toHaveLength(1);
    expect(callsTo(daemon, 'POST', '/calibration/session')[0]!.body).toMatchObject({ autoCapture: true, board: { type: 'charuco', squaresX: 8, squaresY: 11 } });
    const solve = screen.getByRole('button', { name: /^Solve with/ });
    expect(solve).toBeDisabled(); // 0 views
    addCaptures(daemon, 5); // id 4 is rejected → only 4 usable
    await pump(200);
    expect(screen.getByRole('button', { name: /^Solve with 4 views/ })).toBeDisabled();
    expect(screen.getByText('5 captured · 4 used')).toBeInTheDocument();
    const list = screen.getByRole('list', { name: /Captured views/ });
    expect(list.querySelector('li')).toHaveTextContent(/Left out of the solve · 1/); // pinned to the top
    expect(within(list).getByText('Left out')).toBeInTheDocument(); // and tagged in text, not by colour alone
    addCaptures(daemon, 2);
    await pump(200);
    const solve6 = await screen.findByRole('button', { name: /^Solve with 6 views/ });
    expect(solve6).toBeEnabled();
    await user.click(solve6);
    // step 3
    expect(await screen.findByText('Solving…')).toBeInTheDocument();
    expect(screen.getByRole('listitem', { current: 'step' })).toHaveTextContent('Solve');
    await pump(100);
    await pump(2000);
    // step 4
    const accept = await screen.findByRole('button', { name: 'Accept and save' });
    expect(screen.getByRole('listitem', { current: 'step' })).toHaveTextContent('Review and save');
    expect(screen.getByText('RMS error')).toBeInTheDocument();
    expect(screen.getByText(/Good/)).toBeInTheDocument();
    await user.click(accept);
    expect(await screen.findByText('Calibration saved for 1600 × 1200')).toBeInTheDocument();
    // back at step 1 with the new calibration listed
    expect(await screen.findByRole('button', { name: 'Start calibration' })).toBeInTheDocument();
    expect(front(daemon).session).toBeNull();
    expect(front(daemon).calibrations.find((c) => c.width === 1600)!.rmsErrorPx).toBe(0.27);
  });

  it('removes a captured view and lets the user cancel with confirmation', async () => {
    const { daemon, user, pump } = await toCollecting();
    addCaptures(daemon, 3);
    await pump(200);
    await user.click(await screen.findByRole('button', { name: 'Remove view 2' }));
    await waitFor(() => expect(screen.queryByRole('button', { name: 'Remove view 2' })).not.toBeInTheDocument());
    expect(front(daemon).session!.captures.map((c) => c.id)).toEqual([1, 3]);
    await user.click(screen.getByRole('button', { name: 'Cancel' }));
    await user.click(within(screen.getByRole('alertdialog')).getByRole('button', { name: 'Discard views' }));
    expect(await screen.findByRole('button', { name: 'Start calibration' })).toBeInTheDocument();
    expect(front(daemon).session).toBeNull();
  });

  it('shows a failed solve and lets the user retry', async () => {
    const { daemon, user, pump } = await toCollecting();
    addCaptures(daemon, 7);
    await pump(200);
    const s = front(daemon).session!;
    s.state = 'failed';
    s.error = 'solver did not converge';
    await pump(200);
    daemon.tick(daemon.now); // event delivery uses the solving path; push state explicitly below
    await act(async () => {
      FakeEventSource.latest.emit('calibration', { ...s });
    });
    expect(await screen.findByText('The solve failed')).toBeInTheDocument();
    expect(screen.getByText('solver did not converge')).toBeInTheDocument();
    expect(screen.getByRole('button', { name: 'Solve again' })).toBeEnabled();
    expect(user).toBeDefined();
  });

  it('reports why a session cannot start', async () => {
    const { daemon, user } = await setup({ hash: `#/calibration/${encodeURIComponent(FRONT)}` });
    const start = await screen.findByRole('button', { name: 'Start calibration' });
    daemon.faults.push({ match: '/calibration/session', method: 'POST', once: true, res: { status: 409, json: { error: { code: 'not_streaming', message: 'camera is not streaming' } } } });
    await user.click(start);
    expect(await screen.findByText('camera is not streaming')).toBeInTheDocument();
    expect(screen.getByRole('listitem', { current: 'step' })).toHaveTextContent('Choose board');
  });
});

describe('camera list recovery', () => {
  it('a camera that appears while the list reload fails on the network still shows up by itself', async () => {
    let rear: MockDaemon['cams'][number] | undefined;
    const { daemon, pump } = await setup({ hash: '#/', before: (d) => { rear = d.cams.splice(1, 1)[0]; } });
    expect(await screen.findByRole('region', { name: 'Camera front' })).toBeInTheDocument();
    // The next GET /cameras dies on the network (Wi-Fi blip), like a request lost in the
    // browser's connection queue; the live stream keeps working.
    const real = globalThis.fetch;
    let failed = 0;
    vi.stubGlobal('fetch', vi.fn(async (input: RequestInfo | URL, init?: RequestInit) => {
      const url = typeof input === 'string' ? input : input instanceof URL ? input.href : input.url;
      if (!failed && (init?.method ?? 'GET') === 'GET' && /\/api\/v1\/cameras(\?|$)/.test(url)) {
        failed++;
        throw new TypeError('Failed to fetch');
      }
      return real(input, init);
    }));
    daemon.cams.splice(1, 0, rear!);
    await pump(300); // status now lists the new camera -> reload -> network error
    await waitFor(() => expect(failed).toBe(1));
    expect(await screen.findByRole('region', { name: `Camera ${rear!.config.nickname}` }, { timeout: 4000 })).toBeInTheDocument();
  });
});
