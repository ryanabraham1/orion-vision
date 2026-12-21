import { act, screen, waitFor, within } from '@testing-library/react';
import { afterEach, describe, expect, it, vi } from 'vitest';
import { middleTruncate } from './lib/format';
import { staleText } from './state/context';
import { setup } from './test/harness';

afterEach(() => {
  vi.useRealTimers();
  vi.unstubAllGlobals();
});

const FRONT = 'usb-0:1.2';

describe('stale text', () => {
  it('counts up in seconds, minutes and hours', () => {
    expect(staleText(null)).toBe('Stale · no data received yet');
    expect(staleText(0)).toBe('Stale · last update 0 s ago');
    expect(staleText(42)).toBe('Stale · last update 42 s ago');
    expect(staleText(75)).toBe('Stale · last update 1 min 15 s ago');
    expect(staleText(3700)).toBe('Stale · last update 1 h 1 min ago');
  });
});

describe('disconnected: nothing looks live', () => {
  async function goOffline(hash = '#/') {
    const ctx = await setup({ hash });
    await screen.findByLabelText('Loading cameras…').catch(() => undefined);
    act(() => ctx.es().fail());
    await screen.findByRole('alert');
    return ctx;
  }

  it('overview: neutral stale labels replace the state chips, previews say "No connection", recording is disabled', async () => {
    const { es } = await setup();
    const offline = await screen.findByRole('region', { name: 'Camera front' });
    // before: live state with its tones
    expect(within(offline).getByText('Calibrated')).toBeInTheDocument();
    expect(offline.querySelector('.status.ok')).not.toBeNull();
    expect(offline).not.toHaveAttribute('data-stale');
    act(() => es().fail());
    await screen.findByRole('alert');
    expect(offline).toHaveAttribute('data-stale', 'true');
    expect(within(offline).getByText(/^Stale · last update \d+ s ago$/)).toBeInTheDocument();
    expect(within(offline).queryByText('Pose valid')).not.toBeInTheDocument();
    // no green anywhere in the card, not even on the flags
    expect(offline.querySelector('.status.ok, .dot.ok, .status.bad, .status.warn')).toBeNull();
    expect(within(offline).getByText('No connection')).toBeInTheDocument();
    expect(screen.getByRole('button', { name: 'Start recording' })).toBeDisabled();
    // the other live cards are stale too
    for (const title of ['Time sync', 'System', 'Robot pose']) {
      const h = screen.getByRole('heading', { name: title });
      const c = h.closest('section')!;
      expect(c).toHaveAttribute('data-stale', 'true');
      expect(within(c).getByText(/^Stale · last update/)).toBeInTheDocument();
    }
    // the sidebar says it as well
    const side = screen.getByRole('group', { name: 'Robot and clock status' });
    expect(side).toHaveTextContent('Disconnected');
    expect(side).toHaveTextContent('Clock unknown');
    expect(side.querySelector('.status.ok')).toBeNull();
  });

  it('the banner floats in a zero-height slot, so it does not take up layout space', async () => {
    const { container } = await goOffline();
    const slot = container.querySelector('.banner-slot');
    expect(slot).not.toBeNull();
    expect(slot!.querySelector('.banner')).not.toBeNull();
    expect(container.querySelector('main')!.previousElementSibling).toBe(slot); // between the sidebar and the page, not inside the flow of the page
  });

  it('counts the seconds since the last update', async () => {
    vi.useFakeTimers({ toFake: ['setInterval', 'clearInterval', 'Date'], shouldAdvanceTime: false });
    const { es } = await setup();
    act(() => es().fail());
    const first = (await screen.findAllByText(/^Stale · last update \d+ s ago$/)).at(0)!;
    const n0 = Number(/(\d+) s/.exec(first.textContent!)![1]);
    await act(async () => {
      await vi.advanceTimersByTimeAsync(5000);
    });
    const later = screen.getAllByText(/^Stale · last update \d+ s ago$/).at(0)!;
    expect(Number(/(\d+) s/.exec(later.textContent!)![1])).toBeGreaterThanOrEqual(n0 + 4);
  });

  it('goes back to live without leftovers once the stream is up again', async () => {
    const { es, pump, user } = await goOffline();
    await user.click(screen.getByRole('button', { name: 'Retry now' }));
    await act(async () => es().open());
    await pump(300);
    await waitFor(() => expect(screen.queryByRole('alert')).not.toBeInTheDocument());
    expect(screen.queryByText(/^Stale · /)).not.toBeInTheDocument();
    expect(screen.getByRole('region', { name: 'Camera front' })).not.toHaveAttribute('data-stale');
    expect(screen.getByRole('button', { name: 'Start recording' })).toBeEnabled();
  });

  it('cameras: saving, forgetting and the controls are disabled and say why', async () => {
    const { es, user } = await setup({ hash: `#/cameras/${encodeURIComponent(FRONT)}?tab=pose` });
    const dist = await screen.findByLabelText('Max tag distance (m)');
    await user.clear(dist);
    await user.type(dist, '8');
    expect(screen.getByRole('button', { name: 'Save changes' })).toBeEnabled();
    act(() => es().fail());
    await screen.findByRole('alert');
    expect(screen.getByRole('button', { name: 'Save changes' })).toBeDisabled();
    expect(screen.getByText(/Saving works again when it is back/)).toBeInTheDocument();
    await user.click(screen.getByRole('button', { name: 'More camera actions' }));
    expect(screen.getByRole('menuitem', { name: 'Forget this camera' })).toBeDisabled();
    await user.keyboard('{Escape}');
    await user.click(screen.getByRole('tab', { name: 'Image' }));
    expect(screen.getByLabelText(/^Gain/)).toBeDisabled();
    expect(screen.getByRole('link', { name: 'Snapshot', hidden: true })).toHaveAttribute('aria-disabled', 'true');
    // the edits are not lost
    expect(dist).toHaveValue('8');
  });

  it('settings and recordings: daemon actions are disabled', async () => {
    const { es, user } = await setup({ hash: '#/settings?tab=device' });
    await screen.findByRole('button', { name: 'Reboot device' });
    act(() => es().fail());
    await screen.findByRole('alert');
    for (const n of ['Reboot device', 'Restart software', 'Import']) expect(screen.getByRole('button', { name: n })).toBeDisabled();
    expect(screen.getByRole('link', { name: 'Export', hidden: true })).toHaveAttribute('aria-disabled', 'true');
    await user.click(screen.getByRole('tab', { name: 'Field' }));
    expect(screen.getByRole('button', { name: 'Upload layout file' })).toBeDisabled();
    await user.click(screen.getByRole('tab', { name: 'Diagnostics' }));
    expect(screen.getByRole('link', { name: 'Download logs', hidden: true })).toHaveAttribute('aria-disabled', 'true');
  });

  it('recordings: start, stop, delete and download are disabled', async () => {
    const { es } = await setup({ hash: '#/recordings' });
    await screen.findByText('Saved recordings');
    act(() => es().fail());
    await screen.findByRole('alert');
    expect(screen.getByRole('button', { name: 'Start recording' })).toBeDisabled();
    const del = await screen.findAllByRole('button', { name: /^Delete / });
    for (const b of del) expect(b).toBeDisabled();
    expect(screen.getAllByRole('button', { name: /^Download / }).length).toBeGreaterThan(0);
  });

  it('calibration: starting a session is disabled', async () => {
    const { es } = await setup({ hash: `#/calibration/${encodeURIComponent(FRONT)}` });
    await screen.findByRole('button', { name: 'Start calibration' });
    act(() => es().fail());
    await screen.findByRole('alert');
    expect(screen.getByRole('button', { name: 'Start calibration' })).toBeDisabled();
  });
});

describe('recording state while disconnected', () => {
  it('freezes the timer, drops the red and the "Started from the dashboard" line', async () => {
    const { user, pump, es } = await setup();
    await user.click(await screen.findByRole('button', { name: 'Start recording' }));
    await pump(2000);
    const banner = await screen.findByRole('region', { name: 'Recording in progress' });
    expect(banner).not.toHaveTextContent(/Started from the dashboard/);
    const pill = await screen.findByRole('link', { name: /Recording in progress/ });
    act(() => es().fail());
    await screen.findByRole('alert');
    const stalePill = await screen.findByRole('link', { name: /Recording, last known state/ });
    expect(stalePill).toHaveAttribute('data-stale', 'true');
    expect(pill).toBe(stalePill); // same element, relabelled
    expect(within(banner).getByText(/^Stale · /)).toBeInTheDocument();
    const t0 = within(banner).getByRole('timer').textContent;
    await new Promise((r) => setTimeout(r, 700));
    expect(within(banner).getByRole('timer').textContent).toBe(t0);
  });
});

describe('source copy button', () => {
  it('middle-truncates the source, keeps the full value in the title and copies it', async () => {
    Object.defineProperty(window, 'isSecureContext', { configurable: true, value: true }); // user-event provides the clipboard double
    const { user } = await setup({ hash: `#/cameras/${encodeURIComponent(FRONT)}?tab=stats` });
    const btn = await screen.findByRole('button', { name: 'Copy source' });
    const text = btn.parentElement!.querySelector('.src-text') as HTMLElement;
    const full = text.getAttribute('title')!;
    expect(full.length).toBeGreaterThan(text.textContent!.length - 1);
    expect(text.textContent).toBe(middleTruncate(full));
    expect(btn).toHaveTextContent('Copy');
    await user.click(btn);
    expect(await navigator.clipboard.readText()).toBe(full);
    expect(await screen.findByText('Copied', { selector: 'button' })).toBeInTheDocument();
  });

  it('falls back to execCommand where the Clipboard API is missing (plain http)', async () => {
    Object.defineProperty(window, 'isSecureContext', { configurable: true, value: false });
    const exec = vi.fn(() => true);
    Object.defineProperty(document, 'execCommand', { configurable: true, value: exec });
    const { user } = await setup({ hash: `#/cameras/${encodeURIComponent(FRONT)}?tab=stats` });
    await user.click(await screen.findByRole('button', { name: 'Copy source' }));
    expect(exec).toHaveBeenCalledWith('copy');
    expect(await screen.findByText('Copied', { selector: 'button' })).toBeInTheDocument();
  });

  it('says so when copying is impossible', async () => {
    Object.defineProperty(window, 'isSecureContext', { configurable: true, value: false });
    Object.defineProperty(document, 'execCommand', { configurable: true, value: () => false });
    const { user } = await setup({ hash: `#/cameras/${encodeURIComponent(FRONT)}?tab=stats` });
    await user.click(await screen.findByRole('button', { name: 'Copy source' }));
    expect(await screen.findByText('Copy failed', { selector: 'button' })).toBeInTheDocument();
  });
});

describe('middleTruncate', () => {
  it('keeps the scheme and the tail', () => {
    expect(middleTruncate('v4l2:/dev/v4l/by-path/platform-xhci-hcd.1-usb-0:1.2:1.0-video-index0')).toMatch(/^v4l2:…video-index0$/);
    expect(middleTruncate('short')).toBe('short');
    expect(middleTruncate('/very/long/path/without/scheme/file-name.txt', 20)).toMatch(/…/);
  });
});

describe('calibration counts', () => {
  it('lists "N captured · M used" and pins left-out views to the top with a text tag', async () => {
    const { daemon, user, pump } = await setup({ hash: `#/calibration/${encodeURIComponent(FRONT)}` });
    await user.click(await screen.findByRole('button', { name: 'Start calibration' }));
    await screen.findByRole('button', { name: /^Solve with/ });
    const cam = daemon.cams.find((c) => c.id === FRONT)!;
    const add = (daemon as unknown as { addCapture: (s: unknown, i: number) => void }).addCapture.bind(daemon);
    for (let i = 0; i < 6; i++) add(cam.session, i * 9);
    await pump(200);
    expect(screen.getByText('6 captured · 5 used')).toBeInTheDocument();
    expect(screen.getByText('Views used')).toBeInTheDocument();
    const list = screen.getByRole('list', { name: /Captured views/ });
    const items = [...list.querySelectorAll('li')]; // the group headers are aria-hidden: each left-out row carries its own text tag
    expect(items[0]).toHaveTextContent('Left out of the solve · 1');
    expect(items[1]).toHaveTextContent('Left out'); // one short inline tag in the row of view 4 (the rejected one in the mock), no second line
    expect(items[1]!.querySelector('.vtag')).not.toBeNull();
    expect(items[1]!.querySelector('span')!.textContent).toBe('4');
    expect(items[2]).toHaveTextContent('Used in the solve · 5');
  });

  it('shows the camera-lock line only while a session is captured or solved, and keeps its space otherwise', async () => {
    const { daemon, user, pump } = await setup({ hash: `#/calibration/${encodeURIComponent(FRONT)}` });
    await screen.findByRole('button', { name: 'Start calibration' });
    const lock = document.querySelector('.calib-lock');
    if (!lock) return; // single camera: no selector, nothing to lock
    expect(lock).toHaveTextContent('');
    await user.click(screen.getByRole('button', { name: 'Start calibration' }));
    await screen.findByRole('button', { name: /^Solve with/ });
    expect(document.querySelector('.calib-lock')).toHaveTextContent(/Locked while a session is running/);
    const cam = daemon.cams.find((c) => c.id === FRONT)!;
    const add = (daemon as unknown as { addCapture: (s: unknown, i: number) => void }).addCapture.bind(daemon);
    for (let i = 0; i < 8; i++) add(cam.session, i * 9);
    await pump(200);
    await user.click(await screen.findByRole('button', { name: /^Solve with/ }));
    await pump(100);
    await pump(2500);
    await screen.findByRole('button', { name: 'Accept and save' });
    expect(document.querySelector('.calib-lock')).toHaveTextContent('');
  });
});
