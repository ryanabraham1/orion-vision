import { screen, waitFor, within } from '@testing-library/react';
import { afterEach, describe, expect, it, vi } from 'vitest';
import { setup } from './test/harness';
import { MockDaemon } from '../mock/daemon';
import type { TrackingStatus } from './api/types';
import { fallbackLabel, modeLabel, resetLabel, summarize, summaryText } from './lib/tracking';

afterEach(() => vi.unstubAllGlobals());

const FRONT = 'usb-0:1.2';
const HASH = `#/cameras/${encodeURIComponent(FRONT)}`;
const DET = `${HASH}?tab=detection`;
const SPEED = `${HASH}?tab=speed`;
const STATS = `${HASH}?tab=stats`;
const putsTo = (d: MockDaemon, part: string) => d.calls.filter((c) => c.method === 'PUT' && c.path.includes(part));

const base: TrackingStatus = {
  enabled: true,
  mode: 'tracked',
  lastFallbackReason: null,
  trackedFraction: 0.9,
  meanPixelFraction: 0.12,
  numTracks: 3,
  fullScansPerS: 6,
  newTags: 4,
  resets: 1,
  lastResetReason: 'stream_start',
  detectUs: { full: { p50: 2400, p99: 3100, n: 30 }, tracked: { p50: 800, p99: 1600, n: 270 }, fallbackFull: null },
};

describe('tag tracking labels', () => {
  it('maps every documented string to words and shows unknown ones raw', () => {
    expect(modeLabel('tracked')).toBe('Tracked');
    expect(modeLabel('full')).toBe('Full scan');
    expect(modeLabel('fallback_full')).toBe('Fallback full scan');
    expect(modeLabel('warp')).toBe('warp');
    expect(modeLabel(null)).toBe('Not running');
    for (const r of ['disabled', 'unsupported', 'first_frame', 'size_changed', 'time_gap', 'time_backwards', 'no_tracks', 'interval', 'too_many_rois', 'roi_area', 'tag_lost', 'not_provable']) {
      const label = fallbackLabel(r);
      expect(label).toBeTruthy();
      expect(label).not.toBe(r);
    }
    for (const r of ['stream_start', 'reconnect', 'mode_change', 'controls', 'frame_gap', 'clock_step', 'calibration', 'allowed_ids', 'detector_config', 'tracking_config']) {
      const label = resetLabel(r);
      expect(label).toBeTruthy();
      expect(label).not.toBe(r);
    }
    expect(fallbackLabel('brand_new_reason')).toBe('brand_new_reason');
    expect(resetLabel('brand_new_reset')).toBe('brand_new_reset');
    expect(fallbackLabel(null)).toBeNull();
    expect(fallbackLabel('none')).toBeNull();
  });

  it('summarises the last second, not the single latest frame', () => {
    expect(summaryText(summarize(base))).toMatch(/^Tracking 3 tags · 12% of frame$/);
    expect(summaryText(summarize({ ...base, mode: 'full', trackedFraction: 0.9 }))).toMatch(/^Tracking 3 tags/); // one full frame in a tracked second
    expect(summaryText(summarize({ ...base, numTracks: 1 }))).toMatch(/^Tracking 1 tag ·/);
    expect(summaryText(summarize({ ...base, mode: 'full', trackedFraction: 0.1 }))).toBe('Full scan');
    expect(summaryText(summarize({ ...base, mode: 'fallback_full', trackedFraction: 0.1 }))).toBe('Full scan (fallback)');
    expect(summaryText(summarize({ ...base, enabled: false }))).toBe('Tracking off');
    expect(summaryText(summarize({ ...base, mode: null, trackedFraction: null }))).toBeNull();
    expect(summaryText(summarize(undefined))).toBeNull();
  });
});

describe('camera setup: speedups', () => {
  const save = async (user: Awaited<ReturnType<typeof setup>>['user']) => user.click(screen.getByRole('button', { name: 'Save changes' }));
  const sw = (name: string | RegExp) => screen.getByRole('switch', { name });

  it('has tracking and map-guided on by default, and turning tracking off saves exactly { tracking: { enabled: false } }', async () => {
    const { daemon, user } = await setup({ hash: SPEED });
    expect(await screen.findByRole('switch', { name: 'Tag tracking' })).toBeChecked();
    expect(sw('Map-guided search')).toBeChecked();
    expect(sw(/^Map-trusted search/)).not.toBeChecked();
    expect(screen.getByText(/The field map predicts where new tags will appear/)).toBeInTheDocument();
    await user.click(sw('Tag tracking'));
    expect(sw('Tag tracking')).not.toBeChecked();
    // what builds on it reads Off and cannot be switched, with the reason in place of the help
    expect(sw('Map-guided search')).not.toBeChecked();
    expect(sw('Map-guided search')).toBeDisabled();
    expect(sw(/^Map-trusted search/)).toBeDisabled();
    expect(screen.getByText('Needs tag tracking.')).toBeInTheDocument();
    expect(screen.queryByText(/The field map predicts where new tags will appear/)).not.toBeInTheDocument();
    expect(screen.getByText('You have unsaved changes.')).toBeInTheDocument();
    expect(putsTo(daemon, '/config')).toHaveLength(0); // follows the page's save pattern
    await save(user);
    await waitFor(() => expect(screen.queryByText('You have unsaved changes.')).not.toBeInTheDocument());
    const puts = putsTo(daemon, '/config');
    expect(puts).toHaveLength(1);
    expect(puts[0]!.body).toEqual({ tracking: { enabled: false } });
    expect(sw('Tag tracking')).not.toBeChecked();
    // and back: map-guided was kept, so it is on again
    await user.click(sw('Tag tracking'));
    expect(sw('Map-guided search')).toBeChecked();
    expect(sw('Map-guided search')).toBeEnabled();
    await save(user);
    await waitFor(() => expect(putsTo(daemon, '/config')).toHaveLength(2));
    expect(putsTo(daemon, '/config')[1]!.body).toEqual({ tracking: { enabled: true } });
  });

  it('gives each switch one line of help, with the longer text behind More', async () => {
    const { user } = await setup({ hash: SPEED });
    const card = (await screen.findByRole('heading', { name: 'Speedups' })).closest('section')!;
    expect(within(card).getByText(/Searches around tags it already sees/)).toBeInTheDocument();
    expect(within(card).queryByText(/a wrong robot pose costs time, not accuracy/)).not.toBeInTheDocument();
    const row = within(card).getByRole('switch', { name: 'Map-guided search' }).closest('.kv') as HTMLElement;
    await user.click(within(row).getByRole('button', { name: 'More' }));
    expect(within(card).getByText(/a wrong robot pose costs time, not accuracy/)).toBeInTheDocument();
  });

  it('discard puts the switches back', async () => {
    const { user } = await setup({ hash: SPEED });
    await user.click(await screen.findByRole('switch', { name: 'Tag tracking' }));
    await user.click(screen.getByRole('button', { name: 'Discard' }));
    expect(sw('Tag tracking')).toBeChecked();
    expect(sw('Map-guided search')).toBeChecked();
  });

  it('lives on the Speed tab, which is kept in the address and across cameras', async () => {
    const { user } = await setup({ hash: HASH });
    expect(await screen.findByRole('tab', { name: 'Image' })).toHaveAttribute('aria-selected', 'true');
    expect(screen.queryByRole('switch', { name: 'Tag tracking' })).not.toBeInTheDocument();
    await user.click(screen.getByRole('tab', { name: 'Speed' }));
    expect(window.location.hash).toContain('tab=speed');
    expect(sw('Tag tracking')).toBeInTheDocument();
    await user.click(screen.getByRole('button', { name: /^rear/ }));
    await waitFor(() => expect(window.location.hash).toMatch(/usb-0%3A1\.3.*tab=speed/));
    expect(await screen.findByRole('tab', { name: 'Speed' })).toHaveAttribute('aria-selected', 'true');
  });

  it('two-core JPEG decode is on by default, and turning it off saves exactly { jpegDecoder: "turbo" }', async () => {
    const { daemon, user } = await setup({ hash: SPEED });
    expect(await screen.findByRole('switch', { name: 'Two-core JPEG decode' })).toBeChecked();
    await user.click(sw('Two-core JPEG decode'));
    await save(user);
    await waitFor(() => expect(putsTo(daemon, '/config')).toHaveLength(1));
    expect(putsTo(daemon, '/config')[0]!.body).toEqual({ jpegDecoder: 'turbo' });
    expect(sw('Two-core JPEG decode')).not.toBeChecked();
    await user.click(sw('Two-core JPEG decode'));
    await save(user);
    await waitFor(() => expect(putsTo(daemon, '/config')).toHaveLength(2));
    expect(putsTo(daemon, '/config')[1]!.body).toEqual({ jpegDecoder: 'parallel' });
  });

  it('an older daemon without jpegDecoder has no such switch', async () => {
    await setup({
      hash: SPEED,
      before: (d) => {
        for (const c of d.cams) delete c.config.jpegDecoder;
      },
    });
    expect(await screen.findByRole('switch', { name: 'Tag tracking' })).toBeInTheDocument();
    expect(screen.queryByRole('switch', { name: 'Two-core JPEG decode' })).not.toBeInTheDocument();
  });

  it('shows where the time of a frame goes and which JPEG decoder is running', async () => {
    const { daemon, user, pump } = await setup({ hash: SPEED });
    await pump(500);
    const card = (await screen.findByRole('heading', { name: 'Frame time now' })).closest('section')!;
    const row = (k: string) => (within(card).getByText(k).closest('.kv') as HTMLElement).textContent ?? '';
    const decodeMs = () => Number(/([\d.]+) ms/.exec(row('JPEG decode'))![1]);
    expect(row('JPEG decoder in use')).toMatch(/Two cores/);
    expect(row('Tag detection')).toMatch(/[\d.]+ ms/);
    expect(row('Whole frame, exposure to robot')).toMatch(/[\d.]+ ms/);
    const before = decodeMs();
    await user.click(sw('Two-core JPEG decode'));
    await save(user);
    await waitFor(() => expect(putsTo(daemon, '/config')).toHaveLength(1));
    await pump(500);
    await waitFor(() => expect(row('JPEG decoder in use')).toMatch(/Standard/));
    expect(decodeMs()).toBeGreaterThan(before);
  });

  it('the Detection tab shows only the tuning of the switches that are on, and none with tracking off', async () => {
    const { user } = await setup({ hash: DET });
    const flip = async (name: string | RegExp) => {
      await user.click(screen.getByRole('tab', { name: 'Speed' }));
      await user.click(sw(name));
      await user.click(screen.getByRole('tab', { name: 'Detection' }));
    };
    await user.click(await screen.findByRole('button', { name: /Tracking tuning/ }));
    const group = () => screen.getByRole('group', { name: 'Tracking tuning' });
    expect(within(group()).getByLabelText(/Most windows/)).toHaveValue('32');
    expect(within(group()).getByLabelText(/Robot pose error/)).toBeInTheDocument();
    expect(within(group()).queryByLabelText(/Safety scan when trusting the map/)).not.toBeInTheDocument();
    await flip(/^Map-trusted search/);
    expect(within(group()).getByLabelText(/Safety scan when trusting the map/)).toBeInTheDocument();
    await flip('Map-guided search'); // off, and map-trusted with it
    expect(within(group()).queryByLabelText(/Robot pose error/)).not.toBeInTheDocument();
    expect(within(group()).queryByLabelText(/Safety scan when trusting the map/)).not.toBeInTheDocument();
    expect(within(group()).getByLabelText(/Most windows/)).toBeInTheDocument();
    await flip('Tag tracking');
    expect(screen.queryByRole('button', { name: /Tracking tuning/ })).not.toBeInTheDocument();
  });

  it('saves an advanced value as a minimal nested patch', async () => {
    const { daemon, user } = await setup({ hash: DET });
    await user.click(await screen.findByRole('button', { name: /Tracking tuning/ }));
    const bands = screen.getByLabelText(/Background sweep bands/);
    await user.clear(bands);
    await user.type(bands, '8');
    await save(user);
    await waitFor(() => expect(putsTo(daemon, '/config')).toHaveLength(1));
    expect(putsTo(daemon, '/config')[0]!.body).toEqual({ tracking: { scanBands: 8 } });
  });

  it('counts values changed from the defaults and resets them', async () => {
    const { user } = await setup({ hash: DET });
    await user.click(await screen.findByRole('button', { name: /Tracking tuning/ }));
    const group = screen.getByRole('group', { name: 'Tracking tuning' });
    expect(within(group).getByText(/^All \d+ values at their defaults\.$/)).toBeInTheDocument();
    const rois = within(group).getByLabelText(/Most windows/);
    await user.clear(rois);
    await user.type(rois, '10');
    expect(screen.getByRole('button', { name: /Tracking tuning · 1 changed/ })).toBeInTheDocument();
    expect(within(group).getByText(/^1 of \d+ values changed from the default\.$/)).toBeInTheDocument();
    await user.click(within(group).getByRole('button', { name: 'Reset to defaults' }));
    expect(rois).toHaveValue('32');
    expect(screen.queryByText('You have unsaved changes.')).not.toBeInTheDocument();
  });

  it('has the work bound, lost-tag search margin and always-re-scan switch, and saves them as a minimal patch', async () => {
    const { daemon, user } = await setup({ hash: DET });
    await user.click(await screen.findByRole('button', { name: /Tracking tuning/ }));
    const group = screen.getByRole('group', { name: 'Tracking tuning' });
    expect(within(group).getByLabelText(/Most work per frame/)).toHaveValue('0.85');
    expect(within(group).getByLabelText(/Lost tag search margin/)).toHaveValue('256');
    const strict = within(group).getByRole('switch', { name: 'Always re-scan a lost tag' });
    expect(strict).not.toBeChecked();
    expect(within(group).getByText(/never missed, but worst-case latency is higher/)).toBeInTheDocument();
    const work = within(group).getByLabelText(/Most work per frame/);
    await user.clear(work);
    await user.type(work, '0.5');
    await user.click(strict);
    await save(user);
    await waitFor(() => expect(putsTo(daemon, '/config')).toHaveLength(1));
    expect(putsTo(daemon, '/config')[0]!.body).toEqual({ tracking: { maxFrameWork: 0.5, strictRerun: true } });
    await waitFor(() => expect(screen.queryByText('You have unsaved changes.')).not.toBeInTheDocument());
    expect(within(screen.getByRole('group', { name: 'Tracking tuning' })).getByRole('switch', { name: 'Always re-scan a lost tag' })).toBeChecked();
  });

  it('refuses an out-of-range advanced value before it is sent, and flags its tab', async () => {
    const { daemon, user } = await setup({ hash: DET });
    await user.click(await screen.findByRole('button', { name: /Tracking tuning/ }));
    const rois = screen.getByLabelText(/Most windows/);
    await user.clear(rois);
    await user.type(rois, '999');
    expect(await screen.findByText('At most 256')).toBeInTheDocument();
    expect(screen.getByRole('button', { name: 'Save changes' })).toBeDisabled();
    expect(screen.getByRole('tab', { name: 'Detection (needs attention)' })).toBeInTheDocument();
    await user.click(screen.getByRole('tab', { name: 'Image' }));
    expect(screen.getByRole('button', { name: 'Save changes' })).toBeDisabled(); // the hidden tab still counts
    expect(putsTo(daemon, '/config')).toHaveLength(0);
  });

  it("shows the daemon's 400 message inline and keeps the change so it can be retried", async () => {
    const { daemon, user } = await setup({
      hash: SPEED,
      before: (d) => d.faults.push({ match: '/config', method: 'PUT', once: true, res: { status: 400, json: { error: { code: 'invalid', message: 'tracking.maxRois: must be in [1, 128]' } } } }),
    });
    await user.click(await screen.findByRole('switch', { name: 'Tag tracking' }));
    await save(user);
    expect(await screen.findByText(/tracking\.maxRois: must be in \[1, 128\]/)).toBeInTheDocument();
    expect(screen.getByRole('button', { name: 'Save changes' })).toBeEnabled();
    expect(sw('Tag tracking')).not.toBeChecked();
    await save(user);
    await waitFor(() => expect(screen.queryByText('You have unsaved changes.')).not.toBeInTheDocument());
    expect(putsTo(daemon, '/config')).toHaveLength(2);
  });

  it('the mock itself rejects out-of-range tracking values with a 400 naming the field', () => {
    const d = new MockDaemon();
    const put = (tracking: unknown) => d.handle({ method: 'PUT', path: `/api/v1/cameras/${encodeURIComponent(FRONT)}/config`, query: new URLSearchParams(), body: { tracking } });
    for (const [k, v] of [
      ['maxRois', 300],
      ['maxRois', 0],
      ['scanBands', 65],
      ['roiMargin', 11],
      ['maxRoiAreaFraction', 0],
      ['maxFrameWork', 0.01],
      ['maxFrameWork', 1.5],
      ['lostSearchPx', 5000],
      ['lostSearchPx', 1.5],
      ['maxFrameGapUs', 10],
      ['fullScanInterval', 1.5],
    ] as const) {
      const r = put({ [k]: v });
      expect(r.status, `${k}=${v}`).toBe(400);
      expect(JSON.stringify(r.json)).toContain(`tracking.${k}`);
    }
    expect(put({ enabled: 'yes' }).status).toBe(400);
    expect(put({ strictRerun: 'yes' }).status).toBe(400);
    expect(put({ strictRerun: true, maxFrameWork: 0.5, lostSearchPx: 100 }).status).toBe(200);
    expect(put({ maxRois: 64, enabled: false }).status).toBe(200);
  });
});

describe('camera setup: tracking readout', () => {
  const readout = () => screen.findByRole('region', { name: 'Tag tracking status' });

  it('shows a tracked second with the detect times side by side', async () => {
    const { pump } = await setup({ hash: STATS, before: (d) => (d.trackingPin = 'tracked') });
    await pump(500);
    const card = await readout();
    expect(within(card).getByText('Tracked', { selector: '.status span' })).toBeInTheDocument();
    expect(within(card).getByText(/^9\d%$/)).toBeInTheDocument(); // frames tracked
    expect(within(card).getByText('Frames tracked, last second')).toBeInTheDocument();
    expect(within(card).getByText(/of frame/)).toBeInTheDocument();
    expect(within(card).getByText('Tags followed')).toBeInTheDocument();
    const table = within(card).getByRole('table');
    expect(within(table).getByRole('columnheader', { name: 'Tracked' })).toBeInTheDocument();
    expect(within(table).getByRole('columnheader', { name: 'Full scan' })).toBeInTheDocument();
    expect(within(table).queryByRole('columnheader', { name: 'Fallback' })).not.toBeInTheDocument();
    const rows = within(table).getAllByRole('row');
    expect(within(rows[1]!).getAllByRole('cell').map((c) => c.textContent)).toEqual(['0.78', '2.40']);
    expect(within(rows[2]!).getAllByRole('cell').map((c) => c.textContent)).toEqual(['1.65', '3.15']);
    expect(within(card).getByText(/Tracked frames need 3\.1× less detect time/)).toBeInTheDocument();
  });

  it('shows a full scan with its reason in words', async () => {
    const { pump } = await setup({ hash: STATS, before: (d) => (d.trackingPin = 'full') });
    await pump(500);
    const card = await readout();
    expect(within(card).getByText('Full scan', { selector: '.status span' })).toBeInTheDocument();
    expect(within(card).getByText(/First frame after a start|No tags were being followed/)).toBeInTheDocument();
  });

  it('shows a fallback full scan, its reason and the fallback column', async () => {
    const { pump } = await setup({ hash: STATS, before: (d) => (d.trackingPin = 'fallback_full') });
    await pump(500);
    const card = await readout();
    expect(within(card).getByText('Fallback full scan')).toBeInTheDocument();
    expect(within(card).getByText('A followed tag was lost')).toBeInTheDocument();
    expect(within(card).getByRole('columnheader', { name: 'Fallback' })).toBeInTheDocument();
  });

  it('says "Off — scanning the whole frame." when tracking is disabled', async () => {
    const { user, daemon, pump } = await setup({ hash: SPEED });
    await user.click(await screen.findByRole('switch', { name: 'Tag tracking' }));
    await user.click(screen.getByRole('button', { name: 'Save changes' }));
    await waitFor(() => expect(putsTo(daemon, '/config')).toHaveLength(1));
    await pump(500);
    await user.click(screen.getByRole('tab', { name: 'Stats' }));
    const card = await readout();
    expect(within(card).getByText('Off — scanning the whole frame.')).toBeInTheDocument();
    expect(within(card).queryByRole('table')).not.toBeInTheDocument();
  });

  it('shows an unknown fallback reason as the raw string', async () => {
    const { pump } = await setup({
      hash: STATS,
      before: (d) => {
        d.trackingPin = 'fallback_full';
        const orig = (d as unknown as { trackNow: (c: unknown, t: number) => { reason: string | null } }).trackNow.bind(d);
        (d as unknown as { trackNow: unknown }).trackNow = (c: unknown, t: number) => ({ ...orig(c, t), reason: 'cosmic_ray' });
      },
    });
    await pump(500);
    expect(within(await readout()).getByText('cosmic_ray')).toBeInTheDocument();
  });

  it('shows the lost-tag totals when the daemon reports them', async () => {
    const { pump } = await setup({
      hash: STATS,
      before: (d) => {
        d.trackingPin = 'tracked';
        const orig = (d as unknown as { trackingStatus: (...a: unknown[]) => TrackingStatus }).trackingStatus.bind(d);
        (d as unknown as { trackingStatus: unknown }).trackingStatus = (...a: unknown[]) => ({ ...orig(...a), lostTags: 5, researchRois: 7 });
      },
    });
    await pump(500);
    const card = await readout();
    expect(within(card).getByText('Tags lost, since start').nextElementSibling).toHaveTextContent('5');
    expect(within(card).getByText('Lost-tag searches, since start').nextElementSibling).toHaveTextContent('7');
  });

  it('shows no lost-tag rows when the daemon does not report them', async () => {
    const { pump } = await setup({
      hash: STATS,
      before: (d) => {
        d.trackingPin = 'tracked';
        const orig = (d as unknown as { trackingStatus: (...a: unknown[]) => TrackingStatus }).trackingStatus.bind(d);
        (d as unknown as { trackingStatus: unknown }).trackingStatus = (...a: unknown[]) => {
          const { lostTags: _l, researchRois: _r, ...rest } = orig(...a);
          return rest;
        };
      },
    });
    await pump(500);
    const card = await readout();
    expect(within(card).getByText('Tags followed')).toBeInTheDocument();
    expect(within(card).queryByText('Tags lost, since start')).not.toBeInTheDocument();
    expect(within(card).queryByText('Lost-tag searches, since start')).not.toBeInTheDocument();
  });

  it('renders without any tracking fields (older daemon): no readout, no tracking switches, a plain note, and saving still works', async () => {
    const { daemon, user } = await setup({ hash: SPEED, before: (d) => (d.trackingSupported = false) });
    expect(await screen.findByText(/Tag tracking is not available/)).toBeVisible();
    expect(screen.queryByRole('switch', { name: 'Tag tracking' })).not.toBeInTheDocument();
    expect(screen.queryByRole('switch', { name: 'Map-guided search' })).not.toBeInTheDocument();
    expect(screen.getByRole('switch', { name: 'Two-core JPEG decode' })).toBeInTheDocument();
    await user.click(screen.getByRole('tab', { name: 'Detection' }));
    expect(screen.queryByRole('button', { name: /Tracking tuning/ })).not.toBeInTheDocument();
    await user.click(screen.getByRole('tab', { name: 'Stats' }));
    expect(screen.queryByRole('region', { name: 'Tag tracking status' })).not.toBeInTheDocument();
    expect(screen.queryByRole('switch', { name: /search windows/ })).not.toBeInTheDocument();
    await user.click(screen.getByRole('tab', { name: 'Mounting & pose' }));
    const dist = screen.getByLabelText('Max tag distance (m)');
    await user.clear(dist);
    await user.type(dist, '7');
    await user.click(screen.getByRole('button', { name: 'Save changes' }));
    await waitFor(() => expect(putsTo(daemon, '/config')).toHaveLength(1));
    expect(putsTo(daemon, '/config')[0]!.body).toEqual({ pose: { maxTagDistanceM: 7 } });
  });
});

describe('overview: tracking line', () => {
  const line = async () => {
    const front = await screen.findByRole('region', { name: 'Camera front' });
    return front.querySelector('.cam-track');
  };

  it('says how many tags are tracked and how much of the frame is processed', async () => {
    const { pump } = await setup({ before: (d) => (d.trackingPin = 'tracked') });
    await pump(500);
    await waitFor(async () => expect((await line())?.textContent).toMatch(/^Tracking \d+ tags? · \d+% of frame$/));
    // the latency breakdown is still there
    const front = screen.getByRole('region', { name: 'Camera front' });
    expect(within(front).getByRole('img', { name: /Latency breakdown by stage/ })).toBeInTheDocument();
  });

  it('says "Full scan" and "Tracking off"', async () => {
    const { pump, daemon } = await setup({ before: (d) => (d.trackingPin = 'full') });
    await pump(500);
    await waitFor(async () => expect((await line())?.textContent).toBe('Full scan'));
    daemon.cams.find((c) => c.id === FRONT)!.config.tracking!.enabled = false;
    await pump(500);
    await waitFor(async () => expect((await line())?.textContent).toBe('Tracking off'));
  });

  it('adds nothing on an older daemon', async () => {
    const { pump } = await setup({ before: (d) => (d.trackingSupported = false) });
    await pump(500);
    await screen.findByRole('region', { name: 'Camera front' });
    expect(await line()).toBeNull();
  });
});
