import { screen, waitFor, within } from '@testing-library/react';
import { afterEach, describe, expect, it, vi } from 'vitest';
import { setup } from './test/harness';
import { MockDaemon } from '../mock/daemon';
import type { TrackingStatus } from './api/types';
import { fallbackLabel, modeLabel, resetLabel, summarize, summaryText } from './lib/tracking';

afterEach(() => vi.unstubAllGlobals());

const FRONT = 'usb-0:1.2';
const HASH = `#/cameras/${encodeURIComponent(FRONT)}`;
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

describe('camera setup: tag tracking switch', () => {
  it('is on by default, and switching it off saves exactly { tracking: { enabled: false } }', async () => {
    const { daemon, user } = await setup({ hash: HASH });
    const sw = await screen.findByRole('switch', { name: 'Tag tracking' });
    expect(sw).toBeChecked();
    expect(screen.getByText(/searches only around tags it already sees/i)).toBeInTheDocument();
    await user.click(sw);
    expect(sw).not.toBeChecked();
    expect(screen.getByText('You have unsaved changes.')).toBeInTheDocument();
    expect(putsTo(daemon, '/config')).toHaveLength(0); // follows the page's save pattern
    await user.click(screen.getByRole('button', { name: 'Save changes' }));
    await waitFor(() => expect(screen.queryByText('You have unsaved changes.')).not.toBeInTheDocument());
    const puts = putsTo(daemon, '/config');
    expect(puts).toHaveLength(1);
    expect(puts[0]!.body).toEqual({ tracking: { enabled: false } });
    expect(screen.getByRole('switch', { name: 'Tag tracking' })).not.toBeChecked();
    // and back on
    await user.click(screen.getByRole('switch', { name: 'Tag tracking' }));
    await user.click(screen.getByRole('button', { name: 'Save changes' }));
    await waitFor(() => expect(putsTo(daemon, '/config')).toHaveLength(2));
    expect(putsTo(daemon, '/config')[1]!.body).toEqual({ tracking: { enabled: true } });
  });

  it('discard puts the switch back', async () => {
    const { user } = await setup({ hash: HASH });
    const sw = await screen.findByRole('switch', { name: 'Tag tracking' });
    await user.click(sw);
    await user.click(screen.getByRole('button', { name: 'Discard' }));
    expect(screen.getByRole('switch', { name: 'Tag tracking' })).toBeChecked();
  });

  it('greys out the advanced tracking fields while tracking is off, but keeps them readable', async () => {
    const { user } = await setup({ hash: HASH });
    await user.click(await screen.findByRole('button', { name: /Advanced detection/ }));
    const group = screen.getByRole('group', { name: 'Tag tracking' });
    const maxRois = within(group).getByLabelText(/Most windows/);
    expect(maxRois).toBeEnabled();
    expect(maxRois).toHaveValue('32');
    expect(within(group).getByText(/Range 1–256/)).toBeInTheDocument();
    await user.click(screen.getByRole('switch', { name: 'Tag tracking' }));
    expect(maxRois).toBeDisabled();
    expect(maxRois).toHaveValue('32');
    expect(within(group).getAllByRole('textbox').every((i) => (i as HTMLInputElement).disabled)).toBe(true);
    expect(within(group).getByText(/switched off/i)).toBeInTheDocument();
  });

  it('saves an advanced value as a minimal nested patch', async () => {
    const { daemon, user } = await setup({ hash: HASH });
    await user.click(await screen.findByRole('button', { name: /Advanced detection/ }));
    const bands = screen.getByLabelText(/Background sweep bands/);
    await user.clear(bands);
    await user.type(bands, '8');
    await user.click(screen.getByRole('button', { name: 'Save changes' }));
    await waitFor(() => expect(putsTo(daemon, '/config')).toHaveLength(1));
    expect(putsTo(daemon, '/config')[0]!.body).toEqual({ tracking: { scanBands: 8 } });
  });

  it('has the work bound, lost-tag search margin and always-re-scan switch, and saves them as a minimal patch', async () => {
    const { daemon, user } = await setup({ hash: HASH });
    await user.click(await screen.findByRole('button', { name: /Advanced detection/ }));
    const group = screen.getByRole('group', { name: 'Tag tracking' });
    expect(within(group).getByLabelText(/Most work per frame/)).toHaveValue('0.85');
    expect(within(group).getByLabelText(/Lost tag search margin/)).toHaveValue('256');
    expect(within(group).getByText(/Range 0.05–1/)).toBeInTheDocument();
    expect(within(group).getAllByText(/Range 0–4096/)).toHaveLength(2); // band overlap and lost tag margin
    const strict = within(group).getByRole('switch', { name: 'Always re-scan a lost tag' });
    expect(strict).not.toBeChecked();
    expect(within(group).getByText(/never missed, but worst-case latency is higher/)).toBeInTheDocument();
    const work = within(group).getByLabelText(/Most work per frame/);
    await user.clear(work);
    await user.type(work, '0.5');
    await user.click(strict);
    await user.click(screen.getByRole('button', { name: 'Save changes' }));
    await waitFor(() => expect(putsTo(daemon, '/config')).toHaveLength(1));
    expect(putsTo(daemon, '/config')[0]!.body).toEqual({ tracking: { maxFrameWork: 0.5, strictRerun: true } });
    await waitFor(() => expect(screen.queryByText('You have unsaved changes.')).not.toBeInTheDocument());
    expect(within(screen.getByRole('group', { name: 'Tag tracking' })).getByRole('switch', { name: 'Always re-scan a lost tag' })).toBeChecked();
  });

  it('refuses an out-of-range advanced value before it is sent', async () => {
    const { daemon, user } = await setup({ hash: HASH });
    await user.click(await screen.findByRole('button', { name: /Advanced detection/ }));
    const rois = screen.getByLabelText(/Most windows/);
    await user.clear(rois);
    await user.type(rois, '999');
    expect(await screen.findByText('At most 256')).toBeInTheDocument();
    expect(screen.getByRole('button', { name: 'Save changes' })).toBeDisabled();
    expect(putsTo(daemon, '/config')).toHaveLength(0);
  });

  it("shows the daemon's 400 message inline and keeps the change so it can be retried", async () => {
    const { daemon, user } = await setup({
      hash: HASH,
      before: (d) => d.faults.push({ match: '/config', method: 'PUT', once: true, res: { status: 400, json: { error: { code: 'invalid', message: 'tracking.maxRois: must be in [1, 128]' } } } }),
    });
    await user.click(await screen.findByRole('switch', { name: 'Tag tracking' }));
    await user.click(screen.getByRole('button', { name: 'Save changes' }));
    expect(await screen.findByText(/tracking\.maxRois: must be in \[1, 128\]/)).toBeInTheDocument();
    expect(screen.getByRole('button', { name: 'Save changes' })).toBeEnabled();
    expect(screen.getByRole('switch', { name: 'Tag tracking' })).not.toBeChecked();
    await user.click(screen.getByRole('button', { name: 'Save changes' }));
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
    const { pump } = await setup({ hash: HASH, before: (d) => (d.trackingPin = 'tracked') });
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
    const { pump } = await setup({ hash: HASH, before: (d) => (d.trackingPin = 'full') });
    await pump(500);
    const card = await readout();
    expect(within(card).getByText('Full scan', { selector: '.status span' })).toBeInTheDocument();
    expect(within(card).getByText(/First frame after a start|No tags were being followed/)).toBeInTheDocument();
  });

  it('shows a fallback full scan, its reason and the fallback column', async () => {
    const { pump } = await setup({ hash: HASH, before: (d) => (d.trackingPin = 'fallback_full') });
    await pump(500);
    const card = await readout();
    expect(within(card).getByText('Fallback full scan')).toBeInTheDocument();
    expect(within(card).getByText('A followed tag was lost')).toBeInTheDocument();
    expect(within(card).getByRole('columnheader', { name: 'Fallback' })).toBeInTheDocument();
  });

  it('says "Off — scanning the whole frame." when tracking is disabled', async () => {
    const { user, daemon, pump } = await setup({ hash: HASH });
    await user.click(await screen.findByRole('switch', { name: 'Tag tracking' }));
    await user.click(screen.getByRole('button', { name: 'Save changes' }));
    await waitFor(() => expect(putsTo(daemon, '/config')).toHaveLength(1));
    await pump(500);
    const card = await readout();
    expect(within(card).getByText('Off — scanning the whole frame.')).toBeInTheDocument();
    expect(within(card).queryByRole('table')).not.toBeInTheDocument();
  });

  it('shows an unknown fallback reason as the raw string', async () => {
    const { pump } = await setup({
      hash: HASH,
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
      hash: HASH,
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
      hash: HASH,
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

  it('renders without any tracking fields (older daemon): no readout, no switch, a plain note, and saving still works', async () => {
    const { daemon, user } = await setup({ hash: HASH, before: (d) => (d.trackingSupported = false) });
    await screen.findByLabelText('Max tag distance (m)');
    expect(screen.queryByRole('region', { name: 'Tag tracking status' })).not.toBeInTheDocument();
    expect(screen.queryByRole('switch', { name: /Tag tracking|Map-guided|search windows/ })).not.toBeInTheDocument();
    expect(screen.getByText(/Tag tracking is not available/)).toBeInTheDocument();
    await user.click(screen.getByRole('button', { name: /Advanced detection/ }));
    expect(screen.queryByRole('group', { name: 'Tag tracking' })).not.toBeInTheDocument();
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
