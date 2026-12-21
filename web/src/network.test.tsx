import { act, fireEvent, screen, waitFor, within } from '@testing-library/react';
import { afterEach, describe, expect, it, vi } from 'vitest';
import { setup } from './test/harness';
import { MockDaemon } from '../mock/daemon';
import type { FrameResult, NetworkStatus, NetworkStream } from './api/types';
import { budgetWording, fieldModeIndicator, limitingText, presetOf, reducedCaption, refusalText, streamFor, streamPatch, usageLevel, withPreset } from './lib/network';
import { drawSearch } from './ui/Preview';
import type { FakeEventSource } from './test/harness';

afterEach(() => vi.unstubAllGlobals());

const FRONT = 'usb-0:1.2';
const CAM_HASH = `#/cameras/${encodeURIComponent(FRONT)}`;
const putsTo = (d: MockDaemon, part: string) => d.calls.filter((c) => c.method === 'PUT' && c.path.includes(part));
const base = new MockDaemon().statusJson().network!;
const net = (over: Partial<NetworkStatus> = {}, usage: Partial<NetworkStatus['usage']> = {}): NetworkStatus => ({ ...base, ...over, usage: { ...base.usage, ...usage } });
const field = (reason: NetworkStatus['fieldMode']['reason'], active: boolean) => ({ ...base.fieldMode, active, reason, setting: 'auto' as const, fmsAttached: reason === 'fms_attached' });

describe('bandwidth wording and levels (lib/network)', () => {
  it('says which budget is in force and why', () => {
    expect(budgetWording(net({ fieldMode: field('fms_attached', true), budgetMbps: 4 })).basis).toBe('Field budget: robot reports a field connection');
    expect(budgetWording(net({ fieldMode: field('forced_on', true), budgetMbps: 4 })).basis).toBe('Field budget: field mode is always on');
    expect(budgetWording(net({ fieldMode: field('fms_not_attached', false), budgetMbps: null }))).toEqual({ basis: 'Home: no limit', why: 'The robot reports no field connection' });
    expect(budgetWording(net({ fieldMode: field('no_fms_topic', false), budgetMbps: 8 })).basis).toBe('Home budget 8.0 Mbit/s');
    expect(budgetWording(net({ fieldMode: field('brand_new_reason', true), budgetMbps: 4 })).basis).toBe('Field budget: brand_new_reason'); // unknown strings are shown raw
  });

  it('warns at 85 % of the budget and above 7 Mbit/s in any mode, and not before', () => {
    const f = field('forced_on', true);
    expect(usageLevel(net({ fieldMode: f, budgetMbps: 4 }, { totalMbps: 3.3 })).tone).toBe('ok'); // 82 %
    expect(usageLevel(net({ fieldMode: f, budgetMbps: 4 }, { totalMbps: 3.4 })).tone).toBe('warn'); // exactly 85 %
    expect(usageLevel(net({ fieldMode: f, budgetMbps: 4 }, { totalMbps: 4.2 })).text).toBe('Over the budget');
    expect(usageLevel(net({ fieldMode: field('fms_not_attached', false), budgetMbps: null }, { totalMbps: 6.9 })).warn).toBe(false);
    const high = usageLevel(net({ fieldMode: field('fms_not_attached', false), budgetMbps: null }, { totalMbps: 9 }));
    expect(high.tone).toBe('bad');
    expect(high.text).toBe('Above the 7 Mbit/s field limit');
    expect(high.detail).toMatch(/Fine at home/);
    expect(usageLevel(net({ fieldMode: f, budgetMbps: 20 }, { totalMbps: 7.5 })).tone).toBe('bad'); // a big budget does not hide the field limit
    expect(usageLevel(net({ budgetMbps: 4 }, { totalMbps: 99 })).fraction).toBe(1); // the meter never overflows
  });

  it('names the sidebar indicator only while field mode is active', () => {
    expect(fieldModeIndicator(undefined)).toBeNull();
    expect(fieldModeIndicator(net({ fieldMode: field('fms_not_attached', false) }))).toBeNull();
    expect(fieldModeIndicator(net({ fieldMode: field('fms_attached', true), budgetMbps: 4 }, { totalMbps: 1 }))).toEqual({ text: 'Field mode · 4 Mbit/s', tone: 'neutral' });
    expect(fieldModeIndicator(net({ fieldMode: field('fms_attached', true), budgetMbps: 4 }, { totalMbps: 3.8 }))?.tone).toBe('warn');
  });

  it('the limiting line and the effective-vs-requested caption', () => {
    expect(limitingText(net({ limited: false }))).toBeNull();
    expect(limitingText(net({ limited: true, budgetMbps: 4 }))).toBe('Limiting previews to stay under 4.0 Mbit/s');
    const s: NetworkStream = { camera: FRONT, client: '10.0.0.5', loopback: false, requested: { fps: 30, scale: 2, quality: 70 }, effective: { fps: 8, scale: 5, quality: 70 }, mbps: 0.5 };
    expect(reducedCaption(s, { width: 1600, height: 1200 })).toBe('Showing 320×240 at 8 fps, reduced to fit the budget');
    expect(reducedCaption({ ...s, effective: s.requested }, { width: 1600, height: 1200 })).toBeNull();
    expect(reducedCaption({ ...s, loopback: true }, { width: 1600, height: 1200 })).toBeNull(); // loopback is never limited
    expect(reducedCaption(undefined, null)).toBeNull();
    expect(reducedCaption(s, null)).toBe('Showing 1/5 size at 8 fps, reduced to fit the budget'); // mode unknown: still honest
    // several viewers: the most reduced stream of the camera is the one that is described
    const other = { ...s, effective: { fps: 15, scale: 3, quality: 70 } };
    expect(streamFor(net({ streams: [other, s] }), FRONT)).toBe(s);
    expect(streamFor(net({ streams: [s] }), 'usb-0:1.3')).toBeUndefined();
  });

  it('puts a named preset alone in the patch, so the daemon cannot read the filled numbers as direct edits', () => {
    const stream = { maxFps: 30, scale: 2, quality: 70, overlay: false, preset: 'high' as const };
    const low = withPreset(stream, 'low');
    expect(low).toMatchObject({ preset: 'low', maxFps: 10, scale: 4, quality: 50 });
    expect(streamPatch({ stream: { preset: 'low', maxFps: 10, scale: 4, quality: 50 } })).toEqual({ stream: { preset: 'low' } });
    expect(streamPatch({ stream: { preset: 'custom', maxFps: 20 } })).toEqual({ stream: { preset: 'custom', maxFps: 20 } });
    expect(streamPatch({ stream: { maxFps: 20 } })).toEqual({ stream: { maxFps: 20 } });
    expect(streamPatch({ nickname: 'x' })).toEqual({ nickname: 'x' });
    expect(presetOf({ maxFps: 15, scale: 2, quality: 60 })).toBe('medium'); // no preset from the daemon: matched by its numbers
    expect(presetOf({ maxFps: 17, scale: 2, quality: 60 })).toBe('custom');
  });

  it('words a refused preview', () => {
    expect(refusalText({ code: 'bandwidth', message: 'budget used up' })).toEqual({ title: 'Preview paused to protect the bandwidth budget', detail: 'budget used up' });
    expect(refusalText({ code: 'busy', message: '' }).title).toBe('Too many previews are open');
    expect(refusalText({ code: 'weird', message: 'x' })).toEqual({ title: 'Preview unavailable', detail: 'x' });
  });
});

describe('Settings: network bandwidth card', () => {
  it('shows the three field modes, explains only the chosen one, and saves the choice as a minimal network patch', async () => {
    const { daemon, user } = await setup({ hash: '#/settings' });
    const group = await screen.findByRole('group', { name: 'Field mode' });
    const auto = within(group).getByRole('radio', { name: 'Auto' });
    expect(auto).toBeChecked();
    expect(within(group).getByText(/while the robot reports that it is on a field; home budget otherwise/i)).toBeInTheDocument();
    expect(within(group).queryByText(/rehearse at home/i)).not.toBeInTheDocument();
    expect(within(group).getByText(/Robot reports: nothing yet/)).toBeInTheDocument();
    await user.click(within(group).getByRole('radio', { name: 'Always on' }));
    expect(within(group).getByText(/rehearse at home, or if your robot code does not report the field/i)).toBeInTheDocument();
    expect(within(group).queryByText(/home budget otherwise/i)).not.toBeInTheDocument();
    expect(screen.getByText('You have unsaved changes.')).toBeInTheDocument();
    expect(putsTo(daemon, '/settings')).toHaveLength(0);
    await user.click(screen.getByRole('button', { name: 'Save changes' }));
    await waitFor(() => expect(putsTo(daemon, '/settings')).toHaveLength(1));
    expect((putsTo(daemon, '/settings')[0]!.body as { network: unknown }).network).toEqual({ fieldMode: 'on' });
    expect(daemon.settings.network?.fieldMode).toBe('on');
    expect(await screen.findByText('Settings saved')).toBeInTheDocument();
    expect(within(await screen.findByRole('group', { name: 'Field mode' })).getByRole('radio', { name: 'Always on' })).toBeChecked();
    // the daemon now says the competition budget is in force because it was forced
    await act(async () => {});
  });

  it('Always off and Auto are sent the same way; discard puts the choice back', async () => {
    const { daemon, user } = await setup({ hash: '#/settings' });
    const group = await screen.findByRole('group', { name: 'Field mode' });
    await user.click(within(group).getByRole('radio', { name: 'Always off' }));
    await user.click(screen.getByRole('button', { name: 'Discard' }));
    expect(within(group).getByRole('radio', { name: 'Auto' })).toBeChecked();
    await user.click(within(group).getByRole('radio', { name: 'Always off' }));
    await user.click(screen.getByRole('button', { name: 'Save changes' }));
    await waitFor(() => expect(daemon.settings.network?.fieldMode).toBe('off'));
    expect((putsTo(daemon, '/settings')[0]!.body as { network: unknown }).network).toEqual({ fieldMode: 'off' });
  });

  it('saves the budgets and the advanced rates; an empty home budget means unlimited and an empty NT rate means every frame', async () => {
    const { daemon, user } = await setup({ hash: '#/settings', before: (d) => (d.settings.network = { fieldMode: 'auto', competitionBudgetMbps: 4, homeBudgetMbps: 10, sseFrameHz: 10, ntConvenienceHz: 5 }) });
    const comp = await screen.findByLabelText('Field budget (Mbit/s)');
    expect(comp).toHaveValue('4');
    expect(screen.getByText(/Keep it below the 7 Mbit\/s field limit/)).toBeInTheDocument();
    await user.clear(comp);
    await user.type(comp, '5.5');
    await user.clear(screen.getByLabelText('Home budget (Mbit/s)'));
    await user.click(screen.getByRole('button', { name: 'Advanced' }));
    const sse = screen.getByLabelText('Dashboard event rate (per second)');
    await user.clear(sse);
    await user.type(sse, '20');
    await user.clear(screen.getByLabelText('NetworkTables convenience rate (Hz)'));
    await user.click(screen.getByRole('button', { name: 'Save changes' }));
    await waitFor(() => expect(putsTo(daemon, '/settings')).toHaveLength(1));
    expect((putsTo(daemon, '/settings')[0]!.body as { network: unknown }).network).toEqual({ competitionBudgetMbps: 5.5, homeBudgetMbps: null, sseFrameHz: 20, ntConvenienceHz: null });
    expect(daemon.settings.network).toEqual({ fieldMode: 'auto', competitionBudgetMbps: 5.5, homeBudgetMbps: null, sseFrameHz: 20, ntConvenienceHz: null });
  });

  it('warns (without blocking) when the field budget is not below the field limit', async () => {
    const { user } = await setup({ hash: '#/settings' });
    const comp = await screen.findByLabelText('Field budget (Mbit/s)');
    await user.clear(comp);
    await user.type(comp, '8');
    expect(screen.getByText('This is at or above the field limit.')).toBeInTheDocument();
    expect(screen.getByRole('button', { name: 'Save changes' })).toBeEnabled();
  });

  it('refuses out-of-range values before anything is sent, and opens Advanced to show the problem', async () => {
    const { daemon, user } = await setup({ hash: '#/settings' });
    const comp = await screen.findByLabelText('Field budget (Mbit/s)');
    await user.clear(comp);
    await user.type(comp, '0.1');
    expect(await screen.findByText('Enter a number from 0.5 to 100')).toBeInTheDocument();
    expect(comp).toHaveAttribute('aria-invalid', 'true');
    expect(screen.getByRole('button', { name: 'Save changes' })).toBeDisabled();
    await user.clear(comp);
    await user.type(comp, '4');
    await user.click(screen.getByRole('button', { name: 'Advanced' }));
    const sse = screen.getByLabelText('Dashboard event rate (per second)');
    await user.clear(sse);
    await user.type(sse, '31');
    expect(await screen.findByText('Enter a whole number from 1 to 30')).toBeInTheDocument();
    await user.click(screen.getByRole('button', { name: 'Advanced' })); // cannot be closed on a problem
    expect(screen.getByLabelText('Dashboard event rate (per second)')).toBeInTheDocument();
    await user.clear(sse);
    await user.type(sse, '2.5');
    expect(await screen.findByText('Enter a whole number from 1 to 30')).toBeInTheDocument();
    const home = screen.getByLabelText('Home budget (Mbit/s)');
    await user.type(home, '2000');
    expect(await screen.findByText(/Enter a number from 0.5 to 1000, or leave empty/)).toBeInTheDocument();
    expect(putsTo(daemon, '/settings')).toHaveLength(0);
  });

  it("shows the daemon's 400 under the field it names, not in the bar, until the text changes", async () => {
    const { daemon, user } = await setup({ hash: '#/settings' });
    daemon.faults.push({ match: '/settings', method: 'PUT', once: true, res: { status: 400, json: { error: { code: 'invalid', message: 'network.competitionBudgetMbps: must be a number in [0.5, 100]' } } } });
    const comp = await screen.findByLabelText('Field budget (Mbit/s)');
    await user.clear(comp);
    await user.type(comp, '6');
    await user.click(screen.getByRole('button', { name: 'Save changes' }));
    expect(await screen.findByText('must be a number in [0.5, 100]')).toBeInTheDocument(); // the field name is dropped: the label says it
    expect(comp).toHaveAttribute('aria-invalid', 'true');
    expect(screen.queryByText(/Could not save/)).not.toBeInTheDocument();
    await user.type(comp, '1');
    expect(screen.queryByText('must be a number in [0.5, 100]')).not.toBeInTheDocument();
  });

  it('the mock itself answers a bad network value with a 400 naming the field', () => {
    const d = new MockDaemon();
    const put = (network: unknown) => d.handle({ method: 'PUT', path: '/api/v1/settings', query: new URLSearchParams(), body: { network } });
    for (const [k, v] of [
      ['competitionBudgetMbps', 0.4],
      ['competitionBudgetMbps', 101],
      ['homeBudgetMbps', 1001],
      ['sseFrameHz', 0],
      ['sseFrameHz', 2.5],
      ['ntConvenienceHz', -1],
      ['ntConvenienceHz', 121],
      ['fieldMode', 'maybe'],
    ] as const) {
      const r = put({ [k]: v });
      expect(r.status, `${k}=${v}`).toBe(400);
      expect(JSON.stringify(r.json)).toContain(`network.${k}`);
    }
    expect(put({ homeBudgetMbps: null, ntConvenienceHz: null }).status).toBe(200);
  });
});

describe('usage readout', () => {
  const emit = (es: () => FakeEventSource, d: MockDaemon, n: Partial<NetworkStatus>, usage: Partial<NetworkStatus['usage']> = {}) =>
    act(async () => {
      const st = d.statusJson();
      es().emit('status', { ...st, network: { ...st.network!, ...n, usage: { ...st.network!.usage, ...usage } } });
    });
  const meter = () => screen.getByRole('meter', { name: 'Bandwidth in use' });

  it('at home with no limit: a meter against the 7 Mbit/s field limit, the home explanation, no sidebar indicator', async () => {
    await setup({ hash: '#/settings' });
    expect(await screen.findByText('Home: no limit')).toBeInTheDocument();
    expect(document.querySelector('.bw-basis')).toHaveTextContent('Home: no limit · Robot code does not report the field');
    expect(meter()).toHaveAttribute('aria-valuemax', '7');
    expect(screen.getByText('No limit set')).toBeInTheDocument();
    const rows = screen.getByRole('group', { name: /Bandwidth by kind/ });
    for (const k of ['Previews', 'Dashboard events', 'API', 'NetworkTables']) expect(within(rows).getByText(k)).toBeInTheDocument();
    expect(screen.queryByTestId('field-mode-indicator')).not.toBeInTheDocument();
  });

  it('on a field (FMS attached): the competition budget, a meter of that budget and the sidebar indicator', async () => {
    const { daemon, pump } = await setup({ hash: '#/settings', before: (d) => (d.fmsAttached = true) });
    await pump(300);
    expect(await screen.findByText('Field budget: robot reports a field connection')).toBeInTheDocument();
    expect(meter()).toHaveAttribute('aria-valuemax', '4');
    expect(meter().getAttribute('aria-valuetext')).toMatch(/of 4\.0 megabits per second/);
    expect(screen.getByText('Within the budget')).toBeInTheDocument();
    expect(within(screen.getByTestId('field-mode-indicator')).getByText('Field mode · 4 Mbit/s')).toBeInTheDocument();
    expect(screen.getByText('Robot reports: connected to a field')).toBeInTheDocument();
    // the FMS hook flips it back
    daemon.fmsAttached = false;
    await pump(300);
    expect(await screen.findByText('Home: no limit')).toBeInTheDocument();
    expect(screen.queryByTestId('field-mode-indicator')).not.toBeInTheDocument();
  });

  it('forced on says so', async () => {
    const { daemon, pump } = await setup({ hash: '#/settings' });
    daemon.settings.network!.fieldMode = 'on';
    await pump(300);
    expect(await screen.findByText('Field budget: field mode is always on')).toBeInTheDocument();
    expect(screen.getByTestId('field-mode-indicator')).toBeInTheDocument();
  });

  it('while the daemon limits previews: the plain text status and its reason', async () => {
    const { daemon, es, pump } = await setup({ hash: '#/settings', before: (d) => (d.settings.network!.fieldMode = 'on') });
    const o = daemon.openStream(FRONT, new URLSearchParams('fps=30&scale=2&quality=70'));
    expect('stream' in o).toBe(true);
    await pump(300);
    expect(await screen.findByText('Limiting previews to stay under 4.0 Mbit/s')).toBeInTheDocument();
    expect(screen.getByText(/1 preview reduced to \d+ fps \/ scale \d/)).toBeInTheDocument();
    expect(within(screen.getByTestId('field-mode-indicator')).getByText('Previews are being limited')).toBeInTheDocument();
    await emit(es, daemon, { limited: false, limitedReason: null });
    expect(screen.queryByText(/Limiting previews/)).not.toBeInTheDocument();
  });

  it('warns in status colour and words near the budget, over it, and above the field limit', async () => {
    const { daemon, es } = await setup({ hash: '#/settings', before: (d) => (d.settings.network!.fieldMode = 'on') });
    await emit(es, daemon, { budgetMbps: 4 }, { totalMbps: 3.6, previewMbps: 3 });
    expect(await screen.findByText('Close to the budget')).toBeInTheDocument();
    expect(document.querySelector('.bw .status.warn')).not.toBeNull();
    expect(meter()).toHaveAttribute('aria-valuenow', '3.6');
    await emit(es, daemon, { budgetMbps: 4 }, { totalMbps: 4.5 });
    expect(await screen.findByText('Over the budget')).toBeInTheDocument();
    await emit(es, daemon, { budgetMbps: null, fieldMode: field('forced_off', false) }, { totalMbps: 9.2 });
    expect(await screen.findByText('Above the 7 Mbit/s field limit')).toBeInTheDocument();
    expect(document.querySelector('.bw .status.bad')).not.toBeNull();
    expect(screen.getByText(/Fine at home, but the field radio drops traffic above 7/)).toBeInTheDocument();
    expect(meter()).toHaveAttribute('aria-valuenow', '7'); // the meter stops at full
  });

  it('Overview carries a compact version in the System card, with the breakdown folded away', async () => {
    const { user } = await setup({ hash: '#/', before: (d) => (d.fmsAttached = true) });
    const sys = (await screen.findByRole('heading', { name: 'System' })).closest('section') as HTMLElement;
    expect(within(sys).getByText('Bandwidth')).toBeInTheDocument();
    expect(within(sys).getByText('Field budget: robot reports a field connection')).toBeInTheDocument();
    expect(within(sys).queryByText('Where it goes, Mbit/s')).not.toBeInTheDocument();
    await user.click(within(sys).getByRole('button', { name: 'Show breakdown' }));
    expect(within(sys).getByText('Where it goes, Mbit/s')).toBeInTheDocument();
  });

  it('goes neutral and says "stale" while disconnected', async () => {
    const { es, pump } = await setup({ hash: '#/settings', before: (d) => (d.fmsAttached = true) });
    await pump(300);
    expect(await screen.findByText('Within the budget')).toBeInTheDocument();
    await act(async () => es().fail());
    expect(await screen.findByText(/Stale · /, { selector: '.bw .stale-tag span' })).toBeInTheDocument();
    expect(screen.queryByText('Within the budget')).not.toBeInTheDocument();
  });
});

describe('an older daemon without the bandwidth fields', () => {
  it('Settings says so, Overview shows nothing, the sidebar has no indicator, and saving other settings sends no network', async () => {
    const { daemon, user } = await setup({ hash: '#/settings', before: (d) => (d.networkSupported = false) });
    expect(await screen.findByText(/too old to report bandwidth use/)).toBeInTheDocument();
    expect(screen.queryByRole('group', { name: 'Field mode' })).not.toBeInTheDocument();
    await user.clear(screen.getByLabelText('Team number'));
    await user.type(screen.getByLabelText('Team number'), '254');
    await user.click(screen.getByRole('button', { name: 'Save changes' }));
    await waitFor(() => expect(putsTo(daemon, '/settings')).toHaveLength(1));
    expect(putsTo(daemon, '/settings')[0]!.body).toEqual({ teamNumber: 254, ntServer: null, hostname: 'orion-1', fieldLayout: '2026-welded' });
  });

  it('Overview and Camera setup render without bandwidth, preset or window fields', async () => {
    const { pump } = await setup({ hash: '#/', before: (d) => ((d.networkSupported = false), (d.trackingSupported = false)) });
    await pump(300);
    const sys = (await screen.findByRole('heading', { name: 'System' })).closest('section') as HTMLElement;
    expect(within(sys).queryByText('Bandwidth')).not.toBeInTheDocument();
    expect(screen.queryByTestId('field-mode-indicator')).not.toBeInTheDocument();
  });

  it('Camera setup keeps the three plain numbers and offers no preset', async () => {
    await setup({ hash: CAM_HASH, before: (d) => ((d.networkSupported = false), (d.trackingSupported = false)) });
    expect(await screen.findByLabelText('Max frame rate')).toBeInTheDocument();
    expect(screen.queryByLabelText('Quality preset')).not.toBeInTheDocument();
    expect(screen.queryByRole('switch', { name: 'Show search windows' })).not.toBeInTheDocument();
  });
});

describe('Camera setup: preview quality', () => {
  it('offers the presets, fills the numbers and saves only the preset name', async () => {
    const { daemon, user } = await setup({ hash: CAM_HASH });
    const sel = await screen.findByLabelText('Quality preset');
    expect(sel).toHaveValue('high');
    expect(screen.getByText(/800 × 600, up to 30 fps, quality 70\./)).toBeInTheDocument();
    expect(screen.queryByLabelText('Max frame rate')).not.toBeInTheDocument(); // only for custom
    await user.selectOptions(sel, 'low');
    expect(screen.getByText(/400 × 300, up to 10 fps, quality 50\./)).toBeInTheDocument();
    await user.click(screen.getByRole('button', { name: 'Save changes' }));
    await waitFor(() => expect(putsTo(daemon, '/config')).toHaveLength(1));
    expect(putsTo(daemon, '/config')[0]!.body).toEqual({ stream: { preset: 'low' } });
    expect(daemon.cams[0]!.config.stream).toMatchObject({ preset: 'low', maxFps: 10, scale: 4, quality: 50 });
    // the preview asked for the new values while editing
    expect(screen.getByTestId(`preview-${FRONT}`).getAttribute('src')).toBeTruthy();
  });

  it('Custom reveals the three numbers; editing one is a direct edit', async () => {
    const { daemon, user } = await setup({ hash: CAM_HASH });
    await user.selectOptions(await screen.findByLabelText('Quality preset'), 'custom');
    const fps = screen.getByLabelText('Max frame rate');
    expect(fps).toHaveValue('30');
    expect(screen.getByLabelText('Downscale')).toHaveValue('2');
    expect(screen.getByLabelText('JPEG quality')).toHaveValue('70');
    await user.clear(fps);
    await user.type(fps, '20');
    await user.click(screen.getByRole('button', { name: 'Save changes' }));
    await waitFor(() => expect(putsTo(daemon, '/config')).toHaveLength(1));
    expect(putsTo(daemon, '/config')[0]!.body).toEqual({ stream: { preset: 'custom', maxFps: 20 } });
    expect(daemon.cams[0]!.config.stream.preset).toBe('custom');
    expect(screen.getByLabelText('Quality preset')).toHaveValue('custom');
  });

  it('the mock follows the documented preset semantics and names bad fields in its 400s', () => {
    const d = new MockDaemon();
    const put = (stream: unknown) => d.handle({ method: 'PUT', path: `/api/v1/cameras/${encodeURIComponent(FRONT)}/config`, query: new URLSearchParams(), body: { stream } });
    expect(put({ preset: 'full' }).status).toBe(200);
    expect(d.cams[0]!.config.stream).toMatchObject({ preset: 'full', maxFps: 30, scale: 1, quality: 85 });
    expect(put({ quality: 60 }).status).toBe(200); // "setting any of those directly makes it custom"
    expect(d.cams[0]!.config.stream.preset).toBe('custom');
    for (const [k, v] of [
      ['preset', 'ultra'],
      ['maxFps', 0],
      ['scale', 9],
      ['quality', 101],
    ] as const) {
      const r = put({ [k]: v });
      expect(r.status, `${k}=${v}`).toBe(400);
      expect(JSON.stringify(r.json)).toContain(`stream.${k}`);
    }
  });

  it('says what the governor does to the preview: caption on the preview and requested vs effective in the card', async () => {
    const { daemon, pump } = await setup({ hash: CAM_HASH, before: (d) => (d.settings.network!.fieldMode = 'on') });
    const o = daemon.openStream(FRONT, new URLSearchParams('fps=30&scale=2&quality=70'));
    expect('stream' in o).toBe(true);
    await pump(300);
    const video = screen.getByTestId(`preview-${FRONT}`).closest('.video') as HTMLElement;
    expect(await within(video).findByText(/^Showing \d+×\d+ at \d+ fps, reduced to fit the budget$/)).toBeInTheDocument();
    const now = screen.getByLabelText('Preview right now');
    expect(within(now).getByText('Asked for')).toBeInTheDocument();
    expect(within(now).getByText(/^800 × 600 · 30 fps · quality 70$/)).toBeInTheDocument();
    expect(within(now).getByText('Reduced to fit the bandwidth budget')).toBeInTheDocument();
    // budget lifted: no caption, "as asked for"
    daemon.settings.network!.fieldMode = 'off';
    await pump(300);
    expect(within(video).queryByText(/reduced to fit the budget/)).not.toBeInTheDocument();
    expect(within(screen.getByLabelText('Preview right now')).getByText('As asked for.')).toBeInTheDocument();
  });
});

describe('preview: refused with 503', () => {
  it('explains a `bandwidth` refusal in words, never a broken image, and a retry opens a fresh connection', async () => {
    const { daemon, user } = await setup({
      hash: CAM_HASH,
      before: (d) => {
        d.settings.network = { ...d.settings.network!, fieldMode: 'on', competitionBudgetMbps: 0.5, sseFrameHz: 30 };
      },
    });
    const img = await screen.findByTestId(`preview-${FRONT}`);
    const first = img.getAttribute('src');
    expect(first).toContain('stream.mjpg');
    expect(first).toContain('quality=70');
    fireEvent.error(img); // what the browser reports for any failed <img>
    expect(await screen.findByText('Preview paused to protect the bandwidth budget')).toBeInTheDocument();
    expect(screen.getByText(/used up: the open previews are already at the floor \(160x120 @ 2 fps\)/)).toBeInTheDocument();
    expect(screen.queryByText(/Preview unavailable, retrying/)).not.toBeInTheDocument();
    // the budget is lifted, then Try again
    daemon.settings.network!.fieldMode = 'off';
    await user.click(screen.getByRole('button', { name: 'Try again' }));
    await waitFor(() => expect(screen.queryByText('Preview paused to protect the bandwidth budget')).not.toBeInTheDocument());
    expect(screen.getByTestId(`preview-${FRONT}`).getAttribute('src')).not.toBe(first);
  });

  it('an ordinary failure keeps the old retry message', async () => {
    await setup({ hash: CAM_HASH });
    fireEvent.error(await screen.findByTestId(`preview-${FRONT}`));
    expect(await screen.findByText(/Preview unavailable, retrying/)).toBeInTheDocument();
  });

  it('a `busy` refusal is worded too', async () => {
    const { daemon } = await setup({ hash: CAM_HASH });
    daemon.faults.push({ match: 'stream.mjpg', res: { status: 503, json: { error: { code: 'busy', message: 'too many streams' } } }, once: true });
    fireEvent.error(await screen.findByTestId(`preview-${FRONT}`));
    expect(await screen.findByText('Too many previews are open')).toBeInTheDocument();
  });
});

describe('preview connections', () => {
  it('Overview thumbnails ask for a lower preset than Camera setup', async () => {
    await setup({ hash: '#/' });
    const thumb = (await screen.findAllByTestId(new RegExp(`^preview-`)))[0]!.getAttribute('src')!;
    expect(thumb).toMatch(/scale=2/);
    expect(thumb).toMatch(/fps=15/);
    expect(thumb).toMatch(/quality=60/);
  });

  it('one stream per visible preview: nothing opens for a preview that is off screen', async () => {
    const calls: string[] = [];
    vi.stubGlobal('IntersectionObserver', class { constructor(cb: IntersectionObserverCallback) { calls.push('io'); void cb; } observe() {} unobserve() {} disconnect() {} });
    await setup({ hash: '#/' });
    const imgs = await screen.findAllByTestId(/^preview-/);
    expect(imgs.length).toBeGreaterThan(0);
    for (const i of imgs) expect(i.getAttribute('src')).toMatch(/^data:image\/gif/);
  });
});

describe('tracking overlay: search windows', () => {
  it('"Show search windows" is off by default, remembered per browser, and the legend follows it', async () => {
    const { user, unmount } = await setup({ hash: CAM_HASH });
    const sw = await screen.findByRole('switch', { name: 'Show search windows' });
    expect(sw).not.toBeChecked();
    expect(screen.queryByRole('list', { name: 'Overlay legend' })).not.toBeInTheDocument();
    await user.click(sw);
    expect(sw).toBeChecked();
    expect(localStorage.getItem('orion.searchWindows')).toBe('1');
    expect(within(screen.getByRole('list', { name: 'Overlay legend' })).getAllByRole('listitem').map((l) => l.textContent)).toEqual(['Search window', 'Scan band', 'Predicted from map', 'Tag']);
    // it is not an unsaved camera setting
    expect(screen.queryByText('You have unsaved changes.')).not.toBeInTheDocument();
    unmount();
    await setup({ hash: CAM_HASH });
    expect(await screen.findByRole('switch', { name: 'Show search windows' })).toBeChecked();
    expect(screen.getByRole('list', { name: 'Overlay legend' })).toBeInTheDocument();
  });

  it('draws nothing while tag tracking is off', async () => {
    const { user, pump } = await setup({ hash: CAM_HASH });
    await user.click(await screen.findByRole('switch', { name: 'Show search windows' }));
    expect(screen.getByRole('list', { name: 'Overlay legend' })).toBeInTheDocument();
    await user.click(screen.getByRole('tab', { name: 'Detection' }));
    await user.click(screen.getByRole('radio', { name: 'Full scan' }));
    expect(screen.queryByRole('list', { name: 'Overlay legend' })).not.toBeInTheDocument(); // as soon as it is switched off
    await user.click(screen.getByRole('button', { name: 'Save changes' }));
    await waitFor(() => expect(screen.queryByText('You have unsaved changes.')).not.toBeInTheDocument());
    await pump(300);
    expect(await screen.findByText(/Tracking is off, so nothing is drawn/)).toBeInTheDocument();
    expect(screen.getByRole('switch', { name: 'Show search windows' })).toBeChecked(); // the choice is kept
  });

  it('has no switch on a daemon without tracking', async () => {
    await setup({ hash: CAM_HASH, before: (d) => (d.trackingSupported = false) });
    await screen.findByLabelText('Quality preset');
    expect(screen.queryByRole('switch', { name: 'Show search windows' })).not.toBeInTheDocument();
  });

  it('survives blocked storage: the choice still holds for the page', async () => {
    vi.spyOn(Storage.prototype, 'getItem').mockImplementation(() => {
      throw new Error('blocked');
    });
    vi.spyOn(Storage.prototype, 'setItem').mockImplementation(() => {
      throw new Error('blocked');
    });
    const { user } = await setup({ hash: CAM_HASH });
    const sw = await screen.findByRole('switch', { name: 'Show search windows' });
    expect(sw).not.toBeChecked();
    await user.click(sw);
    expect(sw).toBeChecked();
    vi.restoreAllMocks();
  });

  const fakeCtx = () => {
    const calls: { fn: string; args: unknown[] }[] = [];
    const ctx = new Proxy({} as Record<string, unknown>, {
      get: (t, k: string) => (k in t ? t[k] : (...args: unknown[]) => void calls.push({ fn: k, args })),
      set: (t, k: string, v) => ((t[k] = v), true),
    }) as unknown as CanvasRenderingContext2D;
    return { ctx, strokes: () => calls.filter((c) => c.fn === 'strokeRect') };
  };
  const frame = (over: Partial<FrameResult>): FrameResult => ({ camera: FRONT, frameSeq: 1, captureTimeUs: 0, width: 1600, height: 1200, tags: [], robotPose: null, timingsUs: { decode: 0, detect: 0, pose: 0, total: 0 }, ...over });
  const r = { x: 0, y: 0, scale: 0.5 };

  it('draws one outline per window plus the band, scaled to the picture, each with a halo', () => {
    const { ctx, strokes } = fakeCtx();
    drawSearch(ctx, frame({ trackingRois: [[100, 200, 80, 60], [400, 400, 100, 100]], trackingBand: [0, 300, 1600, 400], trackingBandIndex: 1 }), r, new Map(), 1000);
    expect(strokes()).toHaveLength(2 * 2 + 2); // two windows and the band, halo + line each
    expect(strokes().some((s) => (s.args[2] as number) === 40 && (s.args[3] as number) === 30)).toBe(true); // 80 x 60 px at half scale
    expect(strokes().some((s) => (s.args[2] as number) === 800 && (s.args[3] as number) === 200)).toBe(true); // the band: full width
  });

  it('draws nothing for a frame without the fields, with empty windows and no band, or with junk', () => {
    for (const f of [frame({}), frame({ trackingRois: [], trackingBand: null }), frame({ trackingRois: [[1, 2, 3]] as unknown as FrameResult['trackingRois'], trackingBand: [NaN, 0, 0, 0] })]) {
      const { ctx, strokes } = fakeCtx();
      drawSearch(ctx, f, r, new Map(), 0);
      expect(strokes()).toHaveLength(0);
    }
  });

  it('draws map-guided hint quads as dashed polygons (halo + line), skipping malformed ones', () => {
    const calls: { fn: string; args: unknown[] }[] = [];
    const ctx = new Proxy({} as Record<string, unknown>, {
      get: (t, k: string) => (k in t ? t[k] : (...args: unknown[]) => void calls.push({ fn: k, args })),
      set: (t, k: string, v) => ((t[k] = v), true),
    }) as unknown as CanvasRenderingContext2D;
    const hint = (id: number, x: number) => ({ id, uncertaintyPx: 10, corners: [[x, 100], [x + 50, 100], [x + 50, 50], [x, 50]] as [number, number][] });
    const bad = { id: 9, uncertaintyPx: 1, corners: [[1, 2]] as [number, number][] };
    drawSearch(ctx, frame({ mapGuided: { source: 'robot_pose', hints: [hint(1, 100), hint(2, 1700), bad], hintUs: 3, hintsAccepted: 2, hintedTracks: 1, hintRois: 1, hintNewTags: 0, residualPx: 1.5, confirmed: true, suspended: 0 } }), r, new Map(), 0);
    expect(calls.filter((c) => c.fn === 'stroke')).toHaveLength(4); // two quads (one outside the image), halo + line each
    expect(calls.filter((c) => c.fn === 'setLineDash').some((c) => (c.args[0] as number[]).length === 2 && (c.args[0] as number[])[0] === 2)).toBe(true);
    expect(calls.some((c) => c.fn === 'moveTo' && c.args[0] === 50 && c.args[1] === 50)).toBe(true); // (100, 100) at half scale
  });

  it('keeps the band on screen for a moment after it moved on, then lets it go', () => {
    const trail = new Map();
    const a = fakeCtx();
    drawSearch(a.ctx, frame({ trackingBand: [0, 0, 1600, 300], trackingBandIndex: 0 }), r, trail, 0);
    const b = fakeCtx();
    drawSearch(b.ctx, frame({ trackingBand: [0, 300, 1600, 300], trackingBandIndex: 1 }), r, trail, 100);
    expect(b.strokes()).toHaveLength(4); // both bands
    const c = fakeCtx();
    drawSearch(c.ctx, frame({ trackingBand: [0, 600, 1600, 300], trackingBandIndex: 2 }), r, trail, 700);
    expect(c.strokes()).toHaveLength(2); // only the newest
  });

  it('the mock sends windows around followed tags and a moving band on tracked frames, and none on full scans', () => {
    const d = new MockDaemon();
    d.trackingPin = 'tracked';
    const cam = d.cams[0]!;
    const t0 = d.frameFor(cam, 10);
    expect(t0.trackingRois!.length).toBeGreaterThan(0);
    expect(t0.trackingNumRois).toBe(t0.trackingRois!.length);
    expect(t0.trackingBand).not.toBeNull();
    expect(t0.trackingBand![2]).toBe(1600); // full width
    d.now = 1000;
    expect(d.frameFor(cam, 10).trackingBandIndex).not.toBe(t0.trackingBandIndex);
    d.trackingPin = 'full';
    const full = d.frameFor(cam, 10);
    expect(full.trackingRois).toEqual([]);
    expect(full.trackingBand).toBeNull();
    d.trackingPin = 'fallback_full';
    expect(d.frameFor(cam, 10).trackingRois!.length).toBeGreaterThan(0); // the windows that were tried
    expect(d.frameFor(cam, 10).trackingBand).toBeNull();
    d.trackingPin = 'tracked';
    cam.config.tracking!.enabled = false;
    expect(d.frameFor(cam, 10).trackingRois).toEqual([]);
    d.trackingSupported = false;
    expect('trackingRois' in d.frameFor(cam, 10)).toBe(false);
  });
});

describe('mock governor', () => {
  it('degrades streams only while a budget is in force, fps first, and refuses at the floor', () => {
    const d = new MockDaemon();
    d.settings.network!.fieldMode = 'on';
    const q = new URLSearchParams('fps=30&scale=2&quality=70');
    const a = d.openStream(FRONT, q);
    if (!('stream' in a)) throw new Error('refused');
    const st = d.statusJson().network!;
    expect(st.limited).toBe(true);
    const s = st.streams[0]!;
    expect(s.requested).toEqual({ fps: 30, scale: 2, quality: 70 });
    expect(s.effective.fps).toBeLessThan(30);
    expect(st.usage.totalMbps).toBeLessThanOrEqual(4.05);
    expect(st.limitedReason).toMatch(/^budget 4\.0 Mbit\/s \(field mode: forced on\): 1 preview reduced to/);
    d.settings.network!.fieldMode = 'off';
    expect(d.statusJson().network!.limited).toBe(false);
    expect(d.statusJson().network!.streams[0]!.effective).toEqual(s.requested);
    d.settings.network = { ...d.settings.network!, fieldMode: 'on', competitionBudgetMbps: 0.5, sseFrameHz: 30 };
    const refused = d.openStream(FRONT, q);
    expect('error' in refused && refused.error.status).toBe(503);
    expect(JSON.stringify('error' in refused && refused.error.json)).toContain('"bandwidth"');
    d.closeStream(a.stream.id);
    expect(d.statusJson().network!.streams).toHaveLength(0);
  });

  it('the FMS hook (debug route and property) switches the budget in auto mode', () => {
    const d = new MockDaemon();
    expect(d.statusJson().network!.fieldMode).toMatchObject({ active: false, reason: 'no_fms_topic', fmsAttached: null });
    d.handle({ method: 'POST', path: '/api/v1/debug/fault', query: new URLSearchParams(), body: { network: { fmsAttached: true } } });
    expect(d.statusJson().network!).toMatchObject({ budgetMbps: 4, fieldMode: { active: true, reason: 'fms_attached', fmsAttached: true } });
    d.fmsAttached = false;
    expect(d.statusJson().network!).toMatchObject({ budgetMbps: null, fieldMode: { active: false, reason: 'fms_not_attached' } });
    d.settings.network!.homeBudgetMbps = 10;
    expect(d.statusJson().network!.budgetMbps).toBe(10);
    expect(d.handle({ method: 'POST', path: '/api/v1/debug/fault', query: new URLSearchParams(), body: { network: { fmsAttached: 'yes' } } }).status).toBe(400);
  });

  it('query values above the camera preset are clamped to it', () => {
    const d = new MockDaemon();
    d.cams[0]!.config.stream = { ...d.cams[0]!.config.stream, maxFps: 10, scale: 4, quality: 50 };
    const o = d.openStream(FRONT, new URLSearchParams('fps=30&scale=1&quality=95'));
    if (!('stream' in o)) throw new Error('refused');
    expect(o.stream.requested).toEqual({ fps: 10, scale: 4, quality: 50 });
  });
});
