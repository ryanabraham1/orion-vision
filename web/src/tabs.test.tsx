import { screen, waitFor, within } from '@testing-library/react';
import { afterEach, describe, expect, it, vi } from 'vitest';
import { setup } from './test/harness';
import { MockDaemon } from '../mock/daemon';

afterEach(() => vi.unstubAllGlobals());

const FRONT = 'usb-0:1.2';
const CAM = `#/cameras/${encodeURIComponent(FRONT)}`;
const putsTo = (d: MockDaemon, part: string) => d.calls.filter((c) => c.method === 'PUT' && c.path.includes(part));

describe('tabs', () => {
  it('move with the arrow keys, Home and End, and only the open panel is shown', async () => {
    const { user } = await setup({ hash: '#/settings' });
    const robot = await screen.findByRole('tab', { name: 'Robot' });
    expect(robot).toHaveAttribute('aria-selected', 'true');
    expect(screen.getByRole('tabpanel', { name: 'Robot' })).toBeInTheDocument();
    robot.focus();
    await user.keyboard('{ArrowRight}');
    expect(screen.getByRole('tab', { name: 'Field' })).toHaveFocus();
    expect(screen.getByRole('tab', { name: 'Field' })).toHaveAttribute('aria-selected', 'true');
    expect(screen.queryByRole('tabpanel', { name: 'Robot' })).not.toBeInTheDocument();
    await user.keyboard('{End}');
    expect(screen.getByRole('tab', { name: 'Diagnostics' })).toHaveAttribute('aria-selected', 'true');
    await user.keyboard('{ArrowRight}'); // wraps
    expect(screen.getByRole('tab', { name: 'Robot' })).toHaveAttribute('aria-selected', 'true');
    await user.keyboard('{ArrowLeft}');
    expect(screen.getByRole('tab', { name: 'Diagnostics' })).toHaveAttribute('aria-selected', 'true');
    expect(window.location.hash).toBe('#/settings?tab=diagnostics');
    await user.keyboard('{Home}');
    expect(window.location.hash).toBe('#/settings'); // the default tab needs no parameter
  });

  it('keep unsaved edits from every tab and save them together; a tab with a problem is flagged', async () => {
    const { daemon, user } = await setup({ hash: '#/settings?tab=device' });
    const name = await screen.findByLabelText('Device name');
    await user.clear(name);
    await user.type(name, 'bad name');
    expect(screen.getByRole('tab', { name: 'Device (needs attention)' })).toBeInTheDocument();
    expect(screen.getByRole('button', { name: 'Save changes' })).toBeDisabled();
    await user.clear(name);
    await user.type(name, 'orion-2');
    expect(screen.getByRole('tab', { name: 'Device' })).toBeInTheDocument();
    await user.click(screen.getByRole('tab', { name: 'Robot' }));
    const team = screen.getByLabelText('Team number');
    await user.clear(team);
    await user.type(team, '254');
    await user.click(screen.getByRole('button', { name: 'Save changes' }));
    await waitFor(() => expect(putsTo(daemon, '/settings')).toHaveLength(1));
    expect(putsTo(daemon, '/settings')[0]!.body).toMatchObject({ teamNumber: 254, hostname: 'orion-2' });
  });

  it('switching camera tabs is not leaving the page: no unsaved-changes prompt', async () => {
    const { user } = await setup({ hash: `${CAM}?tab=speed` });
    await user.click(await screen.findByRole('switch', { name: 'Tag tracking' }));
    await user.click(screen.getByRole('tab', { name: 'Stats' }));
    expect(screen.queryByRole('alertdialog')).not.toBeInTheDocument();
    expect(screen.getByText('You have unsaved changes.')).toBeInTheDocument();
  });
});

describe('camera header and menu', () => {
  it('the "More camera actions" menu opens on the first item, closes on Escape and gives focus back', async () => {
    const { user } = await setup({ hash: CAM });
    const more = await screen.findByRole('button', { name: 'More camera actions' });
    expect(more).toHaveAttribute('aria-expanded', 'false');
    await user.click(more);
    const menu = screen.getByRole('menu', { name: 'More camera actions' });
    expect(within(menu).getByRole('menuitem', { name: 'Forget this camera' })).toHaveFocus();
    await user.keyboard('{Escape}');
    expect(screen.queryByRole('menu')).not.toBeInTheDocument();
    expect(more).toHaveFocus();
    await user.click(more);
    await user.click(screen.getByRole('menuitem', { name: 'Forget this camera' }));
    expect(screen.getByRole('alertdialog', { name: 'Forget front?' })).toBeInTheDocument();
  });

  it('the menu closes on a click elsewhere', async () => {
    const { user } = await setup({ hash: CAM });
    await user.click(await screen.findByRole('button', { name: 'More camera actions' }));
    expect(screen.getByRole('menu')).toBeInTheDocument();
    await user.click(screen.getByRole('heading', { name: 'Camera setup' }));
    expect(screen.queryByRole('menu')).not.toBeInTheDocument();
  });

  it('marks the camera controls as applying instantly, apart from Save', async () => {
    await setup({ hash: CAM });
    const card = (await screen.findByRole('heading', { name: 'Exposure and gain' })).closest('section')!;
    expect(within(card).getByText('Applies instantly')).toBeInTheDocument();
  });
});

describe('experimental camera speed settings', () => {
  it('saves fast quad detection independently in both directions', async () => {
    const { daemon, user } = await setup({ hash: `${CAM}?tab=speed` });
    const toggle = () => screen.findByRole('switch', { name: /^Fast quad detection/ });
    expect(await toggle()).not.toBeChecked();
    for (const enabled of [true, false]) {
      await user.click(await toggle());
      await user.click(screen.getByRole('button', { name: 'Save changes' }));
      await waitFor(() => expect(putsTo(daemon, '/config').at(-1)?.body).toEqual({ detector: { fastQuads: enabled } }));
      await waitFor(() => expect(daemon.cams.find((c) => c.id === FRONT)!.config.detector.fastQuads).toBe(enabled));
    }
  });

  it('saves whole-pattern detection independently in both directions', async () => {
    const { daemon, user } = await setup({ hash: `${CAM}?tab=speed` });
    const toggle = () => screen.findByRole('switch', { name: /^Whole-pattern detection/ });
    expect(await toggle()).not.toBeChecked();
    for (const enabled of [true, false]) {
      await user.click(await toggle());
      await user.click(screen.getByRole('button', { name: 'Save changes' }));
      await waitFor(() => expect(putsTo(daemon, '/config').at(-1)?.body).toEqual({ detector: { patternFit: enabled } }));
      await waitFor(() => expect(daemon.cams.find((c) => c.id === FRONT)!.config.detector.patternFit).toBe(enabled));
    }
  });

  it('shows tag tracking as unused while whole-pattern detection is on, and keeps its setting', async () => {
    const { user } = await setup({ hash: `${CAM}?tab=speed` });
    const tracking = () => screen.findByRole('switch', { name: /^Tag tracking/ });
    expect(await tracking()).toBeEnabled();
    const before = (await tracking() as HTMLInputElement).checked;
    await user.click(await screen.findByRole('switch', { name: /^Whole-pattern detection/ }));
    expect(await tracking()).toBeDisabled();
    expect((await tracking() as HTMLInputElement).checked).toBe(before);
    expect(screen.getAllByText('Not used while whole-pattern detection is on.').length).toBeGreaterThan(0);
  });

  it('hides whole-pattern detection on daemons without it', async () => {
    await setup({ hash: `${CAM}?tab=speed`, before: (d) => {
      delete d.cams.find((c) => c.id === FRONT)!.config.detector.patternFit;
    } });
    expect(await screen.findByRole('switch', { name: /^Fast quad detection/ })).toBeInTheDocument();
    expect(screen.queryByRole('switch', { name: /^Whole-pattern detection/ })).not.toBeInTheDocument();
  });

  it('does not offer the switch on older daemons', async () => {
    await setup({ hash: `${CAM}?tab=speed`, before: (d) => {
      delete d.cams.find((c) => c.id === FRONT)!.config.detector.fastQuads;
    } });
    expect(await screen.findByText('Speedups')).toBeInTheDocument();
    expect(screen.queryByRole('switch', { name: /^Fast quad detection/ })).not.toBeInTheDocument();
  });
});

describe('advanced detection defaults', () => {
  it('counts values changed from the daemon defaults and resets them as an ordinary unsaved edit', async () => {
    const { daemon, user } = await setup({ hash: `${CAM}?tab=detection` });
    // the mock camera is saved with a min tag side of 12 px; the daemon default is 6
    const toggle = await screen.findByRole('button', { name: 'Advanced detection · 1 changed' });
    await user.click(toggle);
    const threads = screen.getByLabelText('Detector threads');
    await user.clear(threads);
    await user.type(threads, '4');
    expect(screen.getByRole('button', { name: 'Advanced detection · 2 changed' })).toBeInTheDocument();
    await user.click(screen.getByRole('button', { name: 'Reset to defaults' }));
    expect(screen.getByLabelText('Detector threads')).toHaveValue('2');
    expect(screen.getByLabelText('Min tag side (px)')).toHaveValue('6');
    expect(screen.getByText(/^All \d+ values at their defaults\.$/)).toBeInTheDocument();
    await user.click(screen.getByRole('button', { name: 'Save changes' }));
    await waitFor(() => expect(putsTo(daemon, '/config')).toHaveLength(1));
    expect(putsTo(daemon, '/config')[0]!.body).toEqual({ detector: { minTagSidePx: 6 } });
  });
});
