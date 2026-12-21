// Headless-Chromium screenshots of every page and state, light and dark, against the mock daemon serving the
// production build. `npm run build && npm run screenshots` -> web/screenshots/*.png (the folder is emptied first,
// so nothing stale survives).
import { chromium, type Browser, type Locator, type Page } from 'playwright-core';
import { existsSync, mkdirSync, readdirSync, rmSync } from 'node:fs';
import { homedir } from 'node:os';
import { join, resolve } from 'node:path';
import { startMockServer } from '../mock/server';
import type { MockDaemon } from '../mock/daemon';

const OUT = resolve(import.meta.dirname, '../screenshots');
const DIST = resolve(import.meta.dirname, '../dist');
rmSync(OUT, { recursive: true, force: true });
mkdirSync(OUT, { recursive: true });

function chromePath(): string {
  if (process.env.CHROME_PATH) return process.env.CHROME_PATH;
  if (existsSync('/usr/bin/google-chrome')) return '/usr/bin/google-chrome';
  const base = join(homedir(), '.cache/ms-playwright');
  const dirs = existsSync(base) ? readdirSync(base).filter((d) => d.startsWith('chromium-')) : [];
  for (const d of dirs.sort().reverse()) {
    const p = join(base, d, 'chrome-linux64/chrome');
    if (existsSync(p)) return p;
  }
  throw new Error('no Chrome found; set CHROME_PATH');
}

const CAM = 'usb-0:1.2';
const enc = encodeURIComponent(CAM);
const sleep = (ms: number) => new Promise((r) => setTimeout(r, ms));

async function shot(page: Page, name: string, theme: string, full = true) {
  await sleep(700);
  await page.screenshot({ path: join(OUT, `${name}-${theme}.png`), fullPage: full });
  console.log(`  ${name}-${theme}.png`);
}

/** One card (or any element) on its own: the details of a state without the rest of the page. */
async function shotEl(loc: Locator, name: string, theme: string) {
  await loc.scrollIntoViewIfNeeded();
  await sleep(700);
  await loc.screenshot({ path: join(OUT, `${name}-${theme}.png`) });
  console.log(`  ${name}-${theme}.png`);
}

async function run(browser: Browser, theme: 'light' | 'dark') {
  const mock = await startMockServer({ port: 0, staticDir: DIST, root: true });
  const daemon: MockDaemon = mock.daemon;
  const base = `http://127.0.0.1:${mock.port}`;
  const errors: string[] = [];
  const addCap = (n: number) => {
    const cam = daemon.cams.find((c) => c.id === CAM)!;
    const add = (daemon as unknown as { addCapture: (s: unknown, i: number) => void }).addCapture.bind(daemon);
    for (let i = 0; i < n; i++) add(cam.session, i * 11);
  };
  const post = (page: Page, path: string, body?: unknown) =>
    page.evaluate(([p, b]) => fetch(p as string, { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: b ? JSON.stringify(b) : undefined }).then(() => undefined), [path, body] as const);
  const context = async (width: number, height: number, dpr = 1) => {
    const ctx = await browser.newContext({ viewport: { width, height }, colorScheme: theme, deviceScaleFactor: dpr, hasTouch: width < 768 });
    await ctx.addInitScript((t) => localStorage.setItem('orion.theme', t), theme);
    const page = await ctx.newPage();
    page.on('pageerror', (e) => errors.push(`pageerror(${width}): ${e.message}`));
    page.on('console', (m) => m.type() === 'error' && errors.push(`console(${width}): ${m.text()}`));
    return { ctx, page };
  };
  /** Takes the daemon away (after the page has loaded), waits for the banner and shoots; the daemon is back afterwards. */
  const offline = async (page: Page, name: string, full: boolean) => {
    await sleep(1200); // let a frame arrive so the preview has something to freeze
    await page.evaluate(() => fetch('/mock/offline?ms=60000'));
    await page.waitForSelector('.banner', { timeout: 15_000 });
    await sleep(2200); // the stale counter runs
    await shot(page, name, theme, full);
    daemon.downUntil = 0;
  };
  const netCard = (page: Page) => page.locator('section.card', { has: page.getByRole('heading', { name: 'Network bandwidth' }) });
  /** Two previews at full quality, registered like real streams (for pages that show no preview themselves). */
  const openPreviews = () => {
    daemon.streams = [];
    for (const c of daemon.cams.filter((x) => x.config.enabled)) daemon.openStream(c.id, new URLSearchParams('fps=30&scale=2&quality=70'));
  };
  /** Back to the plain home state: auto field mode, robot silent, no previews, default budgets. */
  const homeAgain = () => {
    daemon.streams = [];
    daemon.fmsAttached = null;
    daemon.settings.network = { fieldMode: 'auto', competitionBudgetMbps: 4, homeBudgetMbps: null, sseFrameHz: 10, ntConvenienceHz: null };
    daemon.faults = [];
  };
  const visit = async (page: Page, hash: string, ready: string, settle = 1500) => {
    await page.goto(`${base}/${hash}`);
    await page.waitForSelector(ready, { timeout: 20_000 });
    await sleep(settle);
  };

  daemon.trackingPin = 'tracked'; // a steady state for the shots; the mock cycles through the modes when unpinned
  console.log(`[${theme}]`);

  // ---- desktop 1360 ----
  {
    const { ctx, page } = await context(1360, 900);
    await visit(page, '#/', '.cam-card', 2200);
    await shot(page, 'overview', theme);
    await offline(page, 'overview-disconnected', false);
    await sleep(3500); // back online

    await visit(page, `#/cameras/${enc}`, '.cam-edit-video', 1800);
    await shot(page, 'cameras', theme); // the Image tab
    for (const [t, name] of [['Detection', 'cameras-detection'], ['Speed', 'cameras-speed'], ['Mounting & pose', 'cameras-pose'], ['Stats', 'cameras-stats']] as const) {
      await page.getByRole('tab', { name: t, exact: true }).click();
      await shot(page, name, theme);
    }
    await page.getByRole('tab', { name: 'Image', exact: true }).click();
    await offline(page, 'cameras-disconnected', true);
    await sleep(3500);
    // the overflow menu and the forget-camera confirmation
    await visit(page, `#/cameras/${enc}`, '.cam-edit-video', 1000);
    await page.getByRole('button', { name: 'More camera actions' }).click();
    await shot(page, 'cameras-menu', theme, false);
    await page.getByRole('menuitem', { name: 'Forget this camera' }).click();
    await page.getByRole('alertdialog').waitFor();
    await shot(page, 'cameras-forget-dialog', theme, false);
    await page.keyboard.press('Escape');
    // unsaved changes: the bar sticks to the bottom of the viewport while the page scrolls
    await page.getByRole('tab', { name: 'Mounting & pose', exact: true }).click();
    await page.getByLabel('Max tag distance (m)').fill('7.5');
    await page.evaluate(() => window.scrollTo(0, 420));
    await shot(page, 'cameras-dirty', theme, false);
    await page.getByRole('button', { name: 'Discard' }).click();
    // advanced detection and tracking tuning, both open, with a value changed from its default
    await page.getByRole('tab', { name: 'Detection', exact: true }).click();
    const tune = page.getByRole('button', { name: /Tracking tuning/ });
    await tune.click();
    await page.getByLabel(/Most windows/).fill('24');
    await tune.scrollIntoViewIfNeeded();
    await shot(page, 'cameras-advanced', theme, false);
    const adv = page.getByRole('button', { name: /Advanced detection/ });
    await adv.scrollIntoViewIfNeeded();
    await adv.click();
    await adv.scrollIntoViewIfNeeded();
    await shot(page, 'cameras-detection-advanced', theme, false);
    await page.getByRole('button', { name: 'Discard' }).click();
    await page.evaluate(() => window.scrollTo(0, 0));
    // the Speed tab with map-trusted switched on: the experimental one
    await page.getByRole('tab', { name: 'Speed', exact: true }).click();
    await page.getByRole('switch', { name: /^Map-trusted search/ }).click();
    await shot(page, 'cameras-map-trusted', theme, false);
    await page.getByRole('button', { name: 'Discard' }).click();
    // tracking off: the switches that need it are greyed out, and the Stats tab says tracking is off
    await page.getByRole('switch', { name: 'Tag tracking' }).click();
    await page.getByRole('button', { name: 'Save changes' }).click();
    await page.waitForSelector('.dirty-bar', { state: 'detached' }).catch(() => undefined);
    await sleep(500);
    await shot(page, 'cameras-tracking-off', theme, false);
    await page.getByRole('tab', { name: 'Stats', exact: true }).click();
    await page.waitForSelector('text=Off — scanning the whole frame.');
    await shot(page, 'cameras-tracking-off-stats', theme, false);
    await page.getByRole('tab', { name: 'Speed', exact: true }).click();
    await page.getByRole('switch', { name: 'Tag tracking' }).click();
    await page.getByRole('button', { name: 'Save changes' }).click();
    await page.getByRole('tab', { name: 'Stats', exact: true }).click();
    await page.waitForSelector('text=Frames tracked, last second');
    // a fallback full scan, with its reason in words
    daemon.trackingPin = 'fallback_full';
    await sleep(900);
    await shot(page, 'cameras-tracking-fallback', theme, false);
    daemon.trackingPin = 'tracked';
    await page.getByRole('tab', { name: 'Image', exact: true }).click();

    await visit(page, `#/calibration/${enc}`, 'text=Calibration board', 800);
    await shot(page, 'calibration-setup', theme);
    await page.getByRole('button', { name: 'Start calibration' }).click();
    await page.waitForSelector('.calib-video');
    await sleep(1200);
    await shot(page, 'calibration-solve-disabled', theme, false); // primary button disabled: no views yet
    addCap(13);
    await sleep(2500);
    await shot(page, 'calibration-capture', theme);
    await offline(page, 'calibration-disconnected', true);
    await sleep(3500);
    await page.getByRole('button', { name: /^Solve with/ }).click();
    await page.waitForSelector('text=Accept and save', { timeout: 10_000 });
    await shot(page, 'calibration-result', theme);
    await page.getByRole('button', { name: 'Discard' }).click();
    await page.getByRole('alertdialog').waitFor();
    await shot(page, 'calibration-discard-dialog', theme, false);
    await page.getByRole('button', { name: 'Discard result' }).click();

    await post(page, '/api/v1/recording/start', { label: 'qm42' });
    await visit(page, '#/', '.cam-card', 3200);
    await shot(page, 'overview-recording', theme);
    await visit(page, '#/recordings', 'text=Saved recordings', 2200);
    await shot(page, 'recordings', theme);
    await offline(page, 'recordings-disconnected', true);
    await sleep(3500);
    await post(page, '/api/v1/recording/stop');
    await sleep(800);
    await shot(page, 'recordings-idle', theme);
    await page.getByRole('button', { name: /^Delete / }).first().click();
    await page.getByRole('alertdialog').waitFor();
    await shot(page, 'recordings-delete-dialog', theme, false);
    await page.keyboard.press('Escape');

    await visit(page, '#/settings', 'text=Robot connection', 1000);
    await shot(page, 'settings', theme);
    for (const [t, name] of [['Field', 'settings-field'], ['Device', 'settings-device'], ['Diagnostics', 'settings-diagnostics']] as const) {
      await page.getByRole('tab', { name: t, exact: true }).click();
      await shot(page, name, theme);
    }
    await page.getByRole('tab', { name: 'Robot', exact: true }).click();
    // robot off: every candidate address says why it is not connected
    daemon.robotUp = false;
    await sleep(1500);
    await shot(page, 'settings-robot-down', theme);
    // the daemon refuses a malformed robot address: its message sits under the field
    await page.getByLabel('Robot address', { exact: true }).fill('10.300.1.2');
    await page.getByRole('button', { name: 'Save changes' }).click();
    await page.waitForSelector('.field-error');
    await page.getByLabel('Robot address', { exact: true }).scrollIntoViewIfNeeded();
    await shot(page, 'settings-robot-address-error', theme, false);
    await page.getByRole('button', { name: 'Discard' }).click();
    daemon.robotUp = true;
    await sleep(800);
    await page.getByRole('tab', { name: 'Device', exact: true }).click();
    await page.getByRole('button', { name: 'Reboot device' }).click();
    await page.getByRole('alertdialog').waitFor();
    await shot(page, 'settings-reboot-dialog', theme, false);
    await page.keyboard.press('Escape');
    await page.getByRole('tab', { name: 'Robot', exact: true }).click();
    await page.getByLabel('Team number').fill('254');
    await page.evaluate(() => window.scrollTo(0, 0));
    await shot(page, 'settings-dirty', theme, false);
    await page.getByRole('link', { name: 'Cameras' }).click();
    await page.getByRole('alertdialog', { name: 'Leave without saving?' }).waitFor();
    await shot(page, 'leave-guard-dialog', theme, false);
    await page.getByRole('button', { name: 'Keep editing' }).click();
    await page.getByRole('button', { name: 'Discard' }).click();
    await offline(page, 'settings-disconnected', true);
    await sleep(3500);

    // ---- bandwidth: the Settings card at home, on a field, limited, over the field limit, with errors ----
    await visit(page, '#/settings', 'text=Network bandwidth', 1200);
    await shotEl(netCard(page), 'settings-network-home', theme);
    daemon.fmsAttached = true; // the robot reports a field connection: the competition budget applies
    await sleep(1500);
    await netCard(page).scrollIntoViewIfNeeded();
    await shot(page, 'settings-network-field', theme, false); // viewport: the sidebar indicator and the card
    openPreviews();
    await sleep(1500);
    await shotEl(netCard(page), 'settings-network-limited', theme);
    daemon.settings.network!.competitionBudgetMbps = 1;
    await sleep(1500);
    await shotEl(netCard(page), 'settings-network-warning-budget', theme); // sweeping against a tight budget: close to it
    homeAgain();
    openPreviews(); // home, no limit, two full-quality previews: far above what a field radio carries
    await sleep(1500);
    await shotEl(netCard(page), 'settings-network-warning', theme);
    homeAgain();
    await sleep(1200);
    // client-side range error, the Advanced section opens by itself; then a daemon 400 under its field
    await page.getByLabel('Field budget (Mbit/s)').fill('0.1');
    await page.getByRole('button', { name: 'Advanced' }).click();
    await page.getByLabel('Dashboard event rate (per second)').fill('45');
    await shotEl(netCard(page), 'settings-network-invalid', theme);
    await page.getByLabel('Field budget (Mbit/s)').fill('6');
    await page.getByLabel('Dashboard event rate (per second)').fill('10');
    daemon.faults.push({ match: '/settings', method: 'PUT', once: true, res: { status: 400, json: { error: { code: 'invalid', message: 'network.competitionBudgetMbps: must be a number in [0.5, 100]' } } } });
    await page.getByRole('button', { name: 'Save changes' }).click();
    await page.waitForSelector('.field-error');
    await shotEl(netCard(page), 'settings-network-rejected', theme);
    await page.getByRole('button', { name: 'Discard' }).click();
    homeAgain();

    // ---- Overview on a field, previews limited ----
    daemon.fmsAttached = true;
    daemon.settings.network = { ...daemon.settings.network!, competitionBudgetMbps: 2 }; // two medium thumbnails fit 4 Mbit/s; 2 makes the governor step in
    await visit(page, '#/', '.cam-card', 2000);
    await page.waitForSelector('text=Previews are being limited', { timeout: 10_000 });
    await shot(page, 'overview-field-limited', theme);
    await page.getByRole('button', { name: 'Show breakdown' }).click();
    await page.getByRole('heading', { name: 'System' }).scrollIntoViewIfNeeded();
    await shot(page, 'overview-field-breakdown', theme, false);

    // ---- Camera setup: the governor at work, the preset selector, the refused preview, search windows ----
    await visit(page, `#/cameras/${enc}`, '.cam-edit-video', 3000);
    await shot(page, 'cameras-degraded', theme);
    homeAgain();
    daemon.settings.network = { ...daemon.settings.network!, fieldMode: 'on', competitionBudgetMbps: 0.5, sseFrameHz: 30 };
    await page.goto(`${base}/?fresh=1#/`); // a fresh page: the same address would only change the hash and keep the open preview
    await visit(page, `#/cameras/${enc}`, '.cam-edit-video', 3500);
    await page.waitForSelector('text=Preview paused to protect the bandwidth budget', { timeout: 10_000 });
    await shot(page, 'cameras-preview-refused', theme, false);
    homeAgain();
    await visit(page, `#/cameras/${enc}`, '.cam-edit-video', 1500);
    await page.getByLabel('Quality preset').selectOption('custom');
    await page.getByLabel('Quality preset').scrollIntoViewIfNeeded();
    await shotEl(page.locator('section.card', { has: page.getByRole('heading', { name: 'Preview stream' }) }), 'cameras-preview-stream-custom', theme);
    await page.getByRole('button', { name: 'Discard' }).click();
    await page.getByLabel('Quality preset').selectOption('low');
    await shotEl(page.locator('section.card', { has: page.getByRole('heading', { name: 'Preview stream' }) }), 'cameras-preview-stream-low', theme);
    await page.getByRole('button', { name: 'Discard' }).click();
    await page.evaluate(() => localStorage.setItem('orion.searchWindows', '1'));
    await page.goto(`${base}/?fresh=2#/`);
    await visit(page, `#/cameras/${enc}`, '.cam-edit-video', 2500);
    await page.evaluate(() => window.scrollTo(0, 0));
    await shot(page, 'cameras-search-windows', theme, false);
    await page.getByRole('switch', { name: 'Show search windows' }).scrollIntoViewIfNeeded();
    await shot(page, 'cameras-search-windows-switch', theme, false);
    await page.evaluate(() => localStorage.removeItem('orion.searchWindows'));
    await ctx.close();
  }

  // ---- laptop 1024: two camera cards per row, no letterboxed previews ----
  {
    const { ctx, page } = await context(1024, 800);
    await visit(page, '#/', '.cam-card', 2000);
    await shot(page, 'laptop-overview', theme);
    await ctx.close();
  }

  // ---- tablet 820 ----
  {
    const { ctx, page } = await context(820, 1100);
    await visit(page, '#/recordings', 'text=Saved recordings');
    await shot(page, 'tablet-recordings', theme);
    await visit(page, '#/', '.cam-card');
    await shot(page, 'tablet-overview', theme);
    await visit(page, `#/cameras/${enc}`, '.cam-edit-video', 1200);
    await shot(page, 'tablet-cameras', theme);
    await ctx.close();
  }

  // ---- phone 390 ----
  {
    const { ctx, page } = await context(390, 844, 2);
    await visit(page, '#/', '.cam-card', 2000);
    await shot(page, 'phone-overview', theme);
    await page.getByRole('button', { name: 'Menu' }).click();
    await shot(page, 'phone-menu', theme, false);
    await page.keyboard.press('Escape');
    await visit(page, `#/cameras/${enc}`, '.cam-edit-video', 1500);
    await shot(page, 'phone-cameras', theme);
    await page.getByRole('tab', { name: 'Speed', exact: true }).click();
    await page.getByRole('heading', { name: 'Speedups' }).scrollIntoViewIfNeeded();
    await shot(page, 'phone-cameras-tracking', theme, false);
    await page.getByRole('tab', { name: 'Mounting & pose', exact: true }).click();
    await page.getByLabel('Max tag distance (m)').fill('7.5');
    await page.evaluate(() => window.scrollTo(0, 700));
    await shot(page, 'phone-cameras-dirty', theme, false);
    await page.getByRole('button', { name: 'Discard' }).click();
    await offline(page, 'phone-cameras-disconnected', false);
    await sleep(3500);
    // the banner above the unsaved-changes bar
    await visit(page, '#/settings', 'text=Robot connection', 800);
    await page.getByLabel('Team number').fill('254');
    await offline(page, 'phone-settings-dirty-disconnected', false);
    await sleep(3500);
    await page.getByRole('button', { name: 'Discard' }).click();
    await visit(page, '#/recordings', 'text=Saved recordings', 1200);
    await shot(page, 'phone-recordings', theme);
    await visit(page, '#/settings', 'text=Robot connection', 800);
    await shot(page, 'phone-settings', theme);
    daemon.fmsAttached = true;
    openPreviews();
    await sleep(1500);
    await shotEl(netCard(page), 'phone-settings-network', theme);
    homeAgain();
    await visit(page, `#/calibration/${enc}`, 'text=Calibration board', 300);
    await page.getByRole('button', { name: 'Start calibration' }).click();
    await page.waitForSelector('.calib-video');
    addCap(11);
    await sleep(2200);
    await shot(page, 'phone-calibration-capture', theme);
    await page.getByRole('button', { name: 'Cancel', exact: true }).first().click();
    await page.getByRole('button', { name: 'Discard views' }).click();
    await post(page, '/api/v1/recording/start', { label: 'qm43' });
    await visit(page, '#/', '.cam-card', 3200);
    await shot(page, 'phone-overview-recording', theme, false);
    await post(page, '/api/v1/recording/stop');
    daemon.fmsAttached = true; // top bar indicator, limited previews under the thumbnails
    daemon.settings.network = { ...daemon.settings.network!, competitionBudgetMbps: 2 };
    await visit(page, '#/', '.cam-card', 3000);
    await shot(page, 'phone-overview-field', theme, false);
    await visit(page, `#/cameras/${enc}`, '.cam-edit-video', 3000);
    await page.evaluate(() => localStorage.setItem('orion.searchWindows', '1'));
    await page.reload();
    await page.waitForSelector('.cam-edit-video');
    await sleep(2500);
    await shot(page, 'phone-cameras-degraded', theme, false);
    await page.evaluate(() => localStorage.removeItem('orion.searchWindows'));
    homeAgain();
    await visit(page, '#/', '.cam-card', 800);
    await offline(page, 'phone-overview-disconnected', false);
    await sleep(3500);
    await visit(page, '#/recordings', 'text=Saved recordings', 800);
    await offline(page, 'phone-recordings-disconnected', false);
    await ctx.close();
  }

  // ---- phone 320 ----
  {
    const { ctx, page } = await context(320, 700, 2);
    await visit(page, '#/recordings', 'text=Saved recordings');
    await shot(page, 'phone320-recordings', theme);
    await visit(page, '#/', '.cam-card', 2000);
    await shot(page, 'phone320-overview', theme);
    await visit(page, `#/calibration/${enc}`, 'text=Calibration board', 300);
    await page.getByRole('button', { name: 'Start calibration' }).click();
    await page.waitForSelector('.calib-video');
    addCap(11);
    await sleep(2200);
    await shot(page, 'phone320-calibration-capture', theme);
    await post(page, '/api/v1/recording/start', { label: 'qm44' });
    await visit(page, '#/', '.cam-card', 2500);
    await shot(page, 'phone320-overview-recording', theme, false);
    await post(page, '/api/v1/recording/stop');
    await visit(page, '#/settings', 'text=Robot connection', 800);
    await shot(page, 'phone320-settings', theme);
    daemon.fmsAttached = true;
    openPreviews();
    await sleep(1500);
    await shotEl(netCard(page), 'phone320-settings-network', theme);
    await page.getByRole('button', { name: 'Advanced' }).click();
    await shotEl(netCard(page), 'phone320-settings-network-advanced', theme);
    await visit(page, '#/', '.cam-card', 3000);
    await shot(page, 'phone320-overview-field', theme, false);
    homeAgain();
    await visit(page, '#/settings', 'text=Robot connection', 800);
    await offline(page, 'phone320-settings-disconnected', false);
    await sleep(3500);
    // a long camera name beside the fps readout, and a saved camera that is switched off
    const put = (id: string, body: unknown) => page.evaluate(([i, b]) => fetch(`/api/v1/cameras/${encodeURIComponent(i as string)}/config`, { method: 'PUT', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify(b) }).then(() => undefined), [id, body] as const);
    await put(CAM, { nickname: 'front-left-shooter-camera-long-9' });
    await put('usb-0:1.3', { enabled: false });
    await visit(page, `#/cameras/${enc}`, '.cam-edit-video', 1500);
    await shot(page, 'phone320-cameras-tiles', theme, false);
    await ctx.close();
  }

  await mock.close();
  if (errors.length) console.log(`  console/page errors:\n    ${[...new Set(errors)].join('\n    ')}`);
}

const browser = await chromium.launch({ executablePath: chromePath(), args: ['--no-sandbox'] });
try {
  for (const theme of ['light', 'dark'] as const) await run(browser, theme);
} finally {
  await browser.close();
}
