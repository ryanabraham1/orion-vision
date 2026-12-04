// Headless-Chromium screenshots of every page, light and dark, against the mock daemon serving the
// production build. `npm run build && npm run screenshots` -> web/screenshots/*.png
import { chromium, type Browser, type Page } from 'playwright-core';
import { existsSync, mkdirSync, readdirSync } from 'node:fs';
import { homedir } from 'node:os';
import { join, resolve } from 'node:path';
import { startMockServer } from '../mock/server';
import type { MockDaemon } from '../mock/daemon';

const OUT = resolve(import.meta.dirname, '../screenshots');
const DIST = resolve(import.meta.dirname, '../dist');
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
const sleep = (ms: number) => new Promise((r) => setTimeout(r, ms));

async function shot(page: Page, name: string, theme: string, full = true) {
  await sleep(700);
  await page.screenshot({ path: join(OUT, `${name}-${theme}.png`), fullPage: full });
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
    await ctx.addInitScript((t) => localStorage.setItem('hyperion.theme', t), theme);
    const page = await ctx.newPage();
    page.on('pageerror', (e) => errors.push(`pageerror(${width}): ${e.message}`));
    page.on('console', (m) => m.type() === 'error' && errors.push(`console(${width}): ${m.text()}`));
    return { ctx, page };
  };

  console.log(`[${theme}]`);

  // ---- desktop 1360 ----
  {
    const { ctx, page } = await context(1360, 900);
    await page.goto(`${base}/#/`);
    await page.waitForSelector('.cam-card');
    await sleep(2200);
    await shot(page, 'overview', theme);

    await page.goto(`${base}/#/cameras/${encodeURIComponent(CAM)}`);
    await page.waitForSelector('.cam-edit-video');
    await sleep(1800);
    await shot(page, 'cameras', theme);
    // unsaved changes: the bar sticks to the bottom of the viewport while the page scrolls
    await page.getByLabel('Max tag distance (m)').fill('7.5');
    await page.evaluate(() => window.scrollTo(0, 420));
    await shot(page, 'cameras-dirty', theme, false);
    await page.getByRole('button', { name: 'Discard' }).click();
    await page.getByRole('button', { name: /Advanced detection/ }).click();
    await page.evaluate(() => window.scrollTo(0, 300));
    await shot(page, 'cameras-advanced', theme, false);

    await page.goto(`${base}/#/calibration/${encodeURIComponent(CAM)}`);
    await page.waitForSelector('text=Calibration board');
    await shot(page, 'calibration-setup', theme);
    await page.getByRole('button', { name: 'Start calibration' }).click();
    await page.waitForSelector('.calib-video');
    addCap(13);
    await sleep(2500);
    await shot(page, 'calibration-capture', theme);
    await page.getByRole('button', { name: /^Solve with/ }).click();
    await page.waitForSelector('text=Accept and save', { timeout: 10_000 });
    await shot(page, 'calibration-result', theme);
    await page.getByRole('button', { name: 'Discard' }).click();
    await page.getByRole('button', { name: 'Discard result' }).click();

    await post(page, '/api/v1/recording/start', { label: 'qm42' });
    await page.goto(`${base}/#/`);
    await page.waitForSelector('.cam-card');
    await sleep(3200);
    await shot(page, 'overview-recording', theme);
    await page.goto(`${base}/#/recordings`);
    await page.waitForSelector('text=Saved recordings');
    await sleep(2200);
    await shot(page, 'recordings', theme);
    await post(page, '/api/v1/recording/stop');
    await sleep(800);
    await shot(page, 'recordings-idle', theme);

    await page.goto(`${base}/#/settings`);
    await page.waitForSelector('text=Field layout');
    await sleep(1000);
    await shot(page, 'settings', theme);

    // Outage banner.
    await page.goto(`${base}/#/`);
    await page.waitForSelector('.cam-card');
    await sleep(800);
    await page.evaluate(() => fetch('/mock/offline?ms=60000'));
    await page.waitForSelector('text=Disconnected from coprocessor', { timeout: 15_000 });
    await shot(page, 'overview-disconnected', theme, false);
    daemon.downUntil = 0;
    await ctx.close();
  }

  // ---- tablet 820 ----
  {
    const { ctx, page } = await context(820, 1100);
    await page.goto(`${base}/#/recordings`);
    await page.waitForSelector('text=Saved recordings');
    await sleep(1500);
    await shot(page, 'tablet-recordings', theme);
    await page.goto(`${base}/#/`);
    await page.waitForSelector('.cam-card');
    await sleep(1500);
    await shot(page, 'tablet-overview', theme);
    await page.goto(`${base}/#/cameras/${encodeURIComponent(CAM)}`);
    await page.waitForSelector('.cam-edit-video');
    await sleep(1200);
    await shot(page, 'tablet-cameras', theme);
    await ctx.close();
  }

  // ---- phone 390 ----
  {
    const { ctx, page } = await context(390, 844, 2);
    await page.goto(`${base}/#/`);
    await page.waitForSelector('.cam-card', { timeout: 20_000 });
    await sleep(2000);
    await shot(page, 'phone-overview', theme);
    await page.getByRole('button', { name: 'Menu' }).click();
    await shot(page, 'phone-menu', theme, false);
    await page.keyboard.press('Escape');
    await page.goto(`${base}/#/cameras/${encodeURIComponent(CAM)}`);
    await page.waitForSelector('.cam-edit-video');
    await sleep(1500);
    await shot(page, 'phone-cameras', theme);
    await page.getByLabel('Max tag distance (m)').fill('7.5');
    await page.evaluate(() => window.scrollTo(0, 700));
    await shot(page, 'phone-cameras-dirty', theme, false);
    await page.getByRole('button', { name: 'Discard' }).click();
    await page.goto(`${base}/#/recordings`);
    await page.waitForSelector('text=Saved recordings');
    await sleep(1200);
    await shot(page, 'phone-recordings', theme);
    await page.goto(`${base}/#/settings`);
    await page.waitForSelector('text=Field layout');
    await sleep(800);
    await shot(page, 'phone-settings', theme);
    await page.goto(`${base}/#/calibration/${encodeURIComponent(CAM)}`);
    await page.waitForSelector('text=Calibration board');
    await page.getByRole('button', { name: 'Start calibration' }).click();
    await page.waitForSelector('.calib-video');
    addCap(11);
    await sleep(2200);
    await shot(page, 'phone-calibration-capture', theme);
    await page.getByRole('button', { name: 'Cancel', exact: true }).first().click();
    await page.getByRole('button', { name: 'Cancel calibration' }).click();
    await post(page, '/api/v1/recording/start', { label: 'qm43' });
    await page.goto(`${base}/#/`);
    await page.waitForSelector('.cam-card');
    await sleep(3200);
    await shot(page, 'phone-overview-recording', theme, false);
    await post(page, '/api/v1/recording/stop');
    await page.goto(`${base}/#/`);
    await page.waitForSelector('.cam-card');
    await sleep(800);
    await page.evaluate(() => fetch('/mock/offline?ms=60000'));
    await page.waitForSelector('text=Disconnected from coprocessor', { timeout: 15_000 });
    await shot(page, 'phone-overview-disconnected', theme, false);
    daemon.downUntil = 0;
    await ctx.close();
  }

  // ---- phone 320 ----
  {
    const { ctx, page } = await context(320, 700, 2);
    await page.goto(`${base}/#/recordings`);
    await page.waitForSelector('text=Saved recordings');
    await sleep(1500);
    await shot(page, 'phone320-recordings', theme);
    await page.goto(`${base}/#/`);
    await page.waitForSelector('.cam-card');
    await sleep(2000);
    await shot(page, 'phone320-overview', theme);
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
