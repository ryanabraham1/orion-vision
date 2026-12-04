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
  const ctx = await browser.newContext({ viewport: { width: 1360, height: 900 }, colorScheme: theme });
  await ctx.addInitScript((t) => localStorage.setItem('hyperion.theme', t), theme);
  const page = await ctx.newPage();
  const errors: string[] = [];
  page.on('pageerror', (e) => errors.push(`pageerror: ${e.message}`));
  page.on('console', (m) => m.type() === 'error' && errors.push(`console: ${m.text()}`));

  console.log(`[${theme}]`);
  await page.goto(`${base}/#/`);
  await page.waitForSelector('.cam-card');
  await sleep(2200);
  await shot(page, 'overview', theme);

  await page.goto(`${base}/#/cameras/${encodeURIComponent(CAM)}`);
  await page.waitForSelector('.cam-edit-video');
  await sleep(1800);
  await shot(page, 'cameras', theme);

  await page.goto(`${base}/#/calibration/${encodeURIComponent(CAM)}`);
  await page.waitForSelector('text=Calibration board');
  await shot(page, 'calibration-setup', theme);

  await page.getByRole('button', { name: 'Start calibration' }).click();
  await page.waitForSelector('.calib-video');
  const cam = daemon.cams.find((c) => c.id === CAM)!;
  const add = (daemon as unknown as { addCapture: (s: unknown, i: number) => void }).addCapture.bind(daemon);
  for (let i = 0; i < 13; i++) add(cam.session, i * 11);
  await sleep(2500);
  await shot(page, 'calibration-capture', theme);

  await page.getByRole('button', { name: /^Solve with/ }).click();
  await page.waitForSelector('text=Accept and save', { timeout: 10_000 });
  await shot(page, 'calibration-result', theme);
  await page.getByRole('button', { name: 'Discard' }).click();
  await page.getByRole('button', { name: 'Discard result' }).click();

  await page.evaluate(() => fetch('/api/v1/recording/start', { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify({ label: 'qm42' }) }));
  await page.goto(`${base}/#/recordings`);
  await page.waitForSelector('text=Saved recordings');
  await sleep(3000);
  await shot(page, 'recordings', theme);
  await page.evaluate(() => fetch('/api/v1/recording/stop', { method: 'POST' }));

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
  await page.close();

  // Phone and tablet widths.
  const small = await browser.newContext({ viewport: { width: 390, height: 844 }, colorScheme: theme, deviceScaleFactor: 2 });
  await small.addInitScript((t) => localStorage.setItem('hyperion.theme', t), theme);
  const sp = await small.newPage();
  sp.on('pageerror', (e) => errors.push(`pageerror(phone): ${e.message}`));
  await sp.goto(`${base}/#/`);
  await sp.waitForSelector('.cam-card', { timeout: 20_000 });
  await sleep(2000);
  await shot(sp, 'phone-overview', theme);
  await sp.getByRole('button', { name: 'Menu' }).click();
  await shot(sp, 'phone-menu', theme, false);
  await sp.goto(`${base}/#/cameras/${encodeURIComponent(CAM)}`);
  await sp.waitForSelector('.cam-edit-video');
  await sleep(1500);
  await shot(sp, 'phone-cameras', theme);
  await small.close();

  const tablet = await browser.newContext({ viewport: { width: 820, height: 1100 }, colorScheme: theme });
  await tablet.addInitScript((t) => localStorage.setItem('hyperion.theme', t), theme);
  const tp = await tablet.newPage();
  await tp.goto(`${base}/#/recordings`);
  await tp.waitForSelector('text=Saved recordings');
  await sleep(1500);
  await shot(tp, 'tablet-recordings', theme);
  await tablet.close();

  await ctx.close();
  await mock.close();
  if (errors.length) console.log(`  console/page errors:\n    ${[...new Set(errors)].join('\n    ')}`);
}

const browser = await chromium.launch({ executablePath: chromePath(), args: ['--no-sandbox'] });
try {
  for (const theme of ['light', 'dark'] as const) await run(browser, theme);
} finally {
  await browser.close();
}
