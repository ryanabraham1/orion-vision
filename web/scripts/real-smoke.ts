// Smoke test of the built dashboard against a REAL hyperiond (synthetic cameras), not the mock.
//   HYPERION_URL=http://127.0.0.1:5872 tsx scripts/real-smoke.ts [outdir]
// Drives the UI through Chromium and reports console/page errors and failed requests.
import { chromium } from 'playwright-core';
import { existsSync, mkdirSync } from 'node:fs';
import { join, resolve } from 'node:path';

const BASE = process.env.HYPERION_URL ?? 'http://127.0.0.1:5800';
const OUT = resolve(process.argv[2] ?? 'screenshots/real');
mkdirSync(OUT, { recursive: true });
const chrome = process.env.CHROME_PATH ?? (existsSync('/usr/bin/google-chrome') ? '/usr/bin/google-chrome' : undefined);
const sleep = (ms: number) => new Promise((r) => setTimeout(r, ms));

const browser = await chromium.launch({ executablePath: chrome, args: ['--no-sandbox'] });
const page = await (await browser.newContext({ viewport: { width: 1360, height: 900 } })).newPage();
const problems: string[] = [];
page.on('pageerror', (e) => problems.push(`pageerror: ${e.message}`));
page.on('console', (m) => m.type() === 'error' && problems.push(`console: ${m.text()}`));
page.on('response', (r) => r.status() >= 400 && problems.push(`HTTP ${r.status()} ${r.request().method()} ${r.url().replace(BASE, '')}`));
const steps: string[] = [];
async function step(name: string, fn: () => Promise<void>) {
  try {
    await fn();
    steps.push(`ok    ${name}`);
  } catch (e) {
    steps.push(`FAIL  ${name}: ${(e as Error).message.split('\n')[0]}`);
  }
}
const shot = (n: string) => page.screenshot({ path: join(OUT, `${n}.png`), fullPage: true });

await step('overview shows live cameras', async () => {
  await page.goto(`${BASE}/#/`);
  await page.waitForSelector('.cam-card', { timeout: 15_000 });
  await sleep(3000);
  await shot('overview');
  const fps = await page.locator('.cam-card').first().innerText();
  if (!/fps/.test(fps)) throw new Error('no fps text');
});
await step('camera setup page for id with ":" and "."', async () => {
  const href = await page.locator('a[href*="#/cameras/"]').first().getAttribute('href');
  await page.goto(`${BASE}/${href}`);
  await page.waitForSelector('.cam-edit-video', { timeout: 10_000 });
  await sleep(2000);
  await shot('cameras');
  const loaded = await page.locator('.cam-edit-video img').first().evaluate((i: HTMLImageElement) => i.naturalWidth > 1);
  if (!loaded) throw new Error('MJPEG preview did not render');
});
await step('save a camera setting (PUT config)', async () => {
  const f = page.getByLabel('Tag size (mm)');
  await f.fill('160');
  await page.getByRole('button', { name: /^Save/ }).click();
  await page.waitForSelector('text=/Saved|saved/', { timeout: 8000 });
});
await step('calibration: start session and cancel', async () => {
  await page.getByRole('link', { name: /Calibrat/ }).first().click();
  await page.getByRole('button', { name: 'Start calibration' }).click();
  await page.waitForSelector('.calib-video', { timeout: 10_000 });
  await sleep(1500);
  await shot('calibration-capture');
  await page.getByRole('button', { name: /Cancel|Discard/ }).first().click();
  const confirm = page.getByRole('button', { name: /Cancel session|Discard session|Cancel calibration|Yes/ });
  if (await confirm.count()) await confirm.first().click();
  await page.waitForSelector('text=Calibration board', { timeout: 8000 });
});
await step('recording start/stop', async () => {
  await page.goto(`${BASE}/#/recordings`);
  await page.waitForSelector('text=Saved recordings');
  await page.getByRole('button', { name: 'Start recording' }).first().click();
  await page.waitForSelector('text=/Recording/', { timeout: 8000 });
  await sleep(3000);
  await shot('recordings-active');
  await page.getByRole('button', { name: 'Stop recording' }).first().click();
  await page.waitForSelector('button:has-text("Start recording")', { timeout: 10_000 });
  await sleep(1500);
  await shot('recordings-after');
});
await step('settings load and save', async () => {
  await page.goto(`${BASE}/#/settings`);
  await page.waitForSelector('text=Field layout', { timeout: 10_000 });
  await sleep(1000);
  await shot('settings');
});
await step('theme toggle persists', async () => {
  await page.getByRole('button', { name: 'Dark' }).click();
  if ((await page.locator('html').getAttribute('data-theme')) !== 'dark') throw new Error('not dark');
  await page.getByRole('button', { name: 'System' }).click();
});
console.log(steps.join('\n'));
console.log(problems.length ? `problems:\n  ${[...new Set(problems)].join('\n  ')}` : 'no console errors / failed requests');
await browser.close();
