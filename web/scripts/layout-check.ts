// Layout and accessibility checks in real Chromium against the mock daemon serving the production build.
//   npm run build && npm run check:layout
// For every page, theme and viewport width (320/390/768/1024/1360) it asserts:
//   - the page never scrolls sideways (documentElement.scrollWidth <= viewport width),
//   - on phones/tablets (< 768 px) buttons, inputs, selects, checkbox hit areas and table icon buttons are >= 44 px,
//   - the unsaved-changes bar is stuck to the bottom of the viewport,
//   - secondary text meets 4.5:1 on every surface it sits on (both themes),
//   - the disconnected banner shows within 2.5 s of the daemon going away, also at phone width.
import { chromium, type Page } from 'playwright-core';
import { existsSync, readdirSync } from 'node:fs';
import { homedir } from 'node:os';
import { join, resolve } from 'node:path';
import { startMockServer } from '../mock/server';

const DIST = resolve(import.meta.dirname, '../dist');
const CAM = 'usb-0:1.2';
const WIDTHS = [320, 390, 768, 1024, 1360];
const sleep = (ms: number) => new Promise((r) => setTimeout(r, ms));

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

const failures: string[] = [];
const fail = (msg: string) => {
  failures.push(msg);
  console.log(`  FAIL ${msg}`);
};

/** Elements that stick out of the viewport on the right (for the failure message). */
async function overflowers(page: Page): Promise<string[]> {
  return page.evaluate(() => {
    const vw = document.documentElement.clientWidth;
    const out: string[] = [];
    for (const el of document.querySelectorAll('body *')) {
      const r = el.getBoundingClientRect();
      if (r.width === 0 || r.right <= vw + 0.5) continue;
      // ignore things inside an intentionally scrollable region
      if (el.closest('.table-wrap, .logbox, .vlist, [data-scroll]')) continue;
      const cs = getComputedStyle(el);
      if (cs.position === 'fixed' || cs.visibility === 'hidden' || cs.display === 'none') continue;
      out.push(`${el.tagName.toLowerCase()}.${(el.getAttribute('class') ?? '').split(' ')[0]} right=${Math.round(r.right)} (viewport ${vw})`);
      if (out.length >= 5) break;
    }
    return out;
  });
}

async function checkNoSideScroll(page: Page, label: string, width: number) {
  const m = await page.evaluate(() => ({ sw: document.documentElement.scrollWidth, cw: document.documentElement.clientWidth }));
  if (m.sw > m.cw) fail(`${label} @${width}: scrolls sideways (scrollWidth ${m.sw} > ${m.cw}); ${(await overflowers(page)).join('; ')}`);
}

async function checkTargets(page: Page, label: string, width: number) {
  if (width >= 768) return;
  const small = await page.evaluate(() => {
    const out: string[] = [];
    const visible = (r: DOMRect, el: Element) => r.width > 0 && r.height > 0 && getComputedStyle(el).visibility !== 'hidden' && !el.closest('.sr-only, .skip-link');
    const name = (el: Element) => (el.getAttribute('aria-label') ?? el.textContent ?? '').trim().slice(0, 28);
    const sel = 'button, a.btn, a.icon-btn, .nav a, input:not([type=hidden]):not([type=file]), select, textarea';
    for (const el of document.querySelectorAll(sel)) {
      if (el.closest('.sr-only')) continue;
      let r = el.getBoundingClientRect();
      if (el instanceof HTMLInputElement && el.type === 'checkbox') {
        // the hit area is the label that wraps the box (or the row label)
        const lab = el.closest('label');
        if (lab) r = lab.getBoundingClientRect();
      }
      if (!visible(r, el)) continue;
      if (r.height < 43.5 || (el instanceof HTMLInputElement && el.type === 'checkbox' && r.width < 43.5)) out.push(`${el.tagName.toLowerCase()} "${name(el)}" ${Math.round(r.width)}x${Math.round(r.height)}`);
    }
    return out;
  });
  if (small.length) fail(`${label} @${width}: tap targets under 44px: ${[...new Set(small)].slice(0, 8).join(', ')}`);
}

const hex = (c: string) => {
  const m = /rgba?\((\d+), (\d+), (\d+)/.exec(c);
  return m ? [Number(m[1]), Number(m[2]), Number(m[3])] : [0, 0, 0];
};
const lum = ([r, g, b]: number[]) => {
  const f = (v: number) => ((v /= 255) <= 0.03928 ? v / 12.92 : ((v + 0.055) / 1.055) ** 2.4);
  return 0.2126 * f(r!) + 0.7152 * f(g!) + 0.0722 * f(b!);
};
const ratio = (a: number[], b: number[]) => {
  const [x, y] = [lum(a), lum(b)].sort((p, q) => q - p);
  return (x! + 0.05) / (y! + 0.05);
};

/** Contrast of --text-2 (and the status colours) on every surface token. */
async function checkTokens(page: Page, theme: string) {
  const t = await page.evaluate(() => {
    const cs = getComputedStyle(document.documentElement);
    const probe = (v: string) => {
      const d = document.createElement('div');
      d.style.color = `var(${v})`;
      document.body.appendChild(d);
      const c = getComputedStyle(d).color;
      d.remove();
      return c;
    };
    const names = ['--text-2', '--text', '--ok', '--warn', '--bad', '--surface', '--bg', '--fill', '--stage-1', '--stage-2', '--stage-3', '--stage-4', '--core-little'];
    return Object.fromEntries(names.map((n) => [n, n.startsWith('--stage-5') ? '' : probe(n)])) as Record<string, string> & { _: string };
    void cs;
  });
  const c = (n: string) => hex(t[n]!);
  for (const fg of ['--text-2', '--text', '--ok', '--warn', '--bad']) {
    for (const bg of ['--surface', '--bg', '--fill']) {
      const r = ratio(c(fg), c(bg));
      if (r < 4.5) fail(`${theme}: ${fg} on ${bg} is ${r.toFixed(2)}:1 (< 4.5)`);
    }
  }
  for (const g of ['--stage-1', '--stage-2', '--stage-3', '--stage-4']) {
    const r = ratio(c(g), c('--surface'));
    if (r < 3) fail(`${theme}: ${g} on --surface is ${r.toFixed(2)}:1 (< 3)`);
  }
  // neighbouring stages must be clearly apart
  const stages = ['--stage-1', '--stage-2', '--stage-3', '--stage-4'];
  for (let i = 1; i < stages.length; i++) {
    const r = ratio(c(stages[i - 1]!), c(stages[i]!));
    if (r < 1.4) fail(`${theme}: ${stages[i - 1]} vs ${stages[i]} only ${r.toFixed(2)}:1 apart`);
  }
}

async function main() {
  const browser = await chromium.launch({ executablePath: chromePath(), args: ['--no-sandbox'] });
  const mock = await startMockServer({ port: 0, staticDir: DIST, root: true });
  const base = `http://127.0.0.1:${mock.port}`;
  try {
    for (const theme of ['light', 'dark'] as const) {
      console.log(`[${theme}] contrast tokens`);
      const tctx = await browser.newContext({ colorScheme: theme });
      await tctx.addInitScript('window.__name = (f) => f;'); // tsx's keepNames helper, needed inside page.evaluate
      const tp = await tctx.newPage();
      await tp.goto(`${base}/#/`);
      await tp.waitForSelector('.cam-card');
      await checkTokens(tp, theme);
      await tctx.close();

      for (const width of WIDTHS) {
        console.log(`[${theme}] ${width}px`);
        const ctx = await browser.newContext({ viewport: { width, height: width < 768 ? 800 : 900 }, colorScheme: theme, hasTouch: width < 768 });
        await ctx.addInitScript('window.__name = (f) => f;');
        await ctx.addInitScript((t) => localStorage.setItem('hyperion.theme', t), theme);
        const page = await ctx.newPage();
        const errors: string[] = [];
        page.on('pageerror', (e) => errors.push(e.message));

        const visit = async (label: string, hash: string, ready: string, after?: () => Promise<unknown>) => {
          await page.goto(`${base}/${hash}`);
          await page.reload();
          await page.waitForSelector(ready, { timeout: 15_000 });
          await sleep(600);
          if (after) await after();
          await checkNoSideScroll(page, label, width);
          await checkTargets(page, label, width);
        };

        await visit('overview', '#/', '.cam-card');
        // Show the cores list: the long list must not widen anything either.
        await page.getByRole('button', { name: 'Show cores' }).click();
        await checkNoSideScroll(page, 'overview (cores open)', width);
        await visit('cameras', `#/cameras/${encodeURIComponent(CAM)}`, '.cam-edit-video');
        await page.getByRole('button', { name: /Advanced detection/ }).click();
        await checkNoSideScroll(page, 'cameras (advanced open)', width);
        await checkTargets(page, 'cameras (advanced open)', width);

        // dirty bar sticks to the bottom of the viewport
        const dist = page.getByLabel('Max tag distance (m)');
        await dist.fill('7.7');
        const bar = page.locator('.dirty-bar');
        await bar.waitFor({ timeout: 3000 });
        await page.evaluate(() => window.scrollTo(0, 0));
        const b = await bar.boundingBox();
        const vh = page.viewportSize()!.height;
        if (!b || b.y + b.height > vh + 0.5 || b.y + b.height < vh - 40) fail(`cameras @${width}: unsaved bar not stuck to the viewport bottom (y=${b?.y}, h=${b?.height}, viewport ${vh})`);
        await checkNoSideScroll(page, 'cameras (dirty)', width);
        await checkTargets(page, 'cameras (dirty)', width);
        await page.getByRole('button', { name: 'Discard' }).click();

        await visit('calibration', `#/calibration/${encodeURIComponent(CAM)}`, 'text=Calibration board');
        await page.getByRole('button', { name: 'Start calibration' }).click();
        await page.waitForSelector('.calib-video');
        const cam = mock.daemon.cams.find((c) => c.id === CAM)!;
        const add = (mock.daemon as unknown as { addCapture: (s: unknown, i: number) => void }).addCapture.bind(mock.daemon);
        for (let i = 0; i < 12; i++) add(cam.session, i * 11);
        await sleep(1500);
        await checkNoSideScroll(page, 'calibration (capture)', width);
        await checkTargets(page, 'calibration (capture)', width);
        const rows = await page.evaluate(() => {
          const l = document.querySelector('.vlist') as HTMLElement | null;
          return l ? { h: l.clientHeight, sh: l.scrollHeight } : null;
        });
        if (!rows || rows.h > 6 * 44 + 1) fail(`calibration @${width}: captured views list is ${rows?.h}px tall (cap is ${6 * 44})`);
        await page.getByRole('button', { name: 'Cancel', exact: true }).first().click();
        await page.getByRole('button', { name: 'Cancel calibration' }).click();

        await page.evaluate(() => fetch('/api/v1/recording/start', { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify({ label: 'qm42' }) }));
        await visit('recordings (recording)', '#/recordings', 'text=Saved recordings', () => sleep(1200));
        const pill = await page.locator('.rec-pill').count();
        if (!pill) fail(`recordings @${width}: no REC pill while recording`);
        await page.evaluate(() => fetch('/api/v1/recording/stop', { method: 'POST' }));
        await visit('recordings', '#/recordings', 'text=Saved recordings', () => sleep(800));
        await visit('settings', '#/settings', 'text=Field layout');

        if (width < 900) {
          await page.goto(`${base}/#/`);
          await page.waitForSelector('.cam-card');
          await page.getByRole('button', { name: 'Menu' }).click();
          await checkNoSideScroll(page, 'menu sheet', width);
          await checkTargets(page, 'menu sheet', width);
          await page.keyboard.press('Escape');
        }

        // the disconnected banner must show quickly, including on phones
        await page.goto(`${base}/#/`);
        await page.waitForSelector('.cam-card');
        await sleep(800);
        const t0 = Date.now();
        await page.evaluate(() => fetch('/mock/offline?ms=8000'));
        try {
          await page.waitForSelector('text=Disconnected from coprocessor', { timeout: 4000 });
          const dt = Date.now() - t0;
          if (dt > 2500) fail(`overview @${width}: disconnected banner took ${dt} ms`);
          await checkNoSideScroll(page, 'overview (offline)', width);
          const vis = await page.locator('.banner').boundingBox();
          if (!vis || vis.y < 0 || vis.y > 120) fail(`overview @${width}: banner is not near the top (y=${vis?.y})`);
          console.log(`  banner after ${dt} ms`);
        } catch {
          fail(`overview @${width}: no disconnected banner within 4 s`);
        }
        mock.daemon.downUntil = 0;
        if (errors.length) fail(`${width}px page errors: ${[...new Set(errors)].join(' | ')}`);
        await ctx.close();
      }
    }
  } finally {
    await mock.close();
    await browser.close();
  }
  if (failures.length) {
    console.log(`\n${failures.length} layout check(s) failed`);
    process.exit(1);
  }
  console.log('\nall layout checks passed');
}

await main();
