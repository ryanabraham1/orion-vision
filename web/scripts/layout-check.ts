// Layout, accessibility and behaviour checks in real Chromium against the mock daemon serving the production build.
//   npm run build && npm run check:layout
//
// 1. Layout, per theme (light/dark) and width (320/390/768/1024/1360), for every page AND every state (cameras advanced/dirty/dialog,
//    calibration setup/capture/result, recording running, dialogs, disconnected, menu sheet, ...):
//      - the page never scrolls sideways,
//      - at 320 and 390 px EVERY interactive element (a, button, input, select, textarea, [role=button], summary, label-wrapped
//        checkboxes) has a real clickable box of at least 44 x 44 px (measured on the element or its wrapping label, not on a pseudo-element),
//      - the unsaved bar sticks to the viewport bottom, the captured-views list is capped,
//      - while disconnected: the banner floats (nothing moves), live cards carry a neutral "Stale · last update Ns ago", their fills fade
//        but every text stays >= 4.5:1, nothing is green, previews say "No connection", actions that need the daemon are disabled
//        (the Calibrate link too), the sidebar says "Disconnected"; on phones the banner is one compact line that never touches the
//        page heading or the primary action.
//      - highlighted rows (selected recording, left-out captured view) keep their text on the card's text edge with room around it,
//        overview rows share one height, camera previews are not letterboxed with wide bars, a long camera name never wraps the fps readout.
// 2. Colour: contrast of the text tokens, status colours and the placeholder, in both themes.
// 3. Behaviour: Tab order and visible focus on every page (every control reachable, in DOM order, not hidden under a sticky bar),
//    every dialog and the phone menu (focus moves in, Tab is trapped, Esc closes, focus returns to the trigger), every destructive
//    confirmation (Cancel changes nothing, confirm calls the daemon), the leave guard on Cameras/Settings/Recordings,
//    prefers-reduced-motion, and the disabled-button style.
import { chromium, type Browser, type BrowserContext, type Page } from 'playwright-core';
import { existsSync, readdirSync } from 'node:fs';
import { homedir } from 'node:os';
import { join, resolve } from 'node:path';
import { startMockServer } from '../mock/server';

const DIST = resolve(import.meta.dirname, '../dist');
const CAM = 'usb-0:1.2';
const enc = encodeURIComponent;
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
const expect = (cond: unknown, msg: string) => {
  if (!cond) fail(msg);
};

type Mock = Awaited<ReturnType<typeof startMockServer>>;

// ---------------------------------------------------------------------------------------------------------------- geometry

async function overflowers(page: Page): Promise<string[]> {
  return page.evaluate(() => {
    const vw = document.documentElement.clientWidth;
    const out: string[] = [];
    for (const el of document.querySelectorAll('body *')) {
      const r = el.getBoundingClientRect();
      if (r.width === 0 || r.right <= vw + 0.5) continue;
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

/** Every interactive element, measured as the real clickable box (an input's wrapping label counts for checkboxes). */
async function checkTargets(page: Page, label: string, width: number) {
  const small = await page.evaluate(() => {
    const out: string[] = [];
    const sel = 'a[href], button, input:not([type=hidden]), select, textarea, [role=button], summary';
    const name = (el: Element) => (el.getAttribute('aria-label') ?? el.textContent ?? el.getAttribute('placeholder') ?? '').trim().replace(/\s+/g, ' ').slice(0, 30);
    for (const el of document.querySelectorAll(sel)) {
      if (el.closest('.sr-only, [hidden]') || (el as HTMLInputElement).disabled) continue;
      if (el instanceof HTMLInputElement && el.type === 'file') continue;
      const cs = getComputedStyle(el);
      if (cs.visibility === 'hidden' || cs.display === 'none') continue;
      let box: Element = el;
      if (el instanceof HTMLInputElement && (el.type === 'checkbox' || el.type === 'radio')) {
        const wrapped = el.closest('label');
        const labelFor = el.id ? document.querySelector(`label[for="${CSS.escape(el.id)}"]`) : null;
        const cands = [wrapped, labelFor].filter(Boolean) as Element[];
        // any label that toggles the box is a real hit area: take the one that is closest to a 44px square
        const m = (e: Element) => Math.min(e.getBoundingClientRect().width, e.getBoundingClientRect().height);
        box = cands.sort((a, b) => m(b) - m(a))[0] ?? el;
      }
      const r = box.getBoundingClientRect();
      if (r.width === 0 || r.height === 0) continue;
      if (r.width < 43.5 || r.height < 43.5) out.push(`${el.tagName.toLowerCase()}${el.className && typeof el.className === 'string' ? '.' + el.className.split(' ')[0] : ''} "${name(el)}" ${Math.round(r.width)}x${Math.round(r.height)}`);
    }
    return out;
  });
  if (small.length) fail(`${label} @${width}: hit areas under 44px: ${[...new Set(small)].slice(0, 10).join(', ')}`);
}

let lastStep = '';
async function audit(page: Page, label: string, width: number) {
  lastStep = label;
  await checkNoSideScroll(page, label, width);
  if (width <= 390) await checkTargets(page, label, width);
}

// ---------------------------------------------------------------------------------------------------------------- colour

const rgb = (c: string) => {
  const m = /rgba?\((\d+), (\d+), (\d+)(?:, ([\d.]+))?/.exec(c);
  return m ? { c: [Number(m[1]), Number(m[2]), Number(m[3])], a: m[4] === undefined ? 1 : Number(m[4]) } : { c: [0, 0, 0], a: 1 };
};
const lum = ([r, g, b]: number[]) => {
  const f = (v: number) => ((v /= 255) <= 0.03928 ? v / 12.92 : ((v + 0.055) / 1.055) ** 2.4);
  return 0.2126 * f(r!) + 0.7152 * f(g!) + 0.0722 * f(b!);
};
const ratio = (a: number[], b: number[]) => {
  const [x, y] = [lum(a), lum(b)].sort((p, q) => q - p);
  return (x! + 0.05) / (y! + 0.05);
};

async function checkTokens(page: Page, theme: string) {
  const t = await page.evaluate(() => {
    const probe = (v: string) => {
      const d = document.createElement('div');
      d.style.color = `var(${v})`;
      document.body.appendChild(d);
      const c = getComputedStyle(d).color;
      d.remove();
      return c;
    };
    const names = ['--text-2', '--text', '--ok', '--warn', '--bad', '--surface', '--bg', '--fill', '--stage-1', '--stage-2', '--stage-3', '--stage-4', '--placeholder'];
    return Object.fromEntries(names.map((n) => [n, probe(n)])) as Record<string, string>;
  });
  const c = (n: string) => rgb(t[n]!).c;
  for (const fg of ['--text-2', '--text', '--ok', '--warn', '--bad', '--placeholder']) {
    for (const bg of ['--surface', '--bg', '--fill']) {
      const r = ratio(c(fg), c(bg));
      if (r < 4.5) fail(`${theme}: ${fg} on ${bg} is ${r.toFixed(2)}:1 (< 4.5)`);
    }
  }
  for (const g of ['--stage-1', '--stage-2', '--stage-3', '--stage-4']) {
    const r = ratio(c(g), c('--surface'));
    if (r < 3) fail(`${theme}: ${g} on --surface is ${r.toFixed(2)}:1 (< 3)`);
  }
  const stages = ['--stage-1', '--stage-2', '--stage-3', '--stage-4'];
  for (let i = 1; i < stages.length; i++) {
    const r = ratio(c(stages[i - 1]!), c(stages[i]!));
    if (r < 1.4) fail(`${theme}: ${stages[i - 1]} vs ${stages[i]} only ${r.toFixed(2)}:1 apart`);
  }
}

/** The real placeholder of real inputs: >= 4.5:1 on the input background, and not styled like typed text. */
async function checkPlaceholders(page: Page, theme: string) {
  const list = await page.evaluate(() =>
    [...document.querySelectorAll('input[placeholder]')].map((el) => {
      const ph = getComputedStyle(el, '::placeholder');
      const cs = getComputedStyle(el);
      return { name: el.getAttribute('placeholder'), color: ph.color, opacity: ph.opacity, italic: ph.fontStyle, family: ph.fontFamily, bg: cs.backgroundColor, text: cs.color, textStyle: cs.fontStyle };
    }),
  );
  expect(list.length > 0, `${theme}: no input with a placeholder found to check`);
  for (const p of list) {
    const fg = rgb(p.color);
    const eff = Number(p.opacity) * fg.a;
    const bg = rgb(p.bg).c;
    const blended = fg.c.map((v, i) => Math.round(v * eff + bg[i]! * (1 - eff)));
    const r = ratio(blended, bg);
    if (r < 4.5) fail(`${theme}: placeholder "${p.name}" is ${r.toFixed(2)}:1 on its input (< 4.5)`);
    if (p.italic !== 'italic' || p.textStyle === 'italic') fail(`${theme}: placeholder "${p.name}" is not set apart from typed text (italic)`);
    if (!/^"?Inter/.test(p.family)) fail(`${theme}: placeholder "${p.name}" is set in ${p.family}, every placeholder is italic Inter`);
  }
}

// ---------------------------------------------------------------------------------------------------------------- helpers

type Pg = { page: Page; ctx: BrowserContext; mock: Mock; base: string; width: number; label: string };

function addCaptures(mock: Mock, n: number) {
  const cam = mock.daemon.cams.find((c) => c.id === CAM)!;
  const add = (mock.daemon as unknown as { addCapture: (s: unknown, i: number) => void }).addCapture.bind(mock.daemon);
  for (let i = 0; i < n; i++) add(cam.session, i * 11);
}

async function go(p: Pg, hash: string, ready: string, settle = 600) {
  lastStep = `go ${hash}`;
  await p.page.goto(`${p.base}/${hash}`);
  await p.page.reload();
  await p.page.waitForSelector(ready, { timeout: 15_000 });
  await sleep(settle);
}

/** Network gone: the stream drops, the banner floats in, everything live turns stale. */
async function goOffline(p: Pg) {
  await p.ctx.setOffline(true);
  await p.page.waitForSelector('.banner', { timeout: 6000 });
  await sleep(1300);
}
async function goOnline(p: Pg) {
  await p.ctx.setOffline(false); // the browser's "online" event reconnects at once; Retry now is the fallback
  const gone = await p.page.waitForSelector('.banner', { state: 'detached', timeout: 4000 }).then(() => true, () => false);
  if (!gone) {
    await p.page.getByRole('button', { name: 'Retry now' }).click({ timeout: 3000 }).catch(() => undefined);
    await p.page.waitForSelector('.banner', { state: 'detached', timeout: 15_000 });
  }
  await sleep(500);
}

/** Everything that must hold while the daemon is unreachable. Call between goOffline and goOnline. */
async function checkStale(p: Pg, label: string, before: { h1: number | null; nav: number | null }) {
  const { page, width } = p;
  const r = await page.evaluate(() => {
    const ok = (() => {
      const d = document.createElement('div');
      d.style.color = 'var(--ok)';
      document.body.appendChild(d);
      const c = getComputedStyle(d).color;
      d.remove();
      return c;
    })();
    const green: string[] = [];
    for (const el of document.querySelectorAll('.ok, .status.ok, .dot.ok, [data-tone="ok"], .steps li, .progress-fill')) {
      const cs = getComputedStyle(el);
      if ([cs.color, cs.backgroundColor, cs.borderTopColor].includes(ok)) green.push(`${el.className || el.tagName}`);
    }
    const cards = [...document.querySelectorAll('.card.live, .cam-card')];
    const live = cards.map((c) => ({
      stale: c.getAttribute('data-stale') === 'true',
      tag: !!c.querySelector('.stale-tag'),
    }));
    // fills (bars, swatches, strips) fade; the text next to them does not
    const fills = [...document.querySelectorAll('.card.live :is(.bar, .stagebar, .core-strip, .progress, .sw), .cam-card :is(.bar, .stagebar, .sw)')].map((f) => Number(getComputedStyle(f).opacity));
    // every text in a stale card: effective colour (own alpha x ancestor opacities) over the nearest opaque background, >= 4.5:1
    const parse = (c: string) => {
      const m = /rgba?\(([\d.]+), ([\d.]+), ([\d.]+)(?:, ([\d.]+))?/.exec(c);
      return m ? { rgb: [Number(m[1]), Number(m[2]), Number(m[3])], a: m[4] === undefined ? 1 : Number(m[4]) } : { rgb: [0, 0, 0], a: 0 };
    };
    const L = (v: number[]) => {
      const f = (x: number) => ((x /= 255) <= 0.03928 ? x / 12.92 : ((x + 0.055) / 1.055) ** 2.4);
      return 0.2126 * f(v[0]!) + 0.7152 * f(v[1]!) + 0.0722 * f(v[2]!);
    };
    const surface = parse(getComputedStyle(document.body).backgroundColor).rgb;
    const lows: string[] = [];
    let worst = 99;
    for (const card of cards) {
      const walker = document.createTreeWalker(card, NodeFilter.SHOW_TEXT);
      const seen = new Set<Element>();
      for (let n = walker.nextNode(); n; n = walker.nextNode()) {
        const el = n.parentElement;
        if (!el || seen.has(el) || !(n.textContent ?? '').trim() || el.closest('.video, svg, .sr-only, :disabled, [aria-disabled="true"]')) continue; // disabled controls are exempt from contrast rules
        seen.add(el);
        const cs = getComputedStyle(el);
        if (cs.visibility === 'hidden' || cs.display === 'none') continue;
        let op = 1;
        for (let e: Element | null = el; e; e = e.parentElement) op *= Number(getComputedStyle(e).opacity);
        let bg = surface;
        for (let e: Element | null = el; e; e = e.parentElement) {
          const b = parse(getComputedStyle(e).backgroundColor);
          if (b.a > 0.99) {
            bg = b.rgb;
            break;
          }
        }
        const fg = parse(cs.color);
        const a = fg.a * op;
        const eff = fg.rgb.map((v, i) => v * a + bg[i]! * (1 - a));
        const [hi, lo] = [L(eff), L(bg)].sort((x, y) => y - x);
        const r = (hi! + 0.05) / (lo! + 0.05);
        worst = Math.min(worst, r);
        if (r < 4.5) lows.push(`"${(n.textContent ?? '').trim().slice(0, 18)}" ${r.toFixed(2)}:1`);
      }
    }
    const videos = [...document.querySelectorAll('.video')].map((v) => /No connection/.test(v.textContent ?? ''));
    const h1 = document.querySelector('main h1')?.getBoundingClientRect().top ?? null;
    const nav = document.querySelector('.nav')?.getBoundingClientRect().top ?? null;
    const slot = document.querySelector('.banner-slot')?.getBoundingClientRect().height ?? -1;
    const banner = document.querySelector('.banner')?.getBoundingClientRect();
    const primary = [...document.querySelectorAll('.ph-primary button')].map((b) => (b as HTMLButtonElement).disabled);
    const side = document.querySelector('.side-status')?.textContent ?? '';
    const shellStale = document.querySelector('.shell')?.getAttribute('data-stale') === 'true';
    // phones: the banner is one compact line and never touches the page heading or the primary action
    const box = (el: Element | null) => (el ? el.getBoundingClientRect() : null);
    const hit = (a: DOMRect | null, b: DOMRect | null) => !!a && !!b && a.width > 0 && b.width > 0 && a.left < b.right && a.right > b.left && a.top < b.bottom && a.bottom > b.top;
    const bb = box(document.querySelector('.banner'));
    const covers = [...document.querySelectorAll('main h1, main .page-head .sub, main .ph-primary button, main .ph-primary a')].filter((e) => hit(bb, box(e))).map((e) => e.tagName.toLowerCase() + '.' + (e.className || ''));
    const calibrate = [...document.querySelectorAll('a.btn')].filter((a) => a.textContent?.trim() === 'Calibrate').map((a) => ({ href: a.hasAttribute('href'), disabled: a.getAttribute('aria-disabled') === 'true' }));
    return { green, live, fills, lows, worst, videos, h1, nav, slot, bannerTop: banner?.top ?? -1, bannerH: bb?.height ?? -1, bannerBottom: bb?.bottom ?? -1, vh: innerHeight, covers, calibrate, primary, side, shellStale };
  });
  const L = `${label} @${width} (disconnected)`;
  expect(r.shellStale, `${L}: shell is not marked stale`);
  expect(r.side.includes('Disconnected'), `${L}: the sidebar/top bar does not say "Disconnected" (${r.side.trim().slice(0, 40)})`);
  expect(r.green.length === 0, `${L}: green/ok tones still shown: ${[...new Set(r.green)].slice(0, 4).join(', ')}`);
  r.live.forEach((c, i) => {
    expect(c.stale && c.tag, `${L}: live card #${i} lacks the stale state/label`);
  });
  expect(r.fills.every((o) => o < 0.7), `${L}: bars/swatches are not faded (opacity ${r.fills.filter((o) => o >= 0.7).join(',')})`);
  expect(r.lows.length === 0, `${L}: stale text below 4.5:1 (worst ${r.worst.toFixed(2)}): ${r.lows.slice(0, 4).join(', ')}`);
  expect(r.calibrate.every((c) => !c.href && c.disabled), `${L}: the Calibrate link is still a live link`);
  if (width < 900) {
    expect(r.bannerH > 0 && r.bannerH <= 48, `${L}: the phone banner is ${Math.round(r.bannerH)}px tall, expected one compact line (<= 48)`);
    expect(r.covers.length === 0, `${L}: the banner covers the page heading or the primary action: ${r.covers.join(', ')}`);
    expect(r.bannerBottom <= r.vh && r.bannerBottom > r.vh - 200, `${L}: the phone banner is not docked at the bottom of the viewport (bottom ${Math.round(r.bannerBottom)} of ${r.vh})`);
  }
  expect(r.videos.every(Boolean), `${L}: a preview has no "No connection" overlay`);
  expect(r.primary.every(Boolean), `${L}: the primary action is still enabled`);
  expect(r.slot === 0, `${L}: the banner slot takes layout space (${r.slot}px)`);
  if (before.h1 != null && r.h1 != null) expect(Math.abs(r.h1 - before.h1) < 1.5, `${L}: the page title moved ${Math.round(r.h1 - before.h1)}px when the banner appeared`);
  if (before.nav != null && r.nav != null) expect(Math.abs(r.nav - before.nav) < 1.5, `${L}: the navigation moved ${Math.round(r.nav - before.nav)}px when the connection dropped`);
  await audit(page, `${label} (disconnected)`, width);
}

async function positions(page: Page) {
  return page.evaluate(() => ({ h1: document.querySelector('main h1')?.getBoundingClientRect().top ?? null, nav: document.querySelector('.nav')?.getBoundingClientRect().top ?? null }));
}

/** A page visited in its default state, then disconnected, audited and reconnected. */
async function staleRound(p: Pg, label: string) {
  await p.page.evaluate(() => window.scrollTo(0, 0)); // measured at the top: text further down may legitimately re-wrap while stale
  const before = await positions(p.page);
  await goOffline(p);
  await checkStale(p, label, before);
  await goOnline(p);
}

// ---------------------------------------------------------------------------------------------------------------- layout run

async function layoutRun(browser: Browser, theme: 'light' | 'dark', width: number) {
  console.log(`[${theme}] ${width}px`);
  const mock = await startMockServer({ port: 0, staticDir: DIST, root: true });
  const base = `http://127.0.0.1:${mock.port}`;
  const ctx = await browser.newContext({ viewport: { width, height: width < 768 ? 800 : 900 }, colorScheme: theme, hasTouch: width < 768 });
  await ctx.addInitScript('window.__name = (f) => f;'); // tsx's keepNames helper, needed inside page.evaluate
  await ctx.addInitScript((t) => localStorage.setItem('orion.theme', t), theme);
  const page = await ctx.newPage();
  const errors: string[] = [];
  page.on('pageerror', (e) => errors.push(e.message));
  const p: Pg = { page, ctx, mock, base, width, label: '' };
  const A = (label: string) => audit(page, label, width);
  const click = async (name: string | RegExp, exact = false) => page.getByRole('button', { name, exact }).first().click();
  const dialogOpen = async (label: string) => {
    await page.getByRole('alertdialog').waitFor({ timeout: 3000 });
    await A(label);
  };

  try {
    // ---- overview
    await go(p, '#/', '.cam-card');
    await A('overview');
    await page.getByRole('button', { name: 'Show cores' }).click();
    await A('overview (cores open)');
    await page.getByRole('button', { name: 'Hide cores' }).click();
    // the three bottom cards take their height from their content; every row in them has the same height
    if (width >= 768) {
      const hs = await page.evaluate(() => [...document.querySelectorAll('.ov-grid .kv')].map((k) => Math.round(k.getBoundingClientRect().height)));
      expect(hs.length >= 10 && Math.max(...hs) - Math.min(...hs) <= 1, `overview @${width}: Time sync / System rows differ in height (${[...new Set(hs)].join('/')})`);
    }
    if (width >= 1280) {
      const strip = await page.evaluate(() => {
        const s = document.querySelector('.core-strip');
        if (!s) return null;
        const r = s.getBoundingClientRect();
        const tops = new Set([...s.children].map((c) => Math.round(c.getBoundingClientRect().top)));
        return { n: s.children.length, w: r.width, singleRow: tops.size === 1 };
      });
      expect(strip && strip.n > 0 && strip.singleRow, `overview @${width}: per-core load is not a single always-visible row of bars`);
    }
    // camera previews are 4:3 boxes without wide black bars; from 740 px the cards sit two to a row
    const cards = await page.evaluate(() => [...document.querySelectorAll('.cam-card')].map((c) => { const v = c.querySelector('.video')!.getBoundingClientRect(); const r = c.getBoundingClientRect(); return { w: Math.round(v.width), h: Math.round(v.height), top: Math.round(r.top) }; }));
    expect(cards.length >= 2 && cards.every((c) => c.w / c.h <= 1.45), `overview @${width}: a camera preview is letterboxed with wide bars (${cards.map((c) => `${c.w}x${c.h}`).join(', ')})`);
    if (width >= 768) expect(cards[0]!.top === cards[1]!.top, `overview @${width}: the two camera cards are not side by side`);
    // the cam links are real 44 px targets below 768 px
    if (width < 768) {
      const links = await page.evaluate(() => [...document.querySelectorAll('a.cam-link')].map((a) => { const r = a.getBoundingClientRect(); return [Math.round(r.width), Math.round(r.height)]; }));
      expect(links.length > 0 && links.every(([w, h]) => w! >= 44 && h! >= 44), `overview @${width}: a.cam-link is ${JSON.stringify(links)}, needs >= 44x44`);
    }
    await staleRound(p, 'overview');

    // ---- cameras: every tab
    await go(p, `#/cameras/${enc(CAM)}`, '.cam-edit-video');
    await A('cameras');
    for (const t of ['Detection', 'Speed', 'Mounting & pose', 'Stats']) {
      await page.getByRole('tab', { name: t, exact: true }).click();
      await sleep(200);
      await A(`cameras (${t} tab)`);
    }
    const srcText = await page.locator('.src-text').first().textContent();
    const srcTitle = await page.locator('.src-text').first().getAttribute('title');
    expect(srcText && srcTitle && srcText.includes('…') && srcTitle.length > srcText.length, `cameras @${width}: source is not middle-truncated with the full value in title (${srcText})`);
    expect(await page.getByRole('button', { name: 'Copy source' }).count() === 1, `cameras @${width}: no "Copy source" button`);
    // a long name wraps or truncates; the fps readout stays on one line
    await page.evaluate(() => fetch('/api/v1/cameras/usb-0%3A1.3/config', { method: 'PUT', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify({ nickname: 'rear-left-shooter-camera-long-9' }) }));
    await go(p, `#/cameras/${enc(CAM)}`, '.cam-edit-video');
    const tile = await page.evaluate(() => {
      const t = [...document.querySelectorAll('.tile')].find((x) => /rear-left/.test(x.textContent ?? ''));
      const num = t?.querySelector('.num');
      if (!num || !t) return null;
      const range = document.createRange(); // the text itself: the flex item may be stretched taller than its line
      range.selectNodeContents(num);
      return { lines: new Set([...range.getClientRects()].map((r) => Math.round(r.top))).size, right: num.getBoundingClientRect().right, tileRight: t.getBoundingClientRect().right, txt: num.textContent };
    });
    expect(tile && tile.lines === 1 && tile.right <= tile.tileRight, `cameras @${width}: the fps readout wraps or overflows in a tile with a long name (${tile?.lines} lines, "${tile?.txt}")`);
    await page.evaluate(() => fetch('/api/v1/cameras/usb-0%3A1.3/config', { method: 'PUT', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify({ nickname: 'rear' }) }));
    await go(p, `#/cameras/${enc(CAM)}?tab=detection`, '.cam-edit-video');
    await page.getByRole('button', { name: /Advanced detection/ }).click();
    await page.getByRole('button', { name: /Tracking tuning/ }).click();
    await A('cameras (advanced and tracking tuning open)');
    await page.getByRole('button', { name: /Advanced detection/ }).click();
    await page.getByRole('button', { name: 'More camera actions' }).click();
    await A('cameras (menu open)');
    await page.getByRole('menuitem', { name: 'Forget this camera' }).click();
    await dialogOpen('cameras (forget dialog)');
    await page.keyboard.press('Escape');
    await page.getByRole('tab', { name: 'Mounting & pose' }).click();
    const dist = page.getByLabel('Max tag distance (m)');
    await dist.fill('7.7');
    const bar = page.locator('.dirty-bar');
    await bar.waitFor({ timeout: 3000 });
    await page.evaluate(() => window.scrollTo(0, 0));
    const b = await bar.boundingBox();
    const vh = page.viewportSize()!.height;
    if (!b || b.y + b.height > vh + 0.5 || b.y + b.height < vh - 40) fail(`cameras @${width}: unsaved bar not stuck to the viewport bottom (y=${b?.y}, h=${b?.height}, viewport ${vh})`);
    await A('cameras (dirty)');
    await staleRound(p, 'cameras (dirty)');
    await click('Discard');
    await go(p, `#/cameras/${enc('usb-0:1.4')}`, 'text=Set up this camera');
    await A('cameras (set up a new camera)');

    // ---- calibration
    await go(p, `#/calibration/${enc(CAM)}`, 'text=Calibration board');
    await A('calibration (setup)');
    const lockBefore = await page.evaluate(() => document.querySelector('.steps')?.getBoundingClientRect().top ?? 0);
    await click('Start calibration');
    await page.waitForSelector('.calib-video');
    await sleep(900);
    const lockAfter = await page.evaluate(() => document.querySelector('.steps')?.getBoundingClientRect().top ?? 0);
    expect(Math.abs(lockAfter - lockBefore) < 1.5, `calibration @${width}: the steps moved ${Math.round(lockAfter - lockBefore)}px between setup and capture`);
    await A('calibration (capture, no views)');
    addCaptures(mock, 12);
    await sleep(1500);
    await A('calibration (capture)');
    const list = await page.evaluate(() => {
      const l = document.querySelector('.vlist') as HTMLElement | null;
      const first = l?.querySelector('li');
      return l ? { h: l.clientHeight, firstText: first?.textContent ?? '', head: document.querySelector('.card-head .small.muted')?.textContent ?? '' } : null;
    });
    expect(list && list.h <= 6 * 44 + 1, `calibration @${width}: captured views list is ${list?.h}px tall (cap is ${6 * 44})`);
    expect(list && /Left out/.test(list.firstText), `calibration @${width}: left-out views are not pinned to the top of the list`);
    expect(list && /\d+ captured · \d+ used/.test(list.head), `calibration @${width}: list header is "${list?.head}", expected "N captured · M used"`);
    // the left-out row: one short inline tag (no second line), text on the same edge as the other rows, background with room around it
    const lo = await page.evaluate(() => {
      const rej = document.querySelector('.vrow[data-rejected="true"]');
      const norm = document.querySelector('.vrow:not([data-rejected])');
      if (!rej || !norm) return null;
      const r = rej.getBoundingClientRect();
      const t = rej.firstElementChild!.getBoundingClientRect();
      const tn = norm.firstElementChild!.getBoundingClientRect();
      const title = [...document.querySelectorAll('.card-head h2')].find((h) => h.textContent === 'Captured views')!.getBoundingClientRect();
      const tag = rej.querySelector('.vtag')?.getBoundingClientRect();
      const err = rej.querySelector('.verr .mono')!.getBoundingClientRect();
      return { rowH: r.height, normH: norm.getBoundingClientRect().height, pad: t.left - r.left, textLeft: t.left, normLeft: tn.left, titleLeft: title.left, tagText: rej.querySelector('.vtag')?.textContent ?? '', sameLine: !!tag && Math.abs(tag.top + tag.height / 2 - (err.top + err.height / 2)) < 6, tagRight: tag?.right ?? 0, rowRight: r.right };
    });
    expect(lo && lo.rowH <= lo.normH + 1, `calibration @${width}: the left-out row is ${lo?.rowH}px tall vs ${lo?.normH}px (it should not need a second line)`);
    expect(lo && lo.pad >= 8 && lo.pad <= 12, `calibration @${width}: the left-out row has ${lo?.pad}px of inline padding, expected 8-12`);
    expect(lo && Math.abs(lo.textLeft - lo.normLeft) < 1.5 && Math.abs(lo.textLeft - lo.titleLeft) < 1.5, `calibration @${width}: left-out row text at x=${lo?.textLeft}, other rows ${lo?.normLeft}, card title ${lo?.titleLeft}`);
    expect(lo && lo.sameLine && /^Left out/.test(lo.tagText) && lo.tagRight <= lo.rowRight, `calibration @${width}: the "Left out" tag is not inline in the row (${lo?.tagText})`);
    if (width < 640) {
      const row = await page.evaluate(() => {
        const btns = [...document.querySelectorAll('.page-head .btn')].map((e) => e.getBoundingClientRect());
        return { n: btns.length, tops: new Set(btns.map((r) => Math.round(r.top))).size, right: Math.max(...btns.map((r) => r.right)) };
      });
      expect(row.n === 3 && row.tops === 1, `calibration @${width}: Solve, Print board and Cancel are not in one row (${row.n} buttons, ${row.tops} rows)`);
    }
    await staleRound(p, 'calibration (capture)');
    await click(/^Solve with/);
    await page.waitForSelector('text=Accept and save', { timeout: 10_000 });
    await sleep(400);
    const lockResult = await page.evaluate(() => document.querySelector('.calib-lock')?.textContent ?? '');
    expect(lockResult.trim() === '', `calibration @${width}: the "Locked while a session is running" hint is still shown on the review step`);
    await A('calibration (result)');
    await click('Discard', true);
    await dialogOpen('calibration (discard dialog)');
    await click('Discard result');
    await sleep(500);
    await page.waitForSelector('text=Calibration board');
    await page.getByRole('button', { name: /^Delete the 1600 by 1200 calibration/ }).click();
    await dialogOpen('calibration (delete saved dialog)');
    await page.keyboard.press('Escape');

    // ---- recordings (idle, recording, dialog)
    await go(p, '#/recordings', 'text=Saved recordings', 900);
    await A('recordings');
    if (width >= 640) {
      // the table header lines up with the card title
      const xs = await page.evaluate(() => ({ th: document.querySelector('table.t th')?.getBoundingClientRect().left ?? 0, title: [...document.querySelectorAll('.card-head h2')].find((h) => h.textContent === 'Saved recordings')?.getBoundingClientRect().left ?? 0 }));
      expect(Math.abs(xs.th - xs.title) < 1.5, `recordings @${width}: table header at x=${xs.th} but the card title at x=${xs.title}`);
    }
    // the selected row: text stays on the card's text edge, the highlight reaches 8-12px past it
    const sel = await page.evaluate(() => {
      const title = [...document.querySelectorAll('.card-head h2')].find((h) => h.textContent === 'Saved recordings')!.getBoundingClientRect().left;
      const tr = document.querySelector('table.t tr[data-selected="true"]');
      if (tr) {
        const td = tr.querySelector('td')!;
        const sh = getComputedStyle(td).boxShadow;
        const m = /(-?\d+)px 0px 0px 0px/.exec(sh);
        const txt = td.querySelector('button')!.getBoundingClientRect().left;
        return { kind: 'table', text: txt, title, reach: m ? -Number(m[1]) : 0, bg: getComputedStyle(td).backgroundColor };
      }
      const item = document.querySelector('.rec-item[data-selected="true"]');
      if (!item) return null;
      const txt = item.querySelector('.link')!.getBoundingClientRect().left;
      return { kind: 'list', text: txt, title, reach: txt - item.getBoundingClientRect().left, bg: getComputedStyle(item).backgroundColor };
    });
    expect(sel && Math.abs(sel.text - sel.title) < 1.5, `recordings @${width}: selected row text at x=${sel?.text}, card title at x=${sel?.title}`);
    expect(sel && sel.reach >= 8 && sel.reach <= 12, `recordings @${width}: the selected row highlight reaches ${sel?.reach}px past its text, expected 8-12`);
    const dates = await page.evaluate(() => [...document.querySelectorAll('.player ~ div span, aside .small span')].filter((e) => /\d{4}/.test(e.textContent ?? '') && /[A-Za-z]{3}/.test(e.textContent ?? '')).map((e) => getComputedStyle(e).fontFamily));
    expect(dates.every((f) => !/mono/i.test(f)), `recordings @${width}: a date is set in the mono font`);
    await page.getByRole('button', { name: /^Delete / }).first().click();
    await dialogOpen('recordings (delete dialog)');
    await page.keyboard.press('Escape');
    await staleRound(p, 'recordings');
    await page.evaluate(() => fetch('/api/v1/recording/start', { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify({ label: 'qm42' }) }));
    await go(p, '#/recordings', 'text=Saved recordings', 1200);
    expect(await page.locator('.rec-pill').count() === 1, `recordings @${width}: no REC pill while recording`);
    await A('recordings (recording)');
    await go(p, '#/', '.cam-card', 1200);
    const banner = await page.locator('.rec-banner').textContent();
    expect(!/Started from the dashboard/.test(banner ?? ''), `overview @${width}: the recording banner still says "Started from the dashboard"`);
    await A('overview (recording)');
    // REC pill: a real 44px box that does not move the wordmark
    const pill = await page.evaluate(() => { const r = document.querySelector('.rec-pill')!.getBoundingClientRect(); return [Math.round(r.width), Math.round(r.height)]; });
    expect(pill[0]! >= 44 && pill[1]! >= 44, `REC pill @${width} is ${pill.join('x')}, needs a real >= 44x44 box`);
    await staleRound(p, 'overview (recording)');
    const brandRec = await page.evaluate(() => { const b = document.querySelector('.brand')!.getBoundingClientRect(); return [Math.round(b.left), Math.round(b.width), Math.round(document.querySelector('.side-status')!.getBoundingClientRect().top)]; });
    await page.evaluate(() => fetch('/api/v1/recording/stop', { method: 'POST' }));
    await sleep(1200);
    const brandIdle = await page.evaluate(() => { const b = document.querySelector('.brand')!.getBoundingClientRect(); return [Math.round(b.left), Math.round(b.width), Math.round(document.querySelector('.side-status')!.getBoundingClientRect().top)]; });
    expect(brandRec.join() === brandIdle.join(), `overview @${width}: the wordmark/status moved when recording stopped (${brandRec} -> ${brandIdle})`);

    // ---- settings
    await go(p, '#/settings', 'text=Robot connection');
    await A('settings');
    for (const t of ['Field', 'Device', 'Diagnostics']) {
      await page.getByRole('tab', { name: t, exact: true }).click();
      await sleep(200);
      await A(`settings (${t} tab)`);
    }
    await page.getByRole('tab', { name: 'Device', exact: true }).click();
    await page.getByRole('button', { name: 'Reboot device' }).click();
    await dialogOpen('settings (reboot dialog)');
    await page.keyboard.press('Escape');
    await page.getByRole('tab', { name: 'Robot', exact: true }).click();
    await page.getByLabel('Team number').fill('254');
    await page.locator('.dirty-bar').waitFor();
    await A('settings (dirty)');
    // leave guard
    if (width >= 900) await page.getByRole('link', { name: 'Overview' }).click();
    else {
      await click('Menu', true);
      await page.getByRole('dialog', { name: 'Menu' }).getByRole('link', { name: 'Overview' }).click();
    }
    await dialogOpen('settings (leave guard)');
    await click('Keep editing');
    await staleRound(p, 'settings (dirty)');
    await click('Discard');
    await A('settings (discarded)');

    // ---- bandwidth: field mode in force, previews limited, over the field limit, invalid input, a refused preview, search windows
    const dm = mock.daemon;
    const openPreviews = () => {
      dm.streams = [];
      for (const c of dm.cams.filter((x) => x.config.enabled)) dm.openStream(c.id, new URLSearchParams('fps=30&scale=2&quality=70'));
    };
    dm.fmsAttached = true;
    openPreviews();
    await go(p, '#/settings', 'text=Network bandwidth', 1200);
    await A('settings (field mode, previews limited)');
    expect(await page.getByTestId('field-mode-indicator').count() === 1, `settings @${width}: no field mode indicator in the sidebar / top bar`);
    const bw = await page.evaluate(() => {
      const t = document.querySelector('.side-status')!.getBoundingClientRect();
      const rows = [...document.querySelectorAll('.side-status .ss-row')].map((r) => r.getBoundingClientRect());
      const side = document.querySelector('.sidebar')!.getBoundingClientRect();
      return { statusH: t.height, sideH: side.height, rowsInside: rows.every((r) => r.top >= side.top - 0.5 && r.bottom <= side.bottom + 0.5) };
    });
    expect(bw.rowsInside, `settings @${width}: the field mode row sticks out of the top bar / sidebar`);
    await staleRound(p, 'settings (field mode)');
    await page.getByRole('button', { name: 'Advanced' }).click();
    await A('settings (network advanced)');
    await page.getByLabel('Field budget (Mbit/s)').fill('0.1');
    await page.getByLabel('Dashboard event rate (per second)').fill('99');
    await page.locator('.dirty-bar').waitFor();
    await A('settings (network invalid)');
    await click('Discard');
    dm.streams = [];
    dm.fmsAttached = null;
    openPreviews(); // home, unlimited, two full-quality previews: above the 7 Mbit/s field limit
    await go(p, '#/settings', 'text=Network bandwidth', 1200);
    await A('settings (network above the field limit)');
    await go(p, '#/', '.cam-card', 1200);
    await page.getByRole('button', { name: 'Show breakdown' }).click();
    await A('overview (bandwidth breakdown open)');
    dm.streams = [];
    dm.fmsAttached = true;
    await page.evaluate(() => localStorage.setItem('orion.searchWindows', '1'));
    await go(p, `#/cameras/${enc(CAM)}`, '.cam-edit-video', 2500);
    await A('cameras (field mode, search windows)');
    await page.getByLabel('Quality preset').selectOption('custom');
    await A('cameras (preset custom)');
    await click('Discard');
    await page.evaluate(() => localStorage.removeItem('orion.searchWindows'));
    dm.fmsAttached = null;
    dm.settings.network = { ...dm.settings.network!, fieldMode: 'on', competitionBudgetMbps: 0.5, sseFrameHz: 30 };
    await go(p, `#/cameras/${enc(CAM)}`, '.cam-edit-video', 800);
    await page.waitForSelector('text=Preview paused to protect the bandwidth budget', { timeout: 10_000 });
    await A('cameras (preview refused)');
    dm.settings.network = { fieldMode: 'auto', competitionBudgetMbps: 4, homeBudgetMbps: null, sseFrameHz: 10, ntConvenienceHz: null };
    dm.streams = [];

    // ---- phone menu sheet
    if (width < 900) {
      await go(p, '#/', '.cam-card');
      await click('Menu', true);
      await page.getByRole('dialog', { name: 'Menu' }).waitFor();
      await A('menu sheet');
      await page.keyboard.press('Escape');
    }
  } catch (e) {
    fail(`${theme} ${width}px: script error after "${lastStep}": ${(e as Error).message.split('\n')[0]}`);
  }
  if (errors.length) fail(`${theme} ${width}px page errors: ${[...new Set(errors)].join(' | ')}`);
  await ctx.close();
  await mock.close();
}

// ---------------------------------------------------------------------------------------------------------------- keyboard

const FOCUSABLE = 'a[href], button, input:not([type=hidden]), select, textarea, summary, [tabindex]:not([tabindex="-1"]), [contenteditable=true]';

/** Tabs through the whole page: every control is reached, in DOM order, with a visible focus ring, not covered by a sticky bar. */
async function checkTabOrder(page: Page, label: string) {
  await page.evaluate((sel) => {
    (document.activeElement as HTMLElement | null)?.blur();
    window.scrollTo(0, 0);
    document.querySelectorAll('[data-kb]').forEach((e) => e.removeAttribute('data-kb'));
    let i = 0;
    for (const el of document.querySelectorAll(sel)) {
      const cs = getComputedStyle(el);
      if (cs.visibility === 'hidden' || cs.display === 'none' || (el as HTMLInputElement).disabled || el.closest('.sr-only, [hidden]')) continue;
      if (el.getBoundingClientRect().width === 0 && !el.classList.contains('skip-link')) continue;
      // A native radio group is one Tab stop (the checked one); its other radios are reached with the arrow keys.
      const r = el as HTMLInputElement;
      if (r.type === 'radio' && !r.checked && r.name && document.querySelector(`input[type="radio"][name="${r.name}"]:checked`)) continue;
      // A tab list is one Tab stop too (the selected tab, roving tabindex); the other tabs are reached with the arrow keys.
      if (el.getAttribute('role') === 'tab' && el.getAttribute('aria-selected') !== 'true') continue;
      el.setAttribute('data-kb', String(i++));
    }
  }, FOCUSABLE);
  const total = await page.locator('[data-kb]').count();
  const seen = new Set<number>();
  let last = -1;
  const probs: string[] = [];
  for (let i = 0; i < total + 12; i++) {
    await page.keyboard.press('Tab');
    const f = await page.evaluate(() => {
      const el = document.activeElement as HTMLElement | null;
      if (!el || el === document.body) return null;
      const kb = el.getAttribute('data-kb');
      const cs = getComputedStyle(el);
      const r = el.getBoundingClientRect();
      const cx = Math.min(innerWidth - 1, Math.max(0, r.left + r.width / 2));
      const cy = Math.min(innerHeight - 1, Math.max(0, r.top + Math.min(r.height / 2, 20)));
      const top = document.elementFromPoint(cx, cy);
      const covered = !!top && top !== el && !el.contains(top) && !top.contains(el) && !(top.closest('label') && top.closest('label') === el.closest('label'));
      const ring = cs.outlineStyle !== 'none' && parseFloat(cs.outlineWidth) >= 2 ? true : cs.boxShadow !== 'none';
      const name = `${el.tagName.toLowerCase()}${el.className && typeof el.className === 'string' ? '.' + el.className.split(' ')[0] : ''} "${(el.getAttribute('aria-label') ?? el.textContent ?? '').trim().slice(0, 24)}"`;
      return { kb: kb == null ? null : Number(kb), ring, covered, inView: r.bottom > 0 && r.top < innerHeight, name, cover: covered ? `${top!.tagName.toLowerCase()}.${(top!.getAttribute('class') ?? '').split(' ')[0]}` : '' };
    });
    if (!f) break;
    if (f.kb == null) {
      probs.push(`focus reached an element outside the control list: ${f.name}`);
      continue;
    }
    if (f.kb <= last && !seen.has(f.kb)) probs.push(`tab order jumps backwards at ${f.name}`);
    if (seen.has(f.kb)) {
      if (seen.size < total) probs.push(`tab loop before the end at ${f.name}`);
      break; // wrapped around to the start: every control was visited
    }
    seen.add(f.kb);
    last = f.kb;
    if (!f.ring) probs.push(`no visible focus ring on ${f.name}`);
    if (!f.inView) probs.push(`focused element is off screen: ${f.name}`);
    if (f.covered) probs.push(`focused element is covered by ${f.cover}: ${f.name}`);
  }
  const missing = total - seen.size;
  if (missing > 0) {
    const names = await page.evaluate((s) => [...document.querySelectorAll('[data-kb]')].filter((e) => !s.includes(Number(e.getAttribute('data-kb')))).map((e) => `${e.tagName.toLowerCase()} "${(e.getAttribute('aria-label') ?? e.textContent ?? '').trim().slice(0, 20)}"`).slice(0, 5), [...seen]);
    probs.push(`${missing} control(s) not reachable by Tab: ${names.join(', ')}`);
  }
  if (probs.length) fail(`${label}: keyboard: ${[...new Set(probs)].slice(0, 6).join('; ')}`);
  else console.log(`  ${label}: ${total} controls reached by Tab, rings visible`);
}

/** Focus moves into the dialog, Tab/Shift+Tab stay inside, Esc closes, focus is back on the trigger. */
async function checkDialog(page: Page, label: string, open: () => Promise<void>, trigger: () => ReturnType<Page['locator']>, role: 'alertdialog' | 'dialog' = 'alertdialog') {
  const t = trigger();
  await t.focus();
  await page.evaluate(() => document.activeElement?.setAttribute('data-trigger', '1'));
  await open();
  const dlg = page.getByRole(role).first();
  await dlg.waitFor({ timeout: 3000 });
  const inside = () => page.evaluate((r) => { const d = document.querySelector(`[role="${r}"]`); return !!d && d.contains(document.activeElement); }, role);
  expect(await inside(), `${label}: focus did not move into the dialog`);
  for (let i = 0; i < 6; i++) {
    await page.keyboard.press('Tab');
    if (!(await inside())) {
      fail(`${label}: Tab left the dialog (focus not trapped)`);
      break;
    }
  }
  for (let i = 0; i < 3; i++) {
    await page.keyboard.press('Shift+Tab');
    if (!(await inside())) {
      fail(`${label}: Shift+Tab left the dialog`);
      break;
    }
  }
  const ring = await page.evaluate(() => { const cs = getComputedStyle(document.activeElement!); return cs.outlineStyle !== 'none' && parseFloat(cs.outlineWidth) >= 2; });
  expect(ring, `${label}: focused control in the dialog has no visible focus ring`);
  await page.keyboard.press('Escape');
  await page.waitForSelector(`[role="${role}"]`, { state: 'detached', timeout: 2000 }).catch(() => fail(`${label}: Esc did not close the dialog`));
  const back = await page.evaluate(() => document.activeElement?.getAttribute('data-trigger') === '1');
  expect(back, `${label}: focus did not return to the control that opened the dialog`);
  await page.evaluate(() => document.querySelector('[data-trigger]')?.removeAttribute('data-trigger'));
}

const nonGet = (m: Mock) => m.daemon.calls.filter((c) => c.method !== 'GET').length;

async function behaviourRun(browser: Browser, theme: 'light' | 'dark', width: number) {
  console.log(`[${theme}] ${width}px keyboard, dialogs, guards`);
  const mock = await startMockServer({ port: 0, staticDir: DIST, root: true });
  const base = `http://127.0.0.1:${mock.port}`;
  const ctx = await browser.newContext({ viewport: { width, height: width < 768 ? 800 : 900 }, colorScheme: theme, hasTouch: width < 768 });
  await ctx.addInitScript('window.__name = (f) => f;');
  await ctx.addInitScript((t) => localStorage.setItem('orion.theme', t), theme);
  const page = await ctx.newPage();
  const p: Pg = { page, ctx, mock, base, width, label: '' };
  const phone = width < 900;
  const at = `${theme} ${width}px`;
  try {
    // ---- first load: focus stays on <body>; the first Tab is the skip link, the next one the sidebar
    await go(p, '#/', '.cam-card', 900);
    const first = await page.evaluate(() => document.activeElement === document.body);
    expect(first, `${at}: after the first load focus is not on <body> (it is on ${await page.evaluate(() => document.activeElement?.tagName)})`);
    await page.keyboard.press('Tab');
    expect(await page.evaluate(() => document.activeElement?.classList.contains('skip-link')), `${at}: the first Tab does not reach the skip link`);
    await page.keyboard.press('Tab');
    expect(await page.evaluate(() => !!document.activeElement?.closest('aside')), `${at}: the second Tab does not reach the sidebar`);
    // ---- tab order, every page
    for (const [name, hash, ready] of [
      ['overview', '#/', '.cam-card'],
      ['cameras', `#/cameras/${enc(CAM)}`, '.cam-edit-video'],
      ['calibration', `#/calibration/${enc(CAM)}`, 'text=Calibration board'],
      ['recordings', '#/recordings', 'text=Saved recordings'],
      ['settings', '#/settings', 'text=Robot connection'],
    ] as const) {
      await go(p, hash, ready, 900);
      await checkTabOrder(page, `${at} ${name}`);
    }

    // ---- phone menu sheet
    if (phone) {
      await go(p, '#/', '.cam-card');
      await checkDialog(page, `${at} menu sheet`, () => page.getByRole('button', { name: 'Menu', exact: true }).click(), () => page.getByRole('button', { name: 'Menu', exact: true }), 'dialog');
    }

    // ---- dialogs: focus trap, Esc, focus return. Cancel changes nothing, confirm calls the daemon.
    const destructive = async (label: string, hash: string, ready: string, trigger: () => ReturnType<Page['locator']>, confirm: string, open: () => Promise<void> = () => trigger().click()) => {
      await go(p, hash, ready, 700);
      await checkDialog(page, `${at} ${label} dialog`, open, trigger);
      const n0 = nonGet(mock);
      await open();
      await page.getByRole('alertdialog').getByRole('button', { name: /^Cancel$|Keep|Cancel/ }).first().click();
      await sleep(300);
      expect(nonGet(mock) === n0, `${at} ${label}: cancelling the confirmation still called the daemon`);
      expect(await page.getByRole('alertdialog').count() === 0, `${at} ${label}: dialog still open after Cancel`);
      await open();
      await page.getByRole('alertdialog').getByRole('button', { name: confirm, exact: true }).click();
      await sleep(600);
      expect(nonGet(mock) > n0, `${at} ${label}: confirming did not call the daemon`);
      mock.daemon.downUntil = 0; // restart/reboot take the mock daemon down for a few seconds; the next page needs it
    };
    await destructive('delete recording', '#/recordings', 'text=Saved recordings', () => page.getByRole('button', { name: /^Delete / }).first(), 'Delete recording');
    await destructive('restart software', '#/settings?tab=device', 'text=Restart vision software', () => page.getByRole('button', { name: 'Restart software', exact: true }).first(), 'Restart software');
    await destructive('reboot device', '#/settings?tab=device', 'text=Restart vision software', () => page.getByRole('button', { name: 'Reboot device', exact: true }).first(), 'Reboot device');
    await destructive('delete calibration', `#/calibration/${enc(CAM)}`, 'text=Calibration board', () => page.getByRole('button', { name: /^Delete the 1280 by 800 calibration/ }), 'Delete calibration');
    // the Import dialog (opened from a file picker) hands focus back to the Import button
    await go(p, '#/settings?tab=device', 'text=Restart vision software', 700);
    {
      const importBtn = page.getByRole('button', { name: 'Import', exact: true });
      await importBtn.focus();
      const chooser = page.waitForEvent('filechooser');
      await importBtn.click();
      await (await chooser).setFiles({ name: 'cfg.zip', mimeType: 'application/zip', buffer: Buffer.from('PK') });
      await page.getByRole('alertdialog', { name: 'Import settings?' }).waitFor({ timeout: 3000 });
      await page.keyboard.press('Escape');
      await sleep(200);
      expect(await page.evaluate(() => document.activeElement?.textContent?.trim() === 'Import'), `${at} import settings: focus did not return to the Import button (${await page.evaluate(() => document.activeElement?.tagName + '.' + document.activeElement?.className)})`);
    }
    // cancel a running calibration session
    await go(p, `#/calibration/${enc(CAM)}`, 'text=Calibration board');
    await page.getByRole('button', { name: 'Start calibration' }).click();
    await page.waitForSelector('.calib-video');
    await sleep(500);
    await checkDialog(page, `${at} cancel calibration dialog`, () => page.getByRole('button', { name: 'Cancel', exact: true }).first().click(), () => page.getByRole('button', { name: 'Cancel', exact: true }).first());
    const n1 = nonGet(mock);
    await page.getByRole('button', { name: 'Cancel', exact: true }).first().click();
    expect(await page.getByRole('alertdialog').getByRole('button', { name: 'Keep capturing' }).evaluate((b) => b === document.activeElement), `${at} cancel calibration: "Keep capturing" is not the default focus`);
    expect(await page.getByRole('alertdialog').getByRole('button', { name: /^Cancel/ }).count() === 0, `${at} cancel calibration: a button still starts with "Cancel" (ambiguous next to the Cancel page button)`);
    await page.getByRole('button', { name: 'Discard views' }).click();
    await sleep(500);
    expect(nonGet(mock) > n1, `${at} cancel calibration: confirming did not call the daemon`);
    // forget camera last (it changes the camera list)
    // the dialog hands focus back to the menu button (the menu item is gone by then)
    await destructive('forget camera', `#/cameras/${enc(CAM)}`, '.cam-edit-video', () => page.getByRole('button', { name: 'More camera actions' }), 'Forget camera', async () => {
      await page.getByRole('button', { name: 'More camera actions' }).click();
      await page.getByRole('menuitem', { name: 'Forget this camera' }).click();
    });

    // ---- leave guard on Cameras, Settings and Recordings
    const nav = async (name: string) => {
      if (!phone) await page.getByRole('link', { name, exact: true }).click();
      else {
        await page.getByRole('button', { name: 'Menu', exact: true }).click();
        await page.getByRole('dialog', { name: 'Menu' }).getByRole('link', { name, exact: true }).click();
      }
    };
    for (const [name, hash, ready, makeDirty, input, dest] of [
      ['cameras', `#/cameras/${enc('usb-0:1.3')}?tab=pose`, '.cam-edit-video', async () => page.getByLabel('Max tag distance (m)').fill('9.5'), () => page.getByLabel('Max tag distance (m)'), 'Overview'],
      ['settings', '#/settings', 'text=Robot connection', async () => page.getByLabel('Team number').fill('254'), () => page.getByLabel('Team number'), 'Overview'],
      ['recordings', '#/recordings', 'text=Saved recordings', async () => page.getByLabel('Storage limit (GB)').fill('25'), () => page.getByLabel('Storage limit (GB)'), 'Overview'],
    ] as const) {
      await go(p, hash, ready, 700);
      await makeDirty();
      await page.locator('.dirty-bar').waitFor();
      const prevented = await page.evaluate(() => { const e = new Event('beforeunload', { cancelable: true }); window.dispatchEvent(e); return e.defaultPrevented; });
      expect(prevented, `${at} ${name}: closing the tab with unsaved changes is not intercepted (beforeunload)`);
      const before = await page.evaluate(() => location.hash);
      await nav(dest);
      await page.getByRole('alertdialog', { name: 'Leave without saving?' }).waitFor({ timeout: 3000 }).catch(() => fail(`${at} ${name}: no leave guard dialog`));
      expect(await page.evaluate(() => location.hash) === before, `${at} ${name}: navigated away before the guard was answered`);
      const inDlg = await page.evaluate(() => !!document.querySelector('[role=alertdialog]')?.contains(document.activeElement));
      expect(inDlg, `${at} ${name}: focus is not in the leave dialog`);
      await page.keyboard.press('Escape');
      expect(await page.getByRole('alertdialog').count() === 0 && (await page.evaluate(() => location.hash)) === before, `${at} ${name}: Esc should keep editing`);
      expect(await input().inputValue() !== '', `${at} ${name}: edits were lost by dismissing the guard`);
      await nav(dest);
      await page.getByRole('alertdialog', { name: 'Leave without saving?' }).getByRole('button', { name: 'Keep editing' }).click();
      expect(await page.evaluate(() => location.hash) === before, `${at} ${name}: "Keep editing" navigated`);
      await nav(dest);
      await page.getByRole('alertdialog', { name: 'Leave without saving?' }).getByRole('button', { name: 'Discard and leave' }).click();
      await page.waitForFunction((b) => location.hash !== b, before, { timeout: 3000 }).catch(() => fail(`${at} ${name}: "Discard and leave" did not navigate`));
    }
  } catch (e) {
    fail(`${at}: script error after "${lastStep}": ${(e as Error).message.split('\n')[0]}`);
  }
  await ctx.close();
  await mock.close();
}

// ---------------------------------------------------------------------------------------------------------------- motion + disabled

async function motionAndDisabled(browser: Browser, theme: 'light' | 'dark') {
  console.log(`[${theme}] reduced motion, disabled buttons`);
  const mock = await startMockServer({ port: 0, staticDir: DIST, root: true });
  const base = `http://127.0.0.1:${mock.port}`;
  const names = async (reduced: boolean) => {
    const ctx = await browser.newContext({ viewport: { width: 1360, height: 900 }, colorScheme: theme, reducedMotion: reduced ? 'reduce' : 'no-preference' });
    await ctx.addInitScript('window.__name = (f) => f;');
    const page = await ctx.newPage();
    await page.goto(`${base}/#/`);
    await page.waitForSelector('.cam-card');
    await page.evaluate(() => fetch('/api/v1/recording/start', { method: 'POST', headers: { 'Content-Type': 'application/json' }, body: JSON.stringify({}) }));
    await page.waitForSelector('.rec-pill');
    await sleep(500);
    const r = await page.evaluate(() => ({ anims: document.getAnimations().map((a) => (a as CSSAnimation).animationName ?? a.constructor.name), reduce: matchMedia('(prefers-reduced-motion: reduce)').matches }));
    await ctx.close();
    return r;
  };
  const on = await names(false);
  const off = await names(true);
  expect(on.anims.includes('blink'), `${theme}: the REC dot should blink without a motion preference (test sanity)`);
  expect(off.reduce && !off.anims.some((a) => ['blink', 'pulse'].includes(a)), `${theme}: prefers-reduced-motion still runs animations: ${off.anims.join(',')}`);

  // disabled primary button: dimmed, not-allowed, and no hover change
  const ctx = await browser.newContext({ viewport: { width: 1360, height: 900 }, colorScheme: theme });
  await ctx.addInitScript('window.__name = (f) => f;');
  const page = await ctx.newPage();
  await page.goto(`${base}/#/calibration/${enc(CAM)}`);
  await page.getByRole('button', { name: 'Start calibration' }).click();
  await page.waitForSelector('.calib-video');
  const solve = page.getByRole('button', { name: /^Solve with/ });
  const style = () => solve.evaluate((el) => { const cs = getComputedStyle(el); return { disabled: (el as HTMLButtonElement).disabled, opacity: Number(cs.opacity), cursor: cs.cursor, bg: cs.backgroundColor }; });
  const a = await style();
  await solve.hover({ force: true });
  const b = await style();
  expect(a.disabled && Math.abs(a.opacity - 0.45) < 0.02 && a.cursor === 'not-allowed', `${theme}: disabled primary button is not styled as disabled (${JSON.stringify(a)})`);
  expect(a.bg === b.bg && a.opacity === b.opacity, `${theme}: disabled primary button changes on hover`);
  await page.evaluate(() => fetch('/api/v1/recording/stop', { method: 'POST' }));
  await page.goto(`${base}/#/cameras/${enc(CAM)}`);
  await page.waitForSelector('.cam-edit-video');
  await checkPlaceholders(page, `${theme} cameras`);
  await page.goto(`${base}/#/settings`);
  await page.waitForSelector('text=Robot connection');
  await checkPlaceholders(page, theme);
  await page.goto(`${base}/#/recordings`);
  await page.waitForSelector('text=Saved recordings');
  await page.getByLabel('Label (optional)').waitFor({ timeout: 5000 }).catch(() => undefined);
  await checkPlaceholders(page, `${theme} recordings`);
  await ctx.close();
  await mock.close();
}

// ---------------------------------------------------------------------------------------------------------------- main

async function main() {
  const browser = await chromium.launch({ executablePath: chromePath(), args: ['--no-sandbox'] });
  try {
    // Optional filters while developing: CHECK_THEME=light CHECK_WIDTHS=320,390 CHECK_ONLY=layout|behaviour|motion
    const only = process.env.CHECK_ONLY;
    const themes = (process.env.CHECK_THEME ? [process.env.CHECK_THEME] : ['light', 'dark']) as ('light' | 'dark')[];
    const widths = process.env.CHECK_WIDTHS ? process.env.CHECK_WIDTHS.split(',').map(Number) : WIDTHS;
    for (const theme of themes) {
      console.log(`[${theme}] contrast tokens`);
      const mock = await startMockServer({ port: 0, staticDir: DIST, root: true });
      const tctx = await browser.newContext({ colorScheme: theme });
      await tctx.addInitScript('window.__name = (f) => f;');
      await tctx.addInitScript((t) => localStorage.setItem('orion.theme', t), theme);
      const tp = await tctx.newPage();
      await tp.goto(`http://127.0.0.1:${mock.port}/#/`);
      await tp.waitForSelector('.cam-card');
      await checkTokens(tp, theme);
      await tctx.close();
      await mock.close();

      if (!only || only === 'layout') for (const width of widths) await layoutRun(browser, theme, width);
      if (!only || only === 'behaviour') for (const width of [1360, 390]) await behaviourRun(browser, theme, width);
      if (!only || only === 'motion') await motionAndDisabled(browser, theme);
    }
  } finally {
    await browser.close();
  }
  if (failures.length) {
    console.log(`\n${failures.length} check(s) failed`);
    process.exit(1);
  }
  console.log('\nall layout, accessibility and behaviour checks passed');
}

await main();
