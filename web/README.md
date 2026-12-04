# Orion Vision dashboard

The web UI served by `oriond` on port 5800. Vite + React 19 + TypeScript, no router or UI library,
fonts (Inter, Geist Mono) bundled locally. It talks to the daemon's HTTP API v1 (`docs/API.md`):
JSON endpoints, one SSE stream (`/api/v1/events`) and MJPEG previews.

## Build

Node 22+ is required. If `node` is not on your PATH:

```sh
export PATH="$HOME/.local/opt/node/bin:$PATH"   # or install Node 22 anywhere
```

```sh
cd web
npm ci            # installs from package-lock.json
npm run build     # tsc --noEmit && vite build  ->  web/dist/
```

`web/dist/` is what the daemon embeds: `daemon/CMakeLists.txt` globs `web/dist/*` **at CMake configure
time**, so re-run `cmake` (or touch the build dir) after rebuilding the dashboard, then rebuild
`oriond`. The build uses relative asset paths (`base: './'`), hash routing (`#/`, `#/cameras/<id>`,
`#/calibration/<id>`, `#/recordings`, `#/settings`) and has no network dependencies, so it works when
served from any path and on a robot network with no internet. Output is about 490 KB in 13 files
(main JS 304 kB / 95 kB gzip; Calibration, Recordings and Settings are lazy chunks).

## Develop

| Command | What it does |
| --- | --- |
| `npm run dev:mock` | Fake daemon on :5801 + Vite dev server on :5173 (proxying `/api`). No hardware needed. |
| `npm run dev` | Vite only; proxies `/api` to `http://127.0.0.1:5800` or `$ORION_API`. |
| `npm run mock` | Just the fake daemon (`--static dist` to also serve the build, `--empty` for no cameras). |
| `npm test` | Vitest + Testing Library against the in-process mock daemon. |
| `npm run lint` | ESLint (typescript-eslint, react-hooks, jsx-a11y). |
| `npm run typecheck` | `tsc --noEmit`. |
| `npm run screenshots` | Build first. Headless Chrome shoots every page and state, light and dark (desktop 1360, tablet 820, phone 390 and 320; dirty bars, dialogs, leave guard, disabled button, recording, calibration capture/result, disconnected on every page), into `screenshots/` (emptied first). |
| `npm run check:layout` | Build first (about 10 min). Chromium at 320/390/768/1024/1360 px, light and dark, every page and state: no sideways scroll; at 320/390 px every interactive element (a, button, input, select, textarea, label-wrapped checkboxes, REC pill) has a real >= 44 px box; unsaved bar stuck to the viewport bottom; phone banner never touches the heading or primary action; stale text >= 4.5:1; highlighted rows padded off their text; overview rows one height; no letterboxed previews; first-load focus and dialog focus return; disconnected state (floating banner, stale labels, dimmed cards, no green, frozen previews, disabled actions, nothing shifts); contrast of text tokens and placeholders; Tab order and visible focus on every page; focus trap / Esc / focus return for every dialog and the phone menu; every destructive confirmation; the leave guard on Cameras, Settings and Recordings; `prefers-reduced-motion`; disabled-button style. Exits 1 on any failure. `CHECK_THEME=light CHECK_WIDTHS=320,390 CHECK_ONLY=layout|behaviour|motion` narrows a run. |

The mock (`mock/daemon.ts`) implements the whole API in memory, including calibration sessions,
recordings, settings, SSE and a synthetic MJPEG stream whose tags line up with the `frame` events.
`GET /mock/offline?ms=6000` simulates the daemon going away (used to test the disconnected banner).
Temporal tag tracking in the mock: a 20 s cycle (full scan after a start, tracked frames, one fallback full scan),
the `tracking.enabled` switch is honoured (off = full scans only), out-of-range `tracking.*` values get a 400 naming
the field. `daemon.trackingPin = 'tracked' | 'full' | 'fallback_full'` holds one mode (tests, screenshots) and
`daemon.trackingSupported = false` imitates an older daemon that sends no tracking fields.
Bandwidth in the mock: a bytes-per-pixel model with a governor (fps down to 10, then smaller picture, then fps 2, then quality
40), 503 `bandwidth` once every stream at its floor no longer fits, 400s naming `network.<field>`. `daemon.fmsAttached`
(`true | false | null`, also `GET /mock/fms?attached=1|0|null` and `POST /debug/fault` with `network.fmsAttached`) plays the robot's
field-connection report, `daemon.networkSupported = false` imitates an older daemon, `daemon.streams` lists open previews.
Moving search windows and a rotating scan band ride on the `frame` events.
The same mock core backs the unit tests (`src/test/harness.tsx`).

### Against a real daemon

`oriond` has no flag for a dashboard directory, so to try a fresh build without re-embedding it, run
the daemon with synthetic cameras and put a proxy in front of it:

```sh
./build/daemon-host/daemon/oriond --data-dir /tmp/hy --http-port 5871 --bind 127.0.0.1
# add cameras: PUT /api/v1/cameras/<id>/config {"enabled":true,"source":"synthetic:field",...}
ORION_API=http://127.0.0.1:5871 npm run dev          # live reload against it
ORION_URL=http://127.0.0.1:5872 npx tsx scripts/real-smoke.ts   # UI smoke test through Chromium
```

(`real-smoke.ts` needs the dashboard and `/api` on one origin, e.g. a small static+proxy server.)

## Layout

```
index.html           pre-paint theme script, favicon
src/main.tsx App.tsx Layout.tsx   entry, routes, sidebar + connection banner
src/styles.css       design tokens (light/dark CSS custom properties) + all component CSS
src/api/             types.ts (mirrors API.md), client.ts (typed fetch + URL builders), events.ts (SSE with backoff)
src/state/           live.ts (SSE-fed store), context.tsx, data.ts (useCameras/useSettings), recording.ts
src/lib/             hooks, formatting, routing, theme, config diffing, calibration state machine
src/ui/              primitives, form inputs, modal, toasts, MJPEG Preview + canvas overlays, field map
src/pages/           Overview, Cameras, Calibration, Recordings, Settings
mock/                fake daemon (daemon.ts), HTTP/SSE/MJPEG wrapper (server.ts), scene generator
scripts/             screenshots.ts, real-smoke.ts
design/              the approved mockups (reference only; not part of the build)
```

## Behaviour notes

- **Live data**: one `EventSource`. If it drops, it reconnects with exponential backoff (1 s to 10 s,
  jittered), a stale-stream watchdog (no event for 3 s; the daemon sends `status` at 4 Hz), and `online`/`offline` events (the banner shows at once when the browser reports the network gone). While down, a banner shows
  "Disconnected from coprocessor" with a countdown and "Retry now", and each retry also probes `/status`.
- **Previews** only open an MJPEG connection while the element is on screen, the tab is visible and the
  camera is streaming; otherwise the `<img>` is pointed at a 1x1 gif so the browser cancels the request.
  Tag and calibration overlays are drawn by the dashboard on canvases (`overlay=0` on the stream).
- **Tag tracking** (`lib/tracking.ts`, `ui/TrackingReadout.tsx`): Camera setup has a per-camera "Tag tracking" switch in the
  Detection card (saved with the rest through the unsaved-changes bar; the daemon's 400 text shows in that bar), the ten tuning
  values in Advanced detection (greyed while off), a live "Tracking" card (mode, frames tracked, pixels processed, tags
  followed, last full-scan reason, detect p50/p99 tracked vs full) and Overview cards carry one line ("Tracking 3 tags · 12% of
  frame" / "Full scan" / "Tracking off"). Every mode, fallback and reset string has a plain-words label; unknown strings are
  shown raw. A daemon that sends no `tracking` object gets none of this (a one-line note instead of the switch).
  **Search windows**: with "Show search windows" on (default off, remembered per browser in `localStorage` `orion.searchWindows`)
  the Camera setup preview outlines `trackingRois` (solid) and `trackingBand` (dashed, with a short fading trail because the
  daemon moves the band every tracked frame) in a neutral colour, with a legend. Nothing is drawn while tracking is off or the
  fields are absent (`drawSearch` in `ui/Preview.tsx`).
- **Bandwidth** (`lib/network.ts`, `ui/BandwidthUsage.tsx`, Settings "Network bandwidth" card): field mode Auto/On/Off, competition
  budget (default 4 Mbit/s; the field limit is 7), optional home budget, Advanced dashboard event rate and NetworkTables rate, range
  checks in the form and the daemon's 400 shown under the field it names. A live meter (budget in force and why, "Limiting previews
  to stay under X Mbit/s", per-kind breakdown; a compact version in Overview's System card) warns at 85 % of the budget or above
  7 Mbit/s in any mode. The sidebar/top bar shows "Field mode · X Mbit/s" while the competition budget is in force. Camera setup's
  "Preview stream" card has a Low/Medium/High/Full/Custom preset (a named preset is sent alone in the PUT) and shows what was
  asked for versus what the governor delivers; the preview caption says "Showing 480x360 at 8 fps, reduced to fit the budget".
  A 503 `bandwidth` or `busy` answer shows a message with "Try again" (and a slow automatic retry). Overview thumbnails ask for
  the Medium preset, one connection per visible camera, and every connection gets a unique address (a re-mounted preview would
  otherwise reuse a cancelled stream's image). A daemon with no `network` object gets none of this.
- **Unsaved changes**: Cameras, Settings and the recording settings share one bar (`ui/DirtyBar.tsx`) that is sticky at
  the bottom of the viewport. While anything is unsaved, closing the tab asks first (`beforeunload`) and in-app
  navigation (sidebar, camera tiles, links, back/forward) shows "Leave without saving?" (`lib/guard.ts`).
- **Disconnected**: while the stream is down, every page switches to a stale state: a floating banner (zero-height slot, so
  nothing moves), live cards with a neutral "Stale · last update Ns ago" instead of status chips (no green),
  text turned neutral grey (still >= 4.5:1; only bars, swatches and map shapes fade), previews frozen on the last frame under "No connection", the sidebar/top bar reading "Disconnected", and every action that
  needs the daemon disabled (`Button needsDaemon`, `LinkButton`, `DirtyBar`). See `useOffline`/`useStale` in `state/context.tsx`.
- **Disconnected banner**: on desktop it floats over the top edge; on phones it is one compact line ("Disconnected. Retrying in 4 s. Retry") docked at the bottom of the viewport, above the unsaved-changes bar, so it never covers the page title or the primary action. Neither shifts the layout.
- **Focus**: stays on `<body>` on first load (the first Tab reaches the skip link); it moves to `<main>` only when the route changes. Dialogs return focus to their opener (the last pressed control if the opener was a file picker).
- **Phones (< 900 px)**: the sidebar is a sticky top bar (logo, robot/clock status, REC pill, menu button); the menu is an
  overlay sheet with a scrim (focus trapped, Esc closes). Recordings render as stacked rows below 640 px.
- **Recording**: a "REC m:ss" pill in the sidebar/top bar on every page, and a red-bordered banner on Overview and Recordings.
- **Theme**: follows `prefers-color-scheme`; the System/Light/Dark control in the sidebar is stored in
  `localStorage` (`orion.theme`) and applied before first paint.
- **Camera ids** contain `:` and `.` (e.g. `usb-0:1.2:1.0`) and are URL-encoded in every path.
