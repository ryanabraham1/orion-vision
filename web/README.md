# Hyperion Vision dashboard

The web UI served by `hyperiond` on port 5800. Vite + React 19 + TypeScript, no router or UI library,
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
`hyperiond`. The build uses relative asset paths (`base: './'`), hash routing (`#/`, `#/cameras/<id>`,
`#/calibration/<id>`, `#/recordings`, `#/settings`) and has no network dependencies, so it works when
served from any path and on a robot network with no internet. Output is about 470 KB in 13 files
(main JS 281 kB / 88 kB gzip; Calibration, Recordings and Settings are lazy chunks).

## Develop

| Command | What it does |
| --- | --- |
| `npm run dev:mock` | Fake daemon on :5801 + Vite dev server on :5173 (proxying `/api`). No hardware needed. |
| `npm run dev` | Vite only; proxies `/api` to `http://127.0.0.1:5800` or `$HYPERION_API`. |
| `npm run mock` | Just the fake daemon (`--static dist` to also serve the build, `--empty` for no cameras). |
| `npm test` | Vitest + Testing Library against the in-process mock daemon. |
| `npm run lint` | ESLint (typescript-eslint, react-hooks, jsx-a11y). |
| `npm run typecheck` | `tsc --noEmit`. |
| `npm run screenshots` | Build first. Headless Chrome shoots every page, light and dark, into `screenshots/`. |

The mock (`mock/daemon.ts`) implements the whole API in memory, including calibration sessions,
recordings, settings, SSE and a synthetic MJPEG stream whose tags line up with the `frame` events.
`GET /mock/offline?ms=6000` simulates the daemon going away (used to test the disconnected banner).
The same mock core backs the unit tests (`src/test/harness.tsx`).

### Against a real daemon

`hyperiond` has no flag for a dashboard directory, so to try a fresh build without re-embedding it, run
the daemon with synthetic cameras and put a proxy in front of it:

```sh
./build/daemon-host/daemon/hyperiond --data-dir /tmp/hy --http-port 5871 --bind 127.0.0.1
# add cameras: PUT /api/v1/cameras/<id>/config {"enabled":true,"source":"synthetic:field",...}
HYPERION_API=http://127.0.0.1:5871 npm run dev          # live reload against it
HYPERION_URL=http://127.0.0.1:5872 npx tsx scripts/real-smoke.ts   # UI smoke test through Chromium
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
  jittered), a stale-stream watchdog (no event for 6 s), and `online` events. While down, a banner shows
  "Disconnected from coprocessor" with a countdown and "Retry now", and each retry also probes `/status`.
- **Previews** only open an MJPEG connection while the element is on screen, the tab is visible and the
  camera is streaming; otherwise the `<img>` is pointed at a 1x1 gif so the browser cancels the request.
  Tag and calibration overlays are drawn by the dashboard on canvases (`overlay=0` on the stream).
- **Theme**: follows `prefers-color-scheme`; the System/Light/Dark control in the sidebar is stored in
  `localStorage` (`hyperion.theme`) and applied before first paint.
- **Camera ids** contain `:` and `.` (e.g. `usb-0:1.2:1.0`) and are URL-encoded in every path.
