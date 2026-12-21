// Fake oriond: the complete HTTP API on a local port, with SSE, a synthetic MJPEG stream and
// (optionally) the built dashboard from dist/. `npm run mock` / `npm run dev:mock`.
//
//   tsx mock/server.ts [--port 5801] [--static dist] [--root] [--empty]
import { createServer, type IncomingMessage, type Server, type ServerResponse } from 'node:http';
import { existsSync, readFileSync, statSync } from 'node:fs';
import { extname, join, normalize, resolve } from 'node:path';
import { fileURLToPath } from 'node:url';
import { MockDaemon, type MockOptions, type MockResponse } from './daemon';
import { LOOP_FRAMES, boardJpeg, previewJpeg } from './scene';

const MIME: Record<string, string> = {
  '.html': 'text/html; charset=utf-8',
  '.js': 'text/javascript; charset=utf-8',
  '.css': 'text/css; charset=utf-8',
  '.svg': 'image/svg+xml',
  '.woff2': 'font/woff2',
  '.woff': 'font/woff',
  '.json': 'application/json',
  '.png': 'image/png',
};

export type MockServer = { server: Server; daemon: MockDaemon; port: number; close: () => Promise<void> };

function readBody(req: IncomingMessage): Promise<Buffer> {
  return new Promise((res, rej) => {
    const chunks: Buffer[] = [];
    req.on('data', (c: Buffer) => chunks.push(c));
    req.on('end', () => res(Buffer.concat(chunks)));
    req.on('error', rej);
  });
}

function send(res: ServerResponse, r: MockResponse) {
  if (r.raw) {
    const headers: Record<string, string> = { 'Content-Type': r.raw.type, 'Cache-Control': 'no-store' };
    if (r.raw.filename) headers['Content-Disposition'] = `attachment; filename="${r.raw.filename}"`;
    res.writeHead(r.status, headers);
    res.end(typeof r.raw.data === 'string' ? r.raw.data : Buffer.from(r.raw.data));
  } else if (r.json !== undefined) {
    res.writeHead(r.status, { 'Content-Type': 'application/json; charset=utf-8', 'Cache-Control': 'no-store' });
    res.end(JSON.stringify(r.json));
  } else {
    res.writeHead(r.status);
    res.end();
  }
}

export async function startMockServer(opts: MockOptions & { port?: number; staticDir?: string; host?: string } = {}): Promise<MockServer> {
  const daemon = new MockDaemon(opts);
  const t0 = Date.now();
  const clock = () => Date.now() - t0;
  const sse = new Set<ServerResponse>();
  const streams = new Set<ServerResponse>();

  const ticker = setInterval(() => {
    const events = daemon.tick(clock());
    if (daemon.down) {
      for (const r of sse) r.end();
      sse.clear();
      for (const r of streams) r.end();
      streams.clear();
      return;
    }
    if (events.length === 0) return;
    const text = events.map((e) => `event: ${e.event}\ndata: ${JSON.stringify(e.data)}\n\n`).join('');
    for (const r of sse) r.write(text);
  }, 33);
  const ping = setInterval(() => {
    for (const r of sse) r.write(': ping\n\n');
  }, 10_000);

  const root = opts.staticDir ? resolve(opts.staticDir) : null;

  const server = createServer(async (req, res) => {
    const url = new URL(req.url ?? '/', 'http://x');
    const path = url.pathname;
    try {
      if (path.startsWith('/mock/')) {
        // Test/demo hooks: /mock/offline?ms=6000 simulates the daemon going away.
        if (path === '/mock/offline') {
          daemon.downUntil = clock() + Number(url.searchParams.get('ms') ?? 5000);
          return send(res, { status: 200, json: { downUntil: daemon.downUntil } });
        }
        // /mock/fms?attached=1|0|null: what the robot published on /orion/robot/fms_attached (demos; tests use daemon.fmsAttached).
        if (path === '/mock/fms') {
          const v = url.searchParams.get('attached');
          daemon.fmsAttached = v === '1' || v === 'true' ? true : v === '0' || v === 'false' ? false : null;
          return send(res, { status: 200, json: { fmsAttached: daemon.fmsAttached } });
        }
        // /mock/npu?mode=ok|unavailable|error[&mock=1|0][&supported=1|0]: the object-detection scenario (tests use daemon.npuMode / npuMock / objectsSupported).
        if (path === '/mock/npu') {
          const mode = url.searchParams.get('mode');
          if (mode === 'ok' || mode === 'unavailable' || mode === 'error') daemon.npuMode = mode;
          const flag = (k: string) => (url.searchParams.get(k) === null ? undefined : url.searchParams.get(k) === '1' || url.searchParams.get(k) === 'true');
          daemon.npuMock = flag('mock') ?? daemon.npuMock;
          daemon.objectsSupported = flag('supported') ?? daemon.objectsSupported;
          return send(res, { status: 200, json: { mode: daemon.npuMode, mock: daemon.npuMock, supported: daemon.objectsSupported } });
        }
        return send(res, { status: 404, json: {} });
      }
      if (path.startsWith('/api/')) {
        daemon.now = clock();
        if (daemon.down) {
          if (path === '/api/v1/events' || path.endsWith('stream.mjpg')) {
            res.writeHead(503, { 'Content-Type': 'application/json' });
            return void res.end(JSON.stringify({ error: { code: 'down', message: 'the daemon is restarting' } }));
          }
        }
        if (req.method === 'GET' && path === '/api/v1/events') {
          res.writeHead(200, { 'Content-Type': 'text/event-stream', 'Cache-Control': 'no-cache', Connection: 'keep-alive' });
          res.write(`retry: 1000\n\nevent: status\ndata: ${JSON.stringify(daemon.statusJson())}\n\n`);
          sse.add(res);
          req.on('close', () => sse.delete(res));
          return;
        }
        const cam = /^\/api\/v1\/cameras\/([^/]+)\/(stream\.mjpg|snapshot\.jpg)$/.exec(path);
        if (cam && req.method === 'GET') {
          const id = decodeURIComponent(cam[1]!);
          const c = daemon.cams.find((x) => x.id === id);
          if (!c) return send(res, { status: 404, json: { error: { code: 'not_found', message: 'unknown camera' } } });
          if (!c.streaming) return send(res, { status: 503, json: { error: { code: 'unavailable', message: 'camera is not streaming' } } });
          const frame = (i: number) => (c.session ? boardJpeg(i) : previewJpeg(i, c.tagOffset));
          if (cam[2] === 'snapshot.jpg') {
            res.writeHead(200, { 'Content-Type': 'image/jpeg', 'Cache-Control': 'no-store' });
            return void res.end(frame(Math.floor(clock() / 66) % LOOP_FRAMES));
          }
          // Admission and the bandwidth governor live in the mock daemon: 503 `bandwidth` when even the floor would not fit.
          const admitted = daemon.openStream(id, url.searchParams, req.socket.remoteAddress ?? '192.168.1.50');
          if ('error' in admitted) return send(res, admitted.error);
          const stream = admitted.stream;
          res.writeHead(200, { 'Content-Type': 'multipart/x-mixed-replace; boundary=orionframe', 'Cache-Control': 'no-cache, no-store' });
          streams.add(res);
          let timer: ReturnType<typeof setTimeout> | undefined;
          const push = () => {
            const jpg = frame((Math.floor(clock() / 66) + c.phase) % LOOP_FRAMES);
            res.write(`--orionframe\r\nContent-Type: image/jpeg\r\nContent-Length: ${jpg.length}\r\n\r\n`);
            res.write(jpg);
            res.write('\r\n');
            // paced by what the governor currently allows this stream
            timer = setTimeout(push, 1000 / Math.min(30, Math.max(1, daemon.streamNow(stream.id)?.fps ?? 15)));
          };
          push();
          req.on('close', () => {
            clearTimeout(timer);
            daemon.closeStream(stream.id);
            streams.delete(res);
          });
          return;
        }
        const body = await readBody(req);
        let json: unknown;
        const ctype = req.headers['content-type'] ?? '';
        if (body.length > 0 && ctype.includes('json')) {
          try {
            json = JSON.parse(body.toString('utf8'));
          } catch {
            return send(res, { status: 400, json: { error: { code: 'bad_json', message: 'request body is not valid JSON' } } });
          }
        }
        return send(res, daemon.handle({ method: req.method ?? 'GET', path, query: url.searchParams, body: json, rawBody: body }));
      }
      if (root) {
        let file = normalize(join(root, path === '/' ? 'index.html' : path));
        if (!file.startsWith(root)) return send(res, { status: 400, json: {} });
        if (!existsSync(file) || !statSync(file).isFile()) {
          if (extname(path)) return send(res, { status: 404, json: { error: { code: 'not_found', message: 'no such file' } } });
          file = join(root, 'index.html'); // SPA fallback, like oriond
        }
        res.writeHead(200, { 'Content-Type': MIME[extname(file)] ?? 'application/octet-stream', 'Cache-Control': file.includes('/assets/') ? 'public, max-age=31536000, immutable' : 'no-cache' });
        return void res.end(readFileSync(file));
      }
      send(res, { status: 404, json: { error: { code: 'not_found', message: 'dashboard not served (use --static dist or the Vite dev server)' } } });
    } catch (e) {
      send(res, { status: 500, json: { error: { code: 'internal', message: e instanceof Error ? e.message : String(e) } } });
    }
  });

  await new Promise<void>((ok) => server.listen(opts.port ?? 5801, opts.host ?? '127.0.0.1', ok));
  const addr = server.address();
  const port = typeof addr === 'object' && addr ? addr.port : (opts.port ?? 5801);
  return {
    server,
    daemon,
    port,
    close: () =>
      new Promise<void>((done) => {
        clearInterval(ticker);
        clearInterval(ping);
        for (const r of sse) r.end();
        for (const r of streams) r.end();
        server.closeAllConnections?.();
        server.close(() => done());
      }),
  };
}

function arg(name: string): string | undefined {
  const i = process.argv.indexOf(`--${name}`);
  return i >= 0 ? process.argv[i + 1] : undefined;
}

if (process.argv[1] && fileURLToPath(import.meta.url) === resolve(process.argv[1])) {
  const staticDir = arg('static');
  const port = Number(arg('port') ?? 5801);
  startMockServer({ port, staticDir, root: process.argv.includes('--root'), seed: process.argv.includes('--empty') ? 'empty' : 'full' }).then(({ port: p }) => {
    console.log(`mock oriond on http://127.0.0.1:${p}${staticDir ? ` (dashboard from ${staticDir})` : ' (API only)'}`);
  });
}
