import { act, render } from '@testing-library/react';
import userEvent from '@testing-library/user-event';
import { vi } from 'vitest';
import App from '../App';
import { MockDaemon, type MockOptions } from '../../mock/daemon';
import { LiveStore } from '../state/live';

/** Minimal EventSource double the tests drive by hand. */
export class FakeEventSource {
  static instances: FakeEventSource[] = [];
  static get latest(): FakeEventSource {
    const l = FakeEventSource.instances.at(-1);
    if (!l) throw new Error('no EventSource was created');
    return l;
  }
  readyState = 0;
  closed = false;
  onopen: ((e: Event) => void) | null = null;
  onerror: ((e: Event) => void) | null = null;
  private listeners = new Map<string, ((e: MessageEvent<string>) => void)[]>();
  constructor(public url: string) {
    FakeEventSource.instances.push(this);
  }
  addEventListener(name: string, cb: (e: MessageEvent<string>) => void) {
    this.listeners.set(name, [...(this.listeners.get(name) ?? []), cb]);
  }
  removeEventListener() {}
  close() {
    this.closed = true;
  }
  open() {
    this.readyState = 1;
    this.onopen?.(new Event('open'));
  }
  emit(name: string, data: unknown) {
    const ev = { data: typeof data === 'string' ? data : JSON.stringify(data) } as MessageEvent<string>;
    this.listeners.get(name)?.forEach((cb) => cb(ev));
  }
  fail() {
    this.onerror?.(new Event('error'));
  }
}

/**
 * XMLHttpRequest double for raw uploads (`uploadRaw`): the body goes to the mock daemon, with one progress event at
 * half and one at the end. A test can hold the answer back with `FakeXMLHttpRequest.gate` to look at the progress bar.
 */
export class FakeXMLHttpRequest {
  static daemon: MockDaemon | null = null;
  static gate: Promise<void> | null = null;
  static sent: { method: string; url: URL; headers: Record<string, string>; bytes: number }[] = [];
  upload: { onprogress: ((e: { lengthComputable: boolean; loaded: number; total: number }) => void) | null } = { onprogress: null };
  onload: (() => void) | null = null;
  onerror: (() => void) | null = null;
  ontimeout: (() => void) | null = null;
  onabort: (() => void) | null = null;
  status = 0;
  statusText = '';
  responseText = '';
  timeout = 0;
  private method = 'GET';
  private url = new URL('http://dash.test/');
  private headers: Record<string, string> = {};
  private aborted = false;
  open(method: string, url: string) {
    this.method = method;
    this.url = new URL(url, 'http://dash.test');
  }
  setRequestHeader(name: string, value: string) {
    this.headers[name] = value;
  }
  abort() {
    if (this.aborted) return;
    this.aborted = true;
    this.onabort?.();
  }
  send(body: Blob) {
    void (async () => {
      const raw = new Uint8Array(await body.arrayBuffer());
      const daemon = FakeXMLHttpRequest.daemon;
      if (this.aborted || !daemon) return;
      FakeXMLHttpRequest.sent.push({ method: this.method, url: this.url, headers: { ...this.headers }, bytes: raw.length });
      await act(async () => this.upload.onprogress?.({ lengthComputable: true, loaded: raw.length / 2, total: raw.length }));
      if (FakeXMLHttpRequest.gate) await FakeXMLHttpRequest.gate;
      if (this.aborted) return;
      const r = daemon.handle({ method: this.method, path: this.url.pathname, query: this.url.searchParams, rawBody: raw });
      this.status = r.status;
      this.responseText = r.json === undefined ? '' : JSON.stringify(r.json);
      await act(async () => {
        this.upload.onprogress?.({ lengthComputable: true, loaded: raw.length, total: raw.length });
        this.onload?.();
      });
    })();
  }
}

/** Routes fetch() and raw uploads to the in-memory mock daemon. */
export function installFakeApi(daemon: MockDaemon) {
  FakeXMLHttpRequest.daemon = daemon;
  FakeXMLHttpRequest.gate = null;
  FakeXMLHttpRequest.sent = [];
  vi.stubGlobal('XMLHttpRequest', FakeXMLHttpRequest);
  vi.stubGlobal(
    'fetch',
    vi.fn(async (input: RequestInfo | URL, init?: RequestInit) => {
      const url = new URL(typeof input === 'string' ? input : input instanceof URL ? input.href : input.url, 'http://dash.test');
      let body: unknown;
      let rawBody: Uint8Array | undefined;
      if (typeof init?.body === 'string') body = JSON.parse(init.body);
      else if (init?.body instanceof Blob) rawBody = new Uint8Array(await init.body.arrayBuffer());
      const r = daemon.handle({ method: init?.method ?? 'GET', path: url.pathname, query: url.searchParams, body, rawBody });
      if (r.raw) return new Response(typeof r.raw.data === 'string' ? r.raw.data : new Blob([r.raw.data as BlobPart]), { status: r.status, headers: { 'Content-Type': r.raw.type } });
      if (r.json === undefined) return new Response(null, { status: r.status });
      return new Response(JSON.stringify(r.json), { status: r.status, headers: { 'Content-Type': 'application/json' } });
    }),
  );
}

export async function setup(opts: MockOptions & { hash?: string; before?: (d: MockDaemon) => void } = {}) {
  FakeEventSource.instances = [];
  const daemon = new MockDaemon(opts);
  opts.before?.(daemon);
  installFakeApi(daemon);
  window.location.hash = opts.hash ?? '#/';
  const store = new LiveStore(FakeEventSource as unknown as typeof EventSource);
  const user = userEvent.setup();
  const utils = render(<App store={store} />);
  const es = () => FakeEventSource.latest;
  /** Advance the fake daemon by `ms` and deliver its SSE events. */
  const pump = async (ms = 300) => {
    await act(async () => {
      const events = daemon.tick(daemon.now + ms);
      for (const e of events) es().emit(e.event, e.data);
    });
  };
  await act(async () => es().open());
  await pump(300);
  return { daemon, store, user, es, pump, ...utils };
}
