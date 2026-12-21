import type { ServerEvent } from './types';

export type StreamState = 'connecting' | 'live' | 'reconnecting';

export type StreamInfo = {
  state: StreamState;
  /** Consecutive failed attempts since the last time the stream was live. */
  attempt: number;
  /** ms until the next reconnect attempt (reconnecting only). */
  retryInMs: number | null;
};

export type EventStreamOptions = {
  url: string;
  onEvent: (e: ServerEvent) => void;
  onState: (info: StreamInfo) => void;
  /** Injectable for tests. */
  EventSourceCtor?: typeof EventSource;
  /** No message for this long (the daemon sends `status` at 4 Hz, so 3 s is 12 missed beats) => the connection is dead. */
  staleMs?: number;
  baseDelayMs?: number;
  maxDelayMs?: number;
  random?: () => number;
};

export const EVENT_NAMES = ['status', 'frame', 'objects', 'calibration', 'recording', 'log'] as const;

/** Exponential backoff with ±20 % jitter: 1 s, 2 s, 4 s, 8 s, then 10 s. */
export function backoffDelay(attempt: number, base = 1000, max = 10_000, random: () => number = Math.random): number {
  const d = Math.min(max, base * 2 ** Math.max(0, attempt));
  return Math.round(d * (0.8 + 0.4 * random()));
}

/**
 * SSE client with its own reconnect policy. Native EventSource retries only some failures
 * (never after an HTTP error such as 503 "too many streaming clients") and never reports a
 * silently dead connection, so we close and recreate it ourselves and run a stale watchdog.
 */
export function openEventStream(opts: EventStreamOptions): { close: () => void; reconnectNow: () => void } {
  const ES = opts.EventSourceCtor ?? globalThis.EventSource;
  const staleMs = opts.staleMs ?? 3000;
  let es: EventSource | null = null;
  let attempt = 0;
  let closed = false;
  let live = false;
  let lastMsg = 0;
  let retryTimer: ReturnType<typeof setTimeout> | null = null;
  let watchdog: ReturnType<typeof setInterval> | null = null;

  const emit = (state: StreamState, retryInMs: number | null = null) => opts.onState({ state, attempt, retryInMs });

  const teardown = () => {
    if (es) {
      es.onopen = null;
      es.onerror = null;
      es.close();
      es = null;
    }
    live = false;
  };

  const scheduleRetry = () => {
    if (closed) return;
    teardown();
    const delay = backoffDelay(attempt, opts.baseDelayMs, opts.maxDelayMs, opts.random);
    attempt += 1;
    emit('reconnecting', delay);
    if (retryTimer) clearTimeout(retryTimer);
    retryTimer = setTimeout(connect, delay);
  };

  function connect() {
    if (closed) return;
    retryTimer = null;
    teardown();
    emit(attempt === 0 ? 'connecting' : 'reconnecting', null);
    let src: EventSource;
    try {
      src = new ES(opts.url);
    } catch {
      scheduleRetry();
      return;
    }
    es = src;
    lastMsg = Date.now();
    src.onopen = () => {
      if (es !== src) return;
      live = true;
      attempt = 0;
      lastMsg = Date.now();
      emit('live');
    };
    src.onerror = () => {
      if (es !== src) return;
      scheduleRetry();
    };
    for (const name of EVENT_NAMES) {
      src.addEventListener(name, (ev) => {
        if (es !== src) return;
        lastMsg = Date.now();
        if (!live) {
          // Some stacks deliver data before/without `open`; treat the first message as proof of life.
          live = true;
          attempt = 0;
          emit('live');
        }
        let data: unknown;
        try {
          data = JSON.parse((ev as MessageEvent<string>).data);
        } catch {
          return; // malformed event: ignore, keep the stream
        }
        try {
          opts.onEvent({ event: name, data } as ServerEvent);
        } catch (e) {
          console.error('event handler failed', e);
        }
      });
    }
  }

  watchdog = setInterval(() => {
    if (closed || !es || !live) return;
    if (Date.now() - lastMsg > staleMs) scheduleRetry();
  }, 500);

  // The browser knows the network is gone before any timeout does (phones leaving Wi-Fi, airplane mode).
  const onOffline = () => {
    if (closed || !es || !live) return;
    scheduleRetry();
  };
  globalThis.addEventListener?.('offline', onOffline);

  const onOnline = () => {
    if (closed || live) return;
    if (retryTimer) clearTimeout(retryTimer);
    connect();
  };
  globalThis.addEventListener?.('online', onOnline);

  connect();

  return {
    close() {
      closed = true;
      teardown();
      if (retryTimer) clearTimeout(retryTimer);
      if (watchdog) clearInterval(watchdog);
      globalThis.removeEventListener?.('online', onOnline);
      globalThis.removeEventListener?.('offline', onOffline);
    },
    reconnectNow() {
      if (closed) return;
      if (retryTimer) clearTimeout(retryTimer);
      connect();
    },
  };
}
