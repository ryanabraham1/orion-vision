import { afterEach, beforeEach, describe, expect, it, vi } from 'vitest';
import { backoffDelay, openEventStream, type StreamInfo } from './events';
import { FakeEventSource } from '../test/harness';
import type { ServerEvent } from './types';

const ES = FakeEventSource as unknown as typeof EventSource;

function start(extra: Partial<Parameters<typeof openEventStream>[0]> = {}) {
  const states: StreamInfo[] = [];
  const events: ServerEvent[] = [];
  const s = openEventStream({ url: '/api/v1/events', EventSourceCtor: ES, random: () => 0.5, onState: (i) => states.push(i), onEvent: (e) => events.push(e), ...extra });
  return { s, states, events };
}

describe('SSE client', () => {
  beforeEach(() => {
    vi.useFakeTimers();
    FakeEventSource.instances = [];
  });
  afterEach(() => vi.useRealTimers());

  it('goes live on open and delivers parsed events', () => {
    const { states, events } = start();
    expect(states.at(-1)?.state).toBe('connecting');
    FakeEventSource.latest.open();
    expect(states.at(-1)?.state).toBe('live');
    FakeEventSource.latest.emit('log', { tsMs: 1, level: 'info', msg: 'hi' });
    expect(events).toEqual([{ event: 'log', data: { tsMs: 1, level: 'info', msg: 'hi' } }]);
  });

  it('ignores malformed event data without dropping the stream', () => {
    const { states, events } = start();
    FakeEventSource.latest.open();
    FakeEventSource.latest.emit('status', '{not json');
    FakeEventSource.latest.emit('recording', { active: false });
    expect(events).toHaveLength(1);
    expect(states.at(-1)?.state).toBe('live');
  });

  it('reconnects with exponential backoff and resets after a successful open', () => {
    const { states } = start();
    FakeEventSource.latest.open();
    FakeEventSource.latest.fail();
    expect(states.at(-1)).toMatchObject({ state: 'reconnecting', attempt: 1, retryInMs: 1000 });
    expect(FakeEventSource.instances).toHaveLength(1);
    vi.advanceTimersByTime(1000);
    expect(FakeEventSource.instances).toHaveLength(2);
    FakeEventSource.latest.fail(); // never opened: attempt 2
    expect(states.at(-1)).toMatchObject({ attempt: 2, retryInMs: 2000 });
    vi.advanceTimersByTime(2000);
    FakeEventSource.latest.fail();
    expect(states.at(-1)).toMatchObject({ attempt: 3, retryInMs: 4000 });
    vi.advanceTimersByTime(4000);
    FakeEventSource.latest.open();
    expect(states.at(-1)).toMatchObject({ state: 'live', attempt: 0 });
    FakeEventSource.latest.fail();
    expect(states.at(-1)).toMatchObject({ attempt: 1, retryInMs: 1000 }); // backoff restarted
    // old connections are closed, not leaked
    expect(FakeEventSource.instances.slice(0, -1).every((i) => i.closed)).toBe(true);
  });

  it('caps the delay and keeps jitter within ±20 %', () => {
    expect(backoffDelay(10, 1000, 10_000, () => 0.5)).toBe(10_000);
    expect(backoffDelay(0, 1000, 10_000, () => 0)).toBe(800);
    expect(backoffDelay(0, 1000, 10_000, () => 1)).toBe(1200);
  });

  it('treats a silent connection as dead (watchdog) and reconnects', () => {
    const { states } = start({ staleMs: 3000 });
    FakeEventSource.latest.open();
    vi.advanceTimersByTime(2500);
    expect(states.at(-1)?.state).toBe('live');
    vi.advanceTimersByTime(1500);
    expect(states.at(-1)?.state).toBe('reconnecting');
    vi.advanceTimersByTime(1100);
    expect(FakeEventSource.instances).toHaveLength(2);
  });

  it('messages keep the watchdog quiet', () => {
    const { states } = start({ staleMs: 3000 });
    FakeEventSource.latest.open();
    for (let i = 0; i < 10; i++) {
      vi.advanceTimersByTime(2000);
      FakeEventSource.latest.emit('status', { v: i });
    }
    expect(states.at(-1)?.state).toBe('live');
    expect(FakeEventSource.instances).toHaveLength(1);
  });

  it('reconnectNow skips the wait; close() stops everything', () => {
    const { s, states } = start();
    FakeEventSource.latest.fail();
    expect(states.at(-1)?.state).toBe('reconnecting');
    s.reconnectNow();
    expect(FakeEventSource.instances).toHaveLength(2);
    s.close();
    const n = states.length;
    FakeEventSource.latest.fail();
    vi.advanceTimersByTime(60_000);
    expect(states).toHaveLength(n);
    expect(FakeEventSource.instances).toHaveLength(2);
    expect(FakeEventSource.latest.closed).toBe(true);
  });
});
