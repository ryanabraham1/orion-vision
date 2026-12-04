import { afterEach, describe, expect, it, vi } from 'vitest';
import { ApiError, api, request, urls } from './client';

afterEach(() => vi.unstubAllGlobals());

const json = (status: number, body: unknown) => new Response(JSON.stringify(body), { status, headers: { 'Content-Type': 'application/json' } });

describe('api client', () => {
  it('parses the daemon error envelope', async () => {
    vi.stubGlobal('fetch', vi.fn(async () => json(409, { error: { code: 'already_recording', message: 'a recording is already running' } })));
    const e = await api.startRecording().catch((x: unknown) => x);
    expect(e).toBeInstanceOf(ApiError);
    expect(e).toMatchObject({ status: 409, code: 'already_recording', message: 'a recording is already running' });
  });

  it('survives non-JSON error bodies', async () => {
    vi.stubGlobal('fetch', vi.fn(async () => new Response('Bad gateway', { status: 502 })));
    await expect(api.status()).rejects.toMatchObject({ status: 502, message: 'Bad gateway' });
  });

  it('maps a network failure to ApiError status 0', async () => {
    vi.stubGlobal('fetch', vi.fn(async () => Promise.reject(new TypeError('Failed to fetch'))));
    const e = await api.status().catch((x: unknown) => x);
    expect(e).toBeInstanceOf(ApiError);
    expect((e as ApiError).isNetwork).toBe(true);
  });

  it('times out slow requests', async () => {
    vi.stubGlobal(
      'fetch',
      vi.fn((_u: string, init: RequestInit) => new Promise((_r, rej) => init.signal?.addEventListener('abort', () => rej(new DOMException('aborted', 'AbortError'))))),
    );
    await expect(request('/status', { timeoutMs: 20 })).rejects.toMatchObject({ code: 'timeout' });
  });

  it('lets caller aborts through as AbortError', async () => {
    vi.stubGlobal(
      'fetch',
      vi.fn((_u: string, init: RequestInit) => new Promise((_r, rej) => init.signal?.addEventListener('abort', () => rej(new DOMException('aborted', 'AbortError'))))),
    );
    const ctl = new AbortController();
    const p = request('/status', { signal: ctl.signal });
    ctl.abort();
    await expect(p).rejects.toMatchObject({ name: 'AbortError' });
  });

  it('returns undefined for 204 and sends JSON bodies', async () => {
    const f = vi.fn(async () => new Response(null, { status: 204 }));
    vi.stubGlobal('fetch', f);
    await expect(api.deleteRecording('a b')).resolves.toBeUndefined();
    expect(f).toHaveBeenCalledWith('/api/v1/recordings/a%20b', expect.objectContaining({ method: 'DELETE' }));
    await api.saveSettings({ teamNumber: 3256 });
    expect(f).toHaveBeenLastCalledWith('/api/v1/settings', expect.objectContaining({ method: 'PUT', body: '{"teamNumber":3256}' }));
  });

  it('builds URLs with encoded camera ids', () => {
    expect(urls.stream('usb-0:1.2', { scale: 2, fps: 15, nonce: 3 })).toBe('/api/v1/cameras/usb-0%3A1.2/stream.mjpg?overlay=0&scale=2&fps=15&t=3');
    expect(urls.snapshot('a', true)).toBe('/api/v1/cameras/a/snapshot.jpg?full=1');
    expect(urls.boardSvg({ type: 'chessboard', innerCornersX: 9, innerCornersY: 6, squareLengthMm: 25 })).toBe('/api/v1/calibration/board.svg?type=chessboard&innerCornersX=9&innerCornersY=6&squareLengthMm=25');
  });
});
