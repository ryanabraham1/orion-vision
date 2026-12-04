const NBSP = ' ';

export function fmtNum(v: number | null | undefined, digits = 1): string {
  if (v === null || v === undefined || !Number.isFinite(v)) return '—';
  return v.toFixed(digits).replace('-', '−');
}

/** 1284019337 -> "1 284 019 337" (non-breaking spaces). */
export function groupDigits(n: number): string {
  const s = Math.abs(Math.round(n)).toString();
  return s.replace(/\B(?=(\d{3})+(?!\d))/g, NBSP);
}

export function fmtUs(us: number | null | undefined): string {
  if (us === null || us === undefined || !Number.isFinite(us)) return '—';
  return `${groupDigits(us)}${NBSP}µs`;
}

export function fmtSignedUs(us: number): string {
  return `${us < 0 ? '−' : '+'}${groupDigits(us)}${NBSP}µs`;
}

/** Clock offset in the unit that reads best: 1284019337 µs -> "+1284.019 s", 12345 -> "+12.345 ms", 850 -> "+850 µs". */
export function fmtOffset(us: number | null | undefined): string {
  if (us === null || us === undefined || !Number.isFinite(us)) return '—';
  const sign = us < 0 ? '−' : '+';
  const a = Math.abs(us);
  if (a >= 1_000_000) return `${sign}${(a / 1_000_000).toFixed(3)}${NBSP}s`;
  if (a >= 1000) return `${sign}${(a / 1000).toFixed(3)}${NBSP}ms`;
  return `${sign}${Math.round(a)}${NBSP}µs`;
}

export function fmtMs(ms: number | null | undefined, digits = 1): string {
  return `${fmtNum(ms, digits)}${NBSP}ms`;
}

export function fmtBytes(b: number): string {
  if (!Number.isFinite(b)) return '—';
  const units = ['B', 'kB', 'MB', 'GB', 'TB'];
  let v = b;
  let i = 0;
  while (v >= 1000 && i < units.length - 1) {
    v /= 1000;
    i++;
  }
  return `${v >= 100 || i === 0 ? v.toFixed(0) : v.toFixed(1)}${NBSP}${units[i]}`;
}

export function fmtMb(mb: number): string {
  return fmtBytes(mb * 1_000_000);
}

/** 72.4 -> "1:12.4"; withTenths=false -> "1:12". */
export function fmtDuration(s: number, withTenths = false): string {
  if (!Number.isFinite(s) || s < 0) return '—';
  const total = Math.floor(s);
  const m = Math.floor(total / 60);
  const sec = total % 60;
  const base = `${m}:${sec.toString().padStart(2, '0')}`;
  return withTenths ? `${base}.${Math.floor((s - total) * 10)}` : base;
}

export function fmtAgo(ms: number): string {
  if (!Number.isFinite(ms) || ms < 0) return '—';
  if (ms < 1000) return `${(ms / 1000).toFixed(1)}${NBSP}s ago`;
  if (ms < 60_000) return `${(ms / 1000).toFixed(1)}${NBSP}s ago`;
  return `${Math.floor(ms / 60_000)}${NBSP}min ago`;
}

export function fmtUptime(s: number): string {
  const d = Math.floor(s / 86400);
  const h = Math.floor((s % 86400) / 3600);
  const m = Math.floor((s % 3600) / 60);
  if (d > 0) return `${d} d ${h} h`;
  if (h > 0) return `${h} h ${m} min`;
  return `${m} min ${Math.floor(s % 60)} s`;
}

export function fmtMode(m: { width: number; height: number; fps: number; format: string } | null | undefined): string {
  if (!m) return '—';
  return `${m.width}${NBSP}×${NBSP}${m.height} · ${Math.round(m.fps)} fps · ${m.format}`;
}

export function fmtRes(m: { width: number; height: number } | null | undefined): string {
  return m ? `${m.width}${NBSP}×${NBSP}${m.height}` : '—';
}

export function fmtDate(iso: string | null): string {
  if (!iso) return '';
  const d = new Date(iso);
  if (Number.isNaN(d.getTime())) return '';
  return d.toLocaleString(undefined, { dateStyle: 'medium', timeStyle: 'short' });
}

export function clamp(v: number, lo: number, hi: number): number {
  return Math.min(hi, Math.max(lo, v));
}

/**
 * Shortens `s` to about `max` characters by cutting out the middle, keeping the scheme/prefix up to the
 * first ':' and the tail: "v4l2:/dev/v4l/by-path/platform-xhci-usb-0:1.2:1.0-video-index0" -> "v4l2:…video-index0".
 */
export function middleTruncate(s: string, max = 24): string {
  if (s.length <= max) return s;
  const colon = s.indexOf(':');
  const head = colon > 0 && colon < 12 ? s.slice(0, colon + 1) : s.slice(0, Math.ceil((max - 1) / 3));
  let tail = s.slice(s.length - Math.max(4, max - head.length - 1));
  const cut = tail.search(/[-/_]/); // start the tail at a token boundary: "…video-index0", not "…2:1.0-video-index0"
  if (cut > 0 && cut < tail.length - 4) tail = tail.slice(cut + 1);
  return `${head}…${tail}`;
}
