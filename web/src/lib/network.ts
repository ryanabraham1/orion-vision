// Bandwidth budgets (docs/API.md Status.network, Settings.network, CameraConfig.stream.preset): wording, thresholds,
// stream presets and the "reduced to fit the budget" caption. Every function tolerates missing fields (an older daemon).

import type { FieldModeSetting, NetworkSettings, NetworkStatus, NetworkStream, StreamConfig, StreamPreset, VideoMode } from '../api/types';
import { fmtNum } from './format';

const NBSP = ' ';

/** The FRC field radio allows each team 7 Mbit/s. Usage above it warns in every mode. */
export const FIELD_LIMIT_MBPS = 7;
/** Usage at or above this share of the budget in force warns. */
export const WARN_FRACTION = 0.85;

export const NETWORK_DEFAULTS: NetworkSettings = {
  fieldMode: 'auto',
  competitionBudgetMbps: 4,
  homeBudgetMbps: null,
  sseFrameHz: 10,
  ntConvenienceHz: null,
};

/** Ranges from docs/API.md Settings.network. ntConvenienceHz: the docs give no upper bound; the daemon answers 400 "must be in [0, 120]", so 120 is the limit here. */
export const NETWORK_RANGES = {
  competitionBudgetMbps: { min: 0.5, max: 100 },
  homeBudgetMbps: { min: 0.5, max: 1000 },
  sseFrameHz: { min: 1, max: 30 },
  ntConvenienceHz: { min: 0, max: 120 },
} as const;

export const FIELD_MODES: { value: FieldModeSetting; label: string; help: string }[] = [
  {
    value: 'auto',
    label: 'Auto',
    help: 'Use the competition budget only while the robot reports that it is connected to a field. At home there is no competition limit.',
  },
  {
    value: 'on',
    label: 'On',
    help: 'Always use the competition budget. Use this to rehearse at home, or if your robot code does not report the field.',
  },
  {
    value: 'off',
    label: 'Off',
    help: 'Never use the competition budget, even on a field. Only the home budget below applies, if you set one.',
  },
];

export const fmtMbps = (v: number | null | undefined, digits = 1): string => fmtNum(v, digits);

// ---------- the budget in force ----------

export type BudgetWording = {
  /** One line, e.g. "Competition budget: robot reports a field connection" or "Home: no limit". */
  basis: string;
  /** Why, when `basis` does not already say it (home budgets). */
  why: string | null;
};

const COMPETITION_WHY: Record<string, string> = {
  fms_attached: 'robot reports a field connection',
  forced_on: 'forced on',
};
const HOME_WHY: Record<string, string> = {
  fms_not_attached: 'the robot reports no field connection',
  no_fms_topic: 'robot code does not report the field',
  forced_off: 'field mode is off',
};

export function budgetWording(n: NetworkStatus): BudgetWording {
  const reason = n.fieldMode.reason;
  if (n.fieldMode.active) {
    const why = COMPETITION_WHY[reason] ?? reason;
    return { basis: `Competition budget: ${why}`, why: null };
  }
  const why = HOME_WHY[reason] ?? reason;
  const cap = why.charAt(0).toUpperCase() + why.slice(1);
  if (n.budgetMbps == null) return { basis: 'Home: no limit', why: cap };
  return { basis: `Home budget ${fmtMbps(n.budgetMbps)}${NBSP}Mbit/s`, why: cap };
}

/** "Limiting previews to stay under 4.0 Mbit/s" (the daemon's own limitedReason follows it). */
export function limitingText(n: NetworkStatus): string | null {
  if (!n.limited) return null;
  return n.budgetMbps != null ? `Limiting previews to stay under ${fmtMbps(n.budgetMbps)}${NBSP}Mbit/s` : 'Limiting previews';
}

// ---------- usage ----------

export type UsageTone = 'ok' | 'warn' | 'bad' | 'neutral';

export type UsageLevel = {
  tone: UsageTone;
  text: string;
  /** Share of the meter's full scale (the budget, or the field limit while unlimited), 0..1. */
  fraction: number;
  /** What a full meter means in Mbit/s. */
  scale: number;
  /** Warns (usage >= 85 % of the budget, or above the field limit). */
  warn: boolean;
  /** One more sentence when it helps (above the field limit). */
  detail: string | null;
};

export function usageLevel(n: NetworkStatus): UsageLevel {
  const total = n.usage.totalMbps;
  const budget = n.budgetMbps;
  const scale = budget ?? FIELD_LIMIT_MBPS;
  const fraction = Math.max(0, Math.min(1, scale > 0 ? total / scale : 0));
  if (total > FIELD_LIMIT_MBPS) {
    const detail = n.fieldMode.active
      ? `The field radio drops traffic above ${FIELD_LIMIT_MBPS}${NBSP}Mbit/s. Close previews or lower the budget.`
      : `Fine at home, but the field radio drops traffic above ${FIELD_LIMIT_MBPS}${NBSP}Mbit/s. Field mode limits this automatically.`;
    return { tone: 'bad', text: `Above the ${FIELD_LIMIT_MBPS}${NBSP}Mbit/s field limit`, fraction, scale, warn: true, detail };
  }
  if (budget == null) return { tone: 'neutral', text: 'No limit set', fraction, scale, warn: false, detail: null };
  if (total > budget) return { tone: 'warn', text: 'Over the budget', fraction, scale, warn: true, detail: null };
  if (total >= budget * WARN_FRACTION) return { tone: 'warn', text: 'Close to the budget', fraction, scale, warn: true, detail: null };
  return { tone: 'ok', text: 'Within the budget', fraction, scale, warn: false, detail: null };
}

export type UsageRow = { key: 'preview' | 'sse' | 'api' | 'nt'; label: string; mbps: number; note?: string };

/** Per-category breakdown; the first three count against the budget, NetworkTables does not. */
export function usageRows(n: NetworkStatus): UsageRow[] {
  const u = n.usage;
  return [
    { key: 'preview', label: 'Previews', mbps: u.previewMbps },
    { key: 'sse', label: 'Dashboard events', mbps: u.sseMbps },
    { key: 'api', label: 'API', mbps: u.apiMbps },
    { key: 'nt', label: 'NetworkTables', mbps: u.ntMbps, note: 'robot Ethernet, not counted' },
  ];
}

/** Summary for the sidebar: "Field mode · 4.0 Mbit/s". null = field mode is not active (or unknown). */
export function fieldModeIndicator(n: NetworkStatus | undefined): { text: string; tone: UsageTone } | null {
  if (!n || !n.fieldMode.active) return null;
  const lvl = usageLevel(n);
  return { text: n.budgetMbps != null ? `Field mode · ${Number(n.budgetMbps.toFixed(1))}${NBSP}Mbit/s` : 'Field mode', tone: lvl.warn ? lvl.tone : 'neutral' };
}

// ---------- stream presets ----------

export type NamedPreset = Exclude<StreamPreset, 'custom'>;

export const STREAM_PRESETS: Record<NamedPreset, { label: string; fps: number; scale: number; quality: number }> = {
  low: { label: 'Low', fps: 10, scale: 4, quality: 50 },
  medium: { label: 'Medium', fps: 15, scale: 2, quality: 60 },
  high: { label: 'High', fps: 30, scale: 2, quality: 70 },
  full: { label: 'Full resolution', fps: 30, scale: 1, quality: 85 },
};

export const PRESET_ORDER: NamedPreset[] = ['low', 'medium', 'high', 'full'];

/** What the dashboard asks for on Overview thumbnails: the "medium" preset, below the camera's own setting on Camera setup. */
export const OVERVIEW_STREAM = { fps: STREAM_PRESETS.medium.fps, scale: STREAM_PRESETS.medium.scale, quality: STREAM_PRESETS.medium.quality } as const;

export function presetLabel(p: StreamPreset): string {
  return p === 'custom' ? 'Custom' : STREAM_PRESETS[p].label;
}

/** The preset a stream config is on: the daemon's word when it sends one, else whichever named preset the numbers match. */
export function presetOf(s: Pick<StreamConfig, 'maxFps' | 'scale' | 'quality' | 'preset'>): StreamPreset {
  if (s.preset) return s.preset;
  for (const p of PRESET_ORDER) {
    const v = STREAM_PRESETS[p];
    if (v.fps === s.maxFps && v.scale === s.scale && v.quality === s.quality) return p;
  }
  return 'custom';
}

/** The draft after choosing a preset: named presets fill the three values, "custom" keeps them. */
export function withPreset(s: StreamConfig, p: StreamPreset): StreamConfig {
  if (p === 'custom') return { ...s, preset: 'custom' };
  const v = STREAM_PRESETS[p];
  return { ...s, preset: p, maxFps: v.fps, scale: v.scale, quality: v.quality };
}

/**
 * The `stream` part of a PUT /cameras/{id}/config patch. "Setting any of maxFps / scale / quality directly makes it custom",
 * so choosing a named preset must send the preset alone, never together with the numbers it fills (the daemon could read
 * them as direct edits and land on "custom").
 */
export function streamPatch(patch: Record<string, unknown> | undefined): Record<string, unknown> | undefined {
  const stream = patch?.stream as Record<string, unknown> | undefined;
  if (!patch || !stream) return patch;
  const p = stream.preset;
  if (typeof p === 'string' && p !== 'custom') return { ...patch, stream: { ...(stream.overlay !== undefined ? { overlay: stream.overlay } : {}), preset: p } };
  return patch;
}

// ---------- requested vs effective ----------

export type Triple = { fps: number; scale: number; quality: number };

/** Size of the picture a preview shows at a downscale factor. */
export function previewSize(mode: Pick<VideoMode, 'width' | 'height'> | null | undefined, scale: number): { w: number; h: number } | null {
  if (!mode || !mode.width || !mode.height || !(scale > 0)) return null;
  return { w: Math.round(mode.width / scale), h: Math.round(mode.height / scale) };
}

export function fmtPreview(mode: Pick<VideoMode, 'width' | 'height'> | null | undefined, t: Triple): string {
  const sz = previewSize(mode, t.scale);
  return `${sz ? `${sz.w}${NBSP}×${NBSP}${sz.h} · ` : `1/${t.scale} size · `}${fmtNum(t.fps, 0)} fps · quality ${fmtNum(t.quality, 0)}`;
}

export function isReduced(s: Pick<NetworkStream, 'requested' | 'effective'>): boolean {
  const { requested: r, effective: e } = s;
  return e.fps < r.fps || e.scale > r.scale || e.quality < r.quality;
}

/**
 * The stream of a camera that this dashboard's preview most likely is. The daemon lists streams by client address and the
 * dashboard does not know its own, so with several viewers the most reduced one is taken (fair share keeps them close).
 */
export function streamFor(n: NetworkStatus | undefined, camera: string): NetworkStream | undefined {
  const list = (n?.streams ?? []).filter((s) => s.camera === camera);
  if (list.length === 0) return undefined;
  const cost = (s: NetworkStream) => (s.effective.fps / s.effective.scale ** 2) * s.effective.quality;
  return [...list].sort((a, b) => cost(a) - cost(b))[0];
}

/** "Showing 480×360 at 8 fps, reduced to fit the budget". null = not reduced. */
export function reducedCaption(s: NetworkStream | undefined, mode: Pick<VideoMode, 'width' | 'height'> | null | undefined): string | null {
  if (!s || s.loopback || !isReduced(s)) return null;
  const sz = previewSize(mode, s.effective.scale);
  return `Showing ${sz ? `${sz.w}×${sz.h}` : `1/${s.effective.scale} size`} at ${fmtNum(s.effective.fps, 0)} fps, reduced to fit the budget`;
}

// ---------- the 503 on a preview ----------

export type StreamRefusal = { code: string; message: string };

/** Plain words for a refused preview. `bandwidth` and `busy` are the documented codes. */
export function refusalText(r: StreamRefusal): { title: string; detail: string } {
  if (r.code === 'bandwidth') return { title: 'Preview paused to protect the bandwidth budget', detail: r.message || 'The previews already open are at the lowest quality the budget allows.' };
  if (r.code === 'busy') return { title: 'Too many previews are open', detail: r.message || 'Close a preview on another device and try again.' };
  return { title: 'Preview unavailable', detail: r.message };
}
