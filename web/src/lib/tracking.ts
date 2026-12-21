// Temporal tag tracking: field specs (ranges from docs/API.md CameraConfig.tracking), plain-words labels for
// every mode / fallback / reset string the daemon can send, and the one-line summaries shown in the UI.
// Unknown strings (a newer daemon) are shown as they arrive.

import type { DetectorConfig, TrackingConfig, TrackingMode, TrackingStatus } from '../api/types';
import { fmtNum } from './format';

export const TRACKING_DEFAULTS: TrackingConfig = {
  enabled: true,
  fullScanInterval: 0,
  scanBands: 6,
  bandOverlapPx: 128,
  roiMargin: 0.25,
  velocityMargin: 0.25,
  minRoiPx: 64,
  maxRois: 32,
  maxRoiAreaFraction: 0.5,
  maxFrameWork: 0.85,
  strictRerun: false,
  lostSearchPx: 256,
  maxFrameGapUs: 100_000,
  maxMissedFrames: 3,
};

export type MapGuidedKey =
  | 'hintMotionMargin'
  | 'maxHintWork'
  | 'hintedScanBands'
  | 'hintSuspendFrames'
  | 'mapPosSigmaM'
  | 'mapYawSigmaDeg'
  | 'trustedFullScanInterval';
export type TrackingTuningKey = Exclude<keyof TrackingConfig, 'enabled' | 'strictRerun' | 'mapGuided' | 'mapTrusted' | MapGuidedKey>;

export type TrackingField = {
  key: TrackingTuningKey;
  label: string;
  /** Appended to the label, e.g. "(px)". */
  unit?: string;
  min: number;
  max: number;
  integer?: boolean;
  decimals?: number;
  hint: string;
};

/** Ranges are the daemon's (docs/API.md); the daemon answers 400 naming the field when one is out of range. */
export const TRACKING_FIELDS: readonly TrackingField[] = [
  { key: 'fullScanInterval', label: 'Full scan every', unit: 'frames', min: 0, max: 10000, integer: true, hint: 'Force a full scan this often. 0 = never.' },
  { key: 'scanBands', label: 'Background sweep bands', unit: 'bands', min: 0, max: 64, integer: true, hint: 'Bands swept in turn, one per tracked frame, to find new tags. 0 = no sweep.' },
  { key: 'bandOverlapPx', label: 'Band overlap', unit: 'px', min: 0, max: 4096, integer: true, hint: 'Overlap between neighbouring bands, so a tag on a seam is found.' },
  { key: 'roiMargin', label: 'Window margin', unit: 'tag sides', min: 0, max: 10, decimals: 2, hint: 'Space around a followed tag, in tag sides.' },
  { key: 'velocityMargin', label: 'Motion margin', unit: '× motion', min: 0, max: 10, decimals: 2, hint: 'Extra space along a tag’s motion, in multiples of the predicted motion.' },
  { key: 'minRoiPx', label: 'Smallest window', unit: 'px', min: 8, max: 4096, integer: true, hint: 'Narrowest search window.' },
  { key: 'maxRois', label: 'Most windows', min: 1, max: 256, integer: true, hint: 'With more windows than this, a full scan runs instead.' },
  { key: 'maxRoiAreaFraction', label: 'Largest window area', unit: 'fraction', min: 0.01, max: 1, decimals: 2, hint: 'If the windows cover more of the frame than this, a full scan runs instead.' },
  { key: 'maxFrameWork', label: 'Most work per frame', unit: 'fraction', min: 0.05, max: 1, decimals: 2, hint: 'Windows, sweep band and lost-tag searches together may cover at most this much of the frame. Above it, a full scan runs instead.' },
  { key: 'lostSearchPx', label: 'Lost tag search margin', unit: 'px', min: 0, max: 4096, integer: true, hint: 'How far around where a lost tag should be to look for it again. Sized for a 1600 px wide image.' },
  { key: 'maxFrameGapUs', label: 'Longest frame gap', unit: 'µs', min: 1000, max: 10_000_000, integer: true, hint: 'A longer gap between frames forces a full scan.' },
  { key: 'maxMissedFrames', label: 'Keep a lost tag', unit: 'frames', min: 0, max: 1000, integer: true, hint: 'Frames a vanished tag keeps its window.' },
];

export type MapGuidedField = Omit<TrackingField, 'key'> & { key: MapGuidedKey };

/** Defaults of the map-guided tuning (docs/API.md CameraConfig.tracking). */
export const MAP_GUIDED_DEFAULTS: Record<MapGuidedKey, number> = {
  hintMotionMargin: 0.1,
  maxHintWork: 0.15,
  hintedScanBands: 12,
  hintSuspendFrames: 30,
  mapPosSigmaM: 0.1,
  mapYawSigmaDeg: 1.5,
  trustedFullScanInterval: 30,
};

/** Map-guided detection tuning (docs/API.md CameraConfig.tracking, additive). */
export const MAP_GUIDED_FIELDS: readonly MapGuidedField[] = [
  { key: 'mapPosSigmaM', label: 'Robot pose error', unit: 'm', min: 0, max: 5, decimals: 2, hint: 'How far off the robot’s pose may be. Sizes the windows for tags predicted from the map.' },
  { key: 'mapYawSigmaDeg', label: 'Robot heading error', unit: '°', min: 0, max: 45, decimals: 1, hint: 'How far off the robot’s heading may be.' },
  { key: 'hintMotionMargin', label: 'Predicted motion margin', unit: '× motion', min: 0, max: 10, decimals: 2, hint: 'Extra window space along the motion the map predicts.' },
  { key: 'maxHintWork', label: 'Most work on predicted tags', unit: 'fraction', min: 0, max: 1, decimals: 2, hint: 'Windows for tags the map predicts but that are not yet followed may cover at most this much of the frame.' },
  { key: 'hintedScanBands', label: 'Sweep bands while the map agrees', unit: 'bands', min: 0, max: 64, integer: true, hint: 'Thinner background sweep while predictions match what is seen. 0 = use the normal band count.' },
  { key: 'hintSuspendFrames', label: 'Pause after a wrong prediction', unit: 'frames', min: 0, max: 10000, integer: true, hint: 'After a predicted tag is not where expected, predictions are ignored this long.' },
  { key: 'trustedFullScanInterval', label: 'Safety scan when trusting the map', unit: 'frames', min: 1, max: 10000, integer: true, hint: 'Experimental map-trusted mode only: a full scan this often. A tag the map does not predict can go unseen this many frames.' },
];

export const STRICT_RERUN_HINT = 'A tracked tag that is not found triggers a full re-scan of the same frame, so it is never missed, but worst-case latency is higher.';

// ---------- speedups: tracking.enabled / mapGuided / mapTrusted as on/off switches ----------

/**
 * The three tracking switches are a ladder: map-guided needs tracking, map-trusted needs map-guided. This is the
 * rung a config is on, i.e. what the detector actually does.
 */
export type SearchMode = 'full' | 'tracking' | 'mapGuided' | 'mapTrusted';

export function searchModeOf(t: TrackingConfig): SearchMode {
  if (!t.enabled) return 'full';
  if (t.mapGuided === undefined || t.mapGuided === false) return 'tracking';
  return t.mapTrusted ? 'mapTrusted' : 'mapGuided';
}

export type TrackingSwitch = 'enabled' | 'mapGuided' | 'mapTrusted';

/**
 * The fields to set when one switch is flipped. Turning tracking off keeps the two map switches as they were, so
 * turning it back on restores them; turning map-guided off also turns map-trusted off (it does nothing alone).
 * Only fields the daemon knows (`has`) are touched.
 */
export function trackingSwitchPatch(key: TrackingSwitch, on: boolean, has: { mapGuided: boolean; mapTrusted: boolean }): Partial<TrackingConfig> {
  if (key === 'enabled') return { enabled: on };
  if (key === 'mapGuided') return has.mapGuided ? { mapGuided: on, ...(on || !has.mapTrusted ? {} : { mapTrusted: false }) } : {};
  return has.mapTrusted ? { mapTrusted: on } : {};
}

/** One line of help per switch, and the longer text behind "More". */
export const SPEEDUP_TEXT: Record<TrackingSwitch | 'jpegDecoder' | 'fastQuads' | 'patternFit', { label: string; hint: string; more: string }> = {
  enabled: {
    label: 'Tag tracking',
    hint: 'Searches around tags it already sees instead of the whole frame, and sweeps the rest in the background.',
    more: 'Tags it is following are detected exactly as in a full scan. A newly appearing tag can be found a few frames later. Off: the whole frame is scanned every time, which is the slowest but depends on nothing from earlier frames.',
  },
  mapGuided: {
    label: 'Map-guided search',
    hint: 'The field map predicts where new tags will appear, so they are found at once.',
    more: "Uses the field layout and the robot's pose (or this camera's last pose turned by the gyro). It only decides where to look: reported tags are unchanged, and a wrong robot pose costs time, not accuracy.",
  },
  mapTrusted: {
    label: 'Map-trusted search',
    hint: "Test mode. Skips the background sweep while the map's predictions hold. Leave off for competition.",
    more: 'Looks only where tags are predicted or followed, with a full safety scan every few frames. A tag the field layout does not predict can go unseen until the next safety scan.',
  },
  patternFit: {
    label: 'Whole-pattern detection',
    hint: 'A new detector: finds more distant tags, places corners more accurately and takes less time.',
    more: 'Works on tag36h11 at full resolution (decimate 1, no blur); otherwise the normal detector runs. It scans every whole frame, so tag tracking and fast quad detection do nothing while it is on, and the minimum decision margin counts a third: 30 keeps tags at 10 and up. It has not been checked on a real camera yet, so compare the tag count and the robot pose with it on and off.',
  },
  fastQuads: {
    label: 'Fast quad detection',
    hint: 'Skips outlines that are unlikely to be tags and reuses edge samples. Partly hidden tags may be missed.',
    more: 'Tests on synthetic images found the same tags with it on and off. It has not been checked on a real camera, so compare the tag count and the detection time below with it on and off.',
  },
  jpegDecoder: {
    label: 'Two-core JPEG decode',
    hint: "Decodes each MJPEG frame on both of this camera's CPU cores. The picture is identical; only the decode time changes.",
    more: 'A frame it cannot handle goes to the standard decoder, so no frame is lost. Saving a change restarts this camera for a moment.',
  },
};

/** Whole-pattern detection is on and the detector settings let it run: every frame is then scanned in full. */
export function patternFitRuns(d: DetectorConfig): boolean {
  return d.patternFit === true && d.family === 'tag36h11' && d.quadDecimate <= 1 && d.quadSigma === 0;
}

/** The tracking config with defaults for anything an older daemon did not send. */
export function trackingOf(cfg: { tracking?: Partial<TrackingConfig> } | undefined): TrackingConfig {
  return { ...TRACKING_DEFAULTS, ...(cfg?.tracking ?? {}) };
}

// ---------- labels ----------

const MODE_LABEL: Record<string, string> = {
  tracked: 'Tracked',
  full: 'Full scan',
  fallback_full: 'Fallback full scan',
};

export function modeLabel(mode: TrackingMode | string | null | undefined): string {
  if (!mode) return 'Not running';
  return MODE_LABEL[mode] ?? mode;
}

const FALLBACK_LABEL: Record<string, string> = {
  disabled: 'Tag tracking is off',
  unsupported: 'Not available with the current detector settings',
  first_frame: 'First frame after a start',
  size_changed: 'The image size changed',
  time_gap: 'Too long a gap between frames',
  time_backwards: 'Frame timestamps went backwards',
  no_tracks: 'No tags were being followed',
  interval: 'Scheduled full scan',
  too_many_rois: 'Too many search windows',
  roi_area: 'Search windows covered too much of the frame',
  tag_lost: 'A followed tag was lost',
  not_provable: 'Could not confirm the same result as a full scan',
};

/** Why the most recent full scan ran, in words. `none` / null / "" -> null (nothing to say). */
export function fallbackLabel(reason: string | null | undefined): string | null {
  if (!reason || reason === 'none') return null;
  return FALLBACK_LABEL[reason] ?? reason;
}

const RESET_LABEL: Record<string, string> = {
  stream_start: 'Stream started',
  reconnect: 'Camera reconnected',
  mode_change: 'Video mode changed',
  controls: 'Camera controls changed',
  frame_gap: 'Frames were missing',
  clock_step: 'The clock jumped',
  calibration: 'Calibration changed',
  allowed_ids: 'Tag ID filter changed',
  detector_config: 'Detector settings changed',
  tracking_config: 'Tracking settings changed',
};

export function resetLabel(reason: string | null | undefined): string | null {
  if (!reason || reason === 'none') return null;
  return RESET_LABEL[reason] ?? reason;
}

// ---------- summaries ----------

/** `0.123` -> "12%" (no space, like the CPU load; `1.4` -> "140%"). */
export function fmtPct(fraction: number | null | undefined, digits = 0): string {
  if (fraction === null || fraction === undefined || !Number.isFinite(fraction)) return '—';
  return `${fmtNum(fraction * 100, digits)}%`;
}

export type TrackingSummary =
  | { kind: 'off' }
  | { kind: 'idle' }
  | { kind: 'tracking'; tags: number; pixels: number | null }
  | { kind: 'full' }
  | { kind: 'fallback' };

/**
 * One state for the whole last second (not the single latest frame, which flips between "tracked" and the
 * occasional full scan). null = the daemon does not report tracking.
 */
export function summarize(t: TrackingStatus | undefined): TrackingSummary | null {
  if (!t) return null;
  if (!t.enabled) return { kind: 'off' };
  const frac = t.trackedFraction ?? (t.mode ? (t.mode === 'tracked' ? 1 : 0) : null);
  if (frac === null) return { kind: 'idle' };
  if (frac >= 0.5) return { kind: 'tracking', tags: t.numTracks, pixels: t.meanPixelFraction ?? null };
  return t.mode === 'fallback_full' ? { kind: 'fallback' } : { kind: 'full' };
}

/** The Overview card line: "Tracking 3 tags · 12 % of frame". null = say nothing. */
export function summaryText(s: TrackingSummary | null): string | null {
  if (!s || s.kind === 'idle') return null;
  switch (s.kind) {
    case 'off':
      return 'Tracking off';
    case 'full':
      return 'Full scan';
    case 'fallback':
      return 'Full scan (fallback)';
    case 'tracking':
      return `Tracking ${s.tags} ${s.tags === 1 ? 'tag' : 'tags'}${s.pixels != null ? ` · ${fmtPct(s.pixels)} of frame` : ''}`;
  }
}
