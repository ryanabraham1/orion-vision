import type { CalibrationBoard, CalibrationSession } from '../api/types';

export const MIN_VIEWS = 5;
export const TARGET_VIEWS = 25;
/** Share of the picture (in %) the board should have covered. */
export const COVERAGE_TARGET = 85;

export type Step = 1 | 2 | 3 | 4;

/** Which of the four wizard steps is current: choose board, capture, solve, review. */
export function calibrationStep(s: CalibrationSession | null | undefined): Step {
  if (!s || !s.active) return 1;
  switch (s.state) {
    case 'collecting':
      return 2;
    case 'solving':
    case 'failed':
      return 3;
    case 'solved':
      return 4;
  }
}

export type SessionPhase = 'idle' | 'collecting' | 'solving' | 'solved' | 'failed';
export function sessionPhase(s: CalibrationSession | null | undefined): SessionPhase {
  return !s || !s.active ? 'idle' : s.state;
}

export function usableViews(s: CalibrationSession): number {
  return s.captures.filter((c) => !c.rejected).length;
}

export function canSolve(s: CalibrationSession | null | undefined): boolean {
  return !!s && s.active && s.state === 'collecting' && usableViews(s) >= MIN_VIEWS;
}

/** Share of grid cells that have at least two board corners in them. */
export function coveragePercent(cov: CalibrationSession['coverage'] | undefined): number {
  if (!cov || cov.cells.length === 0) return 0;
  const covered = cov.cells.filter((v) => v >= 0.34).length;
  return Math.round((covered / cov.cells.length) * 100);
}

export function defaultBoard(type: CalibrationBoard['type']): CalibrationBoard {
  return type === 'charuco'
    ? { type: 'charuco', squaresX: 8, squaresY: 11, squareLengthMm: 20, markerLengthMm: 15, dictionary: 'DICT_5X5_100', legacyPattern: false }
    : { type: 'chessboard', innerCornersX: 9, innerCornersY: 6, squareLengthMm: 25 };
}

export function describeBoard(b: CalibrationBoard): string {
  return b.type === 'charuco'
    ? `ChArUco board, ${b.squaresX} × ${b.squaresY} squares, ${b.squareLengthMm} mm`
    : `Chessboard, ${b.innerCornersX} × ${b.innerCornersY} inner corners, ${b.squareLengthMm} mm`;
}

/** Field-level problems with a board definition (empty object = valid). */
export function validateBoard(b: CalibrationBoard): Record<string, string> {
  const e: Record<string, string> = {};
  if (b.type === 'charuco') {
    if (!Number.isInteger(b.squaresX) || b.squaresX < 3) e.squaresX = 'At least 3';
    if (!Number.isInteger(b.squaresY) || b.squaresY < 3) e.squaresY = 'At least 3';
    if (!(b.squareLengthMm > 0)) e.squareLengthMm = 'Must be above 0';
    if (!(b.markerLengthMm > 0)) e.markerLengthMm = 'Must be above 0';
    else if (b.markerLengthMm >= b.squareLengthMm) e.markerLengthMm = 'Must be smaller than the square';
  } else {
    if (!Number.isInteger(b.innerCornersX) || b.innerCornersX < 3) e.innerCornersX = 'At least 3';
    if (!Number.isInteger(b.innerCornersY) || b.innerCornersY < 3) e.innerCornersY = 'At least 3';
    if (!(b.squareLengthMm > 0)) e.squareLengthMm = 'Must be above 0';
  }
  return e;
}

export function rmsQuality(rms: number): { tone: 'ok' | 'warn' | 'bad'; label: string } {
  if (rms < 0.5) return { tone: 'ok', label: 'Good' };
  if (rms < 1.0) return { tone: 'warn', label: 'Acceptable' };
  return { tone: 'bad', label: 'Poor, capture again' };
}
