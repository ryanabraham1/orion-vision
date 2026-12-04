import { describe, expect, it } from 'vitest';
import type { CalibrationSession } from '../api/types';
import { calibrationStep, canSolve, coveragePercent, defaultBoard, rmsQuality, sessionPhase, usableViews, validateBoard } from './calibration';

function session(over: Partial<CalibrationSession> = {}): CalibrationSession {
  return {
    camera: 'c',
    active: true,
    board: defaultBoard('charuco'),
    mode: { width: 1600, height: 1200, fps: 60, format: 'MJPG' },
    state: 'collecting',
    autoCapture: true,
    captures: [],
    coverage: { cols: 2, rows: 2, cells: [0, 0, 0, 0] },
    live: null,
    result: null,
    error: null,
    ...over,
  };
}
const caps = (n: number, rejected = 0): CalibrationSession['captures'] => Array.from({ length: n }, (_, i) => ({ id: i + 1, corners: 70, reprojErrorPx: 0.2, rejected: i < rejected }));

describe('calibration state machine', () => {
  it('maps session state to wizard step', () => {
    expect(calibrationStep(undefined)).toBe(1);
    expect(calibrationStep(null)).toBe(1);
    expect(calibrationStep(session({ active: false }))).toBe(1);
    expect(calibrationStep(session({ state: 'collecting' }))).toBe(2);
    expect(calibrationStep(session({ state: 'solving' }))).toBe(3);
    expect(calibrationStep(session({ state: 'failed', error: 'x' }))).toBe(3);
    expect(calibrationStep(session({ state: 'solved' }))).toBe(4);
  });

  it('phase is idle without an active session', () => {
    expect(sessionPhase(undefined)).toBe('idle');
    expect(sessionPhase(session({ active: false, state: 'solved' }))).toBe('idle');
    expect(sessionPhase(session({ state: 'solving' }))).toBe('solving');
  });

  it('can only solve while collecting with at least 5 usable views', () => {
    expect(canSolve(session({ captures: caps(4) }))).toBe(false);
    expect(canSolve(session({ captures: caps(5) }))).toBe(true);
    expect(canSolve(session({ captures: caps(6, 2) }))).toBe(false); // only 4 usable
    expect(usableViews(session({ captures: caps(6, 2) }))).toBe(4);
    expect(canSolve(session({ captures: caps(8), state: 'solving' }))).toBe(false);
    expect(canSolve(undefined)).toBe(false);
  });

  it('computes coverage as the share of cells with two or more corners', () => {
    expect(coveragePercent(undefined)).toBe(0);
    expect(coveragePercent({ cols: 2, rows: 2, cells: [1, 0.5, 0.1, 0] })).toBe(50);
    expect(coveragePercent({ cols: 2, rows: 2, cells: [1, 1, 1, 1] })).toBe(100);
  });

  it('validates boards', () => {
    expect(validateBoard(defaultBoard('charuco'))).toEqual({});
    expect(validateBoard(defaultBoard('chessboard'))).toEqual({});
    expect(validateBoard({ ...(defaultBoard('charuco') as { type: 'charuco' } & Record<string, unknown>), markerLengthMm: 25 } as never)).toHaveProperty('markerLengthMm');
    expect(validateBoard({ type: 'chessboard', innerCornersX: 2, innerCornersY: 6, squareLengthMm: 0 })).toHaveProperty('innerCornersX');
  });

  it('grades the RMS error', () => {
    expect(rmsQuality(0.3).tone).toBe('ok');
    expect(rmsQuality(0.8).tone).toBe('warn');
    expect(rmsQuality(1.4).tone).toBe('bad');
  });
});
