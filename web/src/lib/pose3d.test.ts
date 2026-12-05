import { describe, expect, it } from 'vitest';
import type { PoseModel, TagObservation, Transform3d } from '../api/types';
import fixture from './__fixtures__/pose3d-frame.json';
import { distortProject, isAmbiguous, projectCameraPoint, projectTag, projectionRadius, rotationFromRpyDeg, tagToCamera, usableModel, type Pt } from './pose3d';

// Same model and points as daemon/tests/test_pose.cpp "camera model: distort_project golden values":
// every distortion term non-zero, so the TypeScript port and CameraModel::distort_project agree term by term.
const GOLDEN: PoseModel = {
  width: 1600,
  height: 1304,
  fx: 910.5,
  fy: 905.75,
  cx: 801.25,
  cy: 652.5,
  distCoeffs: [-0.21, 0.09, 0.0012, -0.0007, -0.018, 0.03, -0.01, 0.004, 0.0009, -0.0004, 0.0006, 0.0002, 0, 0],
  tagSizeM: 0.1651,
  maxAmbiguity: 0.2,
};

const pinhole: PoseModel = { ...GOLDEN, distCoeffs: Array(14).fill(0) };

function maxCornerError(a: Pt[], b: [number, number][]): number {
  // Best cyclic correspondence in either direction (a corner order is a convention).
  let best = Infinity;
  for (const rev of [false, true]) {
    const q = rev ? [...a].reverse() : a;
    for (let r = 0; r < 4; r++) {
      let worst = 0;
      for (let k = 0; k < 4; k++) {
        const p = q[(k + r) % 4]!;
        const g = b[k]!;
        worst = Math.max(worst, Math.hypot(p[0] - g[0], p[1] - g[1]));
      }
      best = Math.min(best, worst);
    }
  }
  return best;
}

describe('3D overlay projection', () => {
  it('distorts exactly like the daemon (golden values from CameraModel::distort_project)', () => {
    const cases: [number, number, number, number][] = [
      [0, 0, 801.25, 652.5],
      [0.3, -0.2, 1066.127906108, 477.062584082],
      [-0.55, 0.41, 345.651691834, 991.167118301],
      [0.82, 0.6, 1427.367360008, 1110.266567510],
    ];
    for (const [x, y, u, v] of cases) {
      const [pu, pv] = distortProject(GOLDEN, x, y);
      expect(pu).toBeCloseTo(u, 6);
      expect(pv).toBeCloseTo(v, 6);
    }
  });

  it('builds WPILib rotations as Rz(yaw)·Ry(pitch)·Rx(roll)', () => {
    const yaw90 = rotationFromRpyDeg(0, 0, 90);
    // +x turned 90 deg about +z (counter-clockwise seen from above) points along +y
    expect(yaw90[0][0]).toBeCloseTo(0, 12);
    expect(yaw90[1][0]).toBeCloseTo(1, 12);
    const R = rotationFromRpyDeg(10, -20, 30);
    const r = (a: number) => (a * Math.PI) / 180;
    const Rx = [[1, 0, 0], [0, Math.cos(r(10)), -Math.sin(r(10))], [0, Math.sin(r(10)), Math.cos(r(10))]];
    const Ry = [[Math.cos(r(-20)), 0, Math.sin(r(-20))], [0, 1, 0], [-Math.sin(r(-20)), 0, Math.cos(r(-20))]];
    const Rz = [[Math.cos(r(30)), -Math.sin(r(30)), 0], [Math.sin(r(30)), Math.cos(r(30)), 0], [0, 0, 1]];
    const mul = (A: number[][], B: number[][]) => A.map((row) => [0, 1, 2].map((j) => row.reduce((s, v, k) => s + v * B[k]![j]!, 0)));
    const want = mul(mul(Rz, Ry), Rx);
    for (let i = 0; i < 3; i++) for (let j = 0; j < 3; j++) expect(R[i]![j]).toBeCloseTo(want[i]![j]!, 12);
  });

  it('maps the WPILib camera frame onto the image: forward is the centre, left is left, up is up', () => {
    expect(projectCameraPoint(pinhole, [2, 0, 0])).toEqual([pinhole.cx, pinhole.cy]);
    const left = projectCameraPoint(pinhole, [2, 0.5, 0])!;
    const up = projectCameraPoint(pinhole, [2, 0, 0.5])!;
    expect(left[0]).toBeCloseTo(pinhole.cx - pinhole.fx * 0.25, 9);
    expect(up[1]).toBeCloseTo(pinhole.cy - pinhole.fy * 0.25, 9);
    expect(projectCameraPoint(pinhole, [-1, 0, 0])).toBeNull(); // behind the camera
    expect(projectCameraPoint(pinhole, [0, 1, 0])).toBeNull();
  });

  it('a tag facing the camera: square base around the centre, cube toward the camera (bigger), x axis toward the viewer', () => {
    // Tag 2 m straight ahead, facing the camera: its +x (out of the face) points back at the camera (yaw 180).
    const t: Transform3d = { x: 2, y: 0, z: 0, rollDeg: 0, pitchDeg: 0, yawDeg: 180 };
    const p = projectTag(pinhole, t);
    expect(p.base).not.toBeNull();
    const xs = p.base!.map((c) => c[0]);
    const width = Math.max(...xs) - Math.min(...xs);
    expect(width).toBeCloseTo((pinhole.fx * pinhole.tagSizeM) / 2, 6);
    // the top face is nearer: projected larger than the base
    const top = tagToCamera(t, [pinhole.tagSizeM, pinhole.tagSizeM / 2, 0]);
    expect(top[0]).toBeCloseTo(2 - pinhole.tagSizeM, 9);
    expect(p.cube).toHaveLength(12);
    // the viewer's right (+y of the tag) is the image's right; up (+z) is up
    const yEnd = p.axes.y[0]!.at(-1)!;
    const zEnd = p.axes.z[0]!.at(-1)!;
    expect(yEnd[0]).toBeGreaterThan(pinhole.cx);
    expect(zEnd[1]).toBeLessThan(pinhole.cy);
    // x points straight at the camera: stays on the centre
    const xEnd = p.axes.x[0]!.at(-1)!;
    expect(xEnd[0]).toBeCloseTo(pinhole.cx, 6);
    expect(xEnd[1]).toBeCloseTo(pinhole.cy, 6);
  });

  it('drops the parts behind the camera instead of drawing them mirrored', () => {
    // Tag right next to the camera, half of the cube behind the image plane.
    const t: Transform3d = { x: 0.05, y: 0, z: 0, rollDeg: 0, pitchDeg: 0, yawDeg: 180 };
    const p = projectTag(pinhole, t);
    for (const line of [...p.cube, ...p.axes.x]) for (const [u, v] of line) expect(Number.isFinite(u) && Number.isFinite(v)).toBe(true);
    expect(p.cube.length).toBeLessThan(12);
  });

  it('never trusts the distortion polynomial past its fold', () => {
    // Strong barrel distortion folds at r ~ 1.29 (d/dr r(1 + k1 r²) = 0): points beyond are not drawn.
    const fold: PoseModel = { ...pinhole, distCoeffs: [-0.2, 0, 0, 0, 0], width: 4000, height: 4000, cx: 2000, cy: 2000, fx: 900, fy: 900 };
    const r = projectionRadius(fold);
    expect(r).toBeLessThan(1.3);
    expect(r).toBeGreaterThan(1.2);
    expect(projectCameraPoint(fold, [1, 1.5, 0], r)).toBeNull();
    expect(projectionRadius(GOLDEN)).toBeGreaterThan(Math.hypot(801.25 / 910.5, 652.5 / 905.75));
  });

  it("matches the daemon's detected corners on a real frame (synthetic camera with lens distortion, calibrated)", () => {
    const m = fixture.poseModel as PoseModel;
    const tags = fixture.frame.tags as unknown as TagObservation[];
    expect(usableModel(m, fixture.frame.width, fixture.frame.height)).toBe(true);
    expect(tags.filter((t) => t.cameraToTag).length).toBeGreaterThanOrEqual(5);
    for (const t of tags) {
      if (!t.cameraToTag) continue;
      const p = projectTag(m, t.cameraToTag);
      expect(p.base).not.toBeNull();
      // The cube's base is the tag square: it lands on the corners the detector found (the pose
      // solver's reprojection error, a fraction of a pixel), ambiguous or not.
      expect(maxCornerError(p.base!, t.corners), `tag ${t.id}`).toBeLessThan(0.5);
    }
    expect(tags.some((t) => isAmbiguous(t.ambiguity, m))).toBe(true);
    expect(tags.some((t) => t.cameraToTag && !isAmbiguous(t.ambiguity, m))).toBe(true);
  });

  it('uses a model only for the mode it was calibrated for', () => {
    expect(usableModel(GOLDEN, 1600, 1304)).toBe(true);
    expect(usableModel(GOLDEN, 1280, 720)).toBe(false);
    expect(usableModel(null, 1600, 1304)).toBe(false);
    expect(usableModel(undefined, 1600, 1304)).toBe(false);
    expect(usableModel({ ...GOLDEN, tagSizeM: 0 }, 1600, 1304)).toBe(false);
    expect(isAmbiguous(null, GOLDEN)).toBe(false);
    expect(isAmbiguous(0.5, GOLDEN)).toBe(true);
    expect(isAmbiguous(0.1, GOLDEN)).toBe(false);
  });
});
