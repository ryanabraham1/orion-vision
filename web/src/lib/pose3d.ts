import type { PoseModel, Transform3d } from '../api/types';

/**
 * 3D tag overlay geometry: project the daemon's per-tag pose (TagObservation.cameraToTag) into the
 * image with exactly the daemon's camera model (daemon/src/pose/camera_model.cpp `distort_project`:
 * pinhole + OpenCV radial / tangential / thin-prism distortion, tilt not applied).
 *
 * Frames (daemon/src/pose/geometry.h): cameraToTag is the tag's pose in the WPILib camera frame
 * (+x forward, +y left, +z up) with the WPILib tag frame (+x out of the visible face, +y the right of
 * a viewer facing the tag, +z up). Rotation3d(roll, pitch, yaw) = Rz(yaw) · Ry(pitch) · Rx(roll).
 */

export type Vec3 = [number, number, number];
export type Mat3 = [Vec3, Vec3, Vec3];
export type Pt = [number, number];

const DEG = Math.PI / 180;

export function rotationFromRpyDeg(rollDeg: number, pitchDeg: number, yawDeg: number): Mat3 {
  const r = rollDeg * DEG;
  const p = pitchDeg * DEG;
  const y = yawDeg * DEG;
  const cr = Math.cos(r);
  const sr = Math.sin(r);
  const cp = Math.cos(p);
  const sp = Math.sin(p);
  const cy = Math.cos(y);
  const sy = Math.sin(y);
  return [
    [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
    [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
    [-sp, cp * sr, cp * cr],
  ];
}

/** A point given in the tag frame (WPILib), in the camera frame (WPILib). */
export function tagToCamera(t: Transform3d, p: Vec3, R: Mat3 = rotationFromRpyDeg(t.rollDeg, t.pitchDeg, t.yawDeg)): Vec3 {
  return [
    R[0][0] * p[0] + R[0][1] * p[1] + R[0][2] * p[2] + t.x,
    R[1][0] * p[0] + R[1][1] * p[1] + R[1][2] * p[2] + t.y,
    R[2][0] * p[0] + R[2][1] * p[1] + R[2][2] * p[2] + t.z,
  ];
}

/** Undistorted normalized image coordinates -> distorted pixel (port of CameraModel::distort_project). */
export function distortProject(m: PoseModel, x: number, y: number): Pt {
  const d = m.distCoeffs;
  const k = (i: number): number => {
    const v = d[i];
    return v !== undefined && Number.isFinite(v) ? v : 0;
  };
  const k1 = k(0), k2 = k(1), p1 = k(2), p2 = k(3), k3 = k(4), k4 = k(5), k5 = k(6), k6 = k(7);
  const s1 = k(8), s2 = k(9), s3 = k(10), s4 = k(11);
  const r2 = x * x + y * y;
  const r4 = r2 * r2;
  const r6 = r4 * r2;
  const radial = (1 + k1 * r2 + k2 * r4 + k3 * r6) / (1 + k4 * r2 + k5 * r4 + k6 * r6);
  const xd = x * radial + 2 * p1 * x * y + p2 * (r2 + 2 * x * x) + s1 * r2 + s2 * r4;
  const yd = y * radial + p1 * (r2 + 2 * y * y) + 2 * p2 * x * y + s3 * r2 + s4 * r4;
  return [m.fx * xd + m.cx, m.fy * yd + m.cy];
}

/**
 * Largest normalized radius at which the projection is trusted: a little beyond the image corners,
 * and never past the radius where the radial polynomial folds back (r · radial(r) stops growing),
 * beyond which a point far outside the view would be drawn somewhere inside it.
 */
export function projectionRadius(m: PoseModel): number {
  let rImg = 0;
  const corners: Pt[] = [
    [0, 0],
    [m.width, 0],
    [0, m.height],
    [m.width, m.height],
  ];
  for (const [u, v] of corners)
    rImg = Math.max(rImg, Math.hypot((u - m.cx) / m.fx, (v - m.cy) / m.fy));
  const limit = 1.5 * rImg;
  let prev = 0;
  for (let r = 0.01; r <= limit; r += 0.01) {
    const [u] = distortProject(m, r, 0);
    const [, v] = distortProject(m, 0, r);
    const rd = Math.min((u - m.cx) / m.fx, (v - m.cy) / m.fy); // tangential / prism terms are tiny here
    if (!(rd > prev)) return Math.max(0.01, r - 0.01);
    prev = rd;
  }
  return limit;
}

/** Camera-frame (WPILib) point -> pixel, or null behind the camera / outside the trusted radius. */
export function projectCameraPoint(m: PoseModel, p: Vec3, rMax = Infinity): Pt | null {
  // WPILib camera -> OpenCV optical frame: x right = -y, y down = -z, z forward = x.
  const zc = p[0];
  if (!(zc > 1e-3)) return null;
  const xn = -p[1] / zc;
  const yn = -p[2] / zc;
  if (!Number.isFinite(xn) || !Number.isFinite(yn) || Math.hypot(xn, yn) > rMax) return null;
  return distortProject(m, xn, yn);
}

/**
 * A 3D segment as image polylines: sampled so straight edges bend with the lens like the image
 * does; split where it leaves the trusted region (behind the camera, far outside the view).
 */
export function projectSegment(m: PoseModel, a: Vec3, b: Vec3, rMax: number, steps = 8): Pt[][] {
  const out: Pt[][] = [];
  let cur: Pt[] = [];
  for (let i = 0; i <= steps; i++) {
    const s = i / steps;
    const q = projectCameraPoint(m, [a[0] + (b[0] - a[0]) * s, a[1] + (b[1] - a[1]) * s, a[2] + (b[2] - a[2]) * s], rMax);
    if (q) cur.push(q);
    else if (cur.length) {
      if (cur.length > 1) out.push(cur);
      cur = [];
    }
  }
  if (cur.length > 1) out.push(cur);
  return out;
}

export type TagProjection = {
  /** The 4 corners of the tag square (tag plane), or null if one is not projectable. Same cycle as the base edges. */
  base: Pt[] | null;
  /** The cube: base square on the tag plane, extruded toward the camera by the tag size. */
  cube: Pt[][];
  /** Axes at the tag centre, half the tag size long: x out of the face, y to the viewer's right, z up (WPILib tag frame). */
  axes: { x: Pt[][]; y: Pt[][]; z: Pt[][] };
};

export function projectTag(m: PoseModel, cameraToTag: Transform3d, rMax = projectionRadius(m)): TagProjection {
  const s = m.tagSizeM;
  const h = s / 2;
  const R = rotationFromRpyDeg(cameraToTag.rollDeg, cameraToTag.pitchDeg, cameraToTag.yawDeg);
  const cam = (p: Vec3) => tagToCamera(cameraToTag, p, R);
  type Quad = [Vec3, Vec3, Vec3, Vec3];
  const square = (x: number): Quad => [cam([x, -h, -h]), cam([x, h, -h]), cam([x, h, h]), cam([x, -h, h])];
  const b = square(0);
  const t = square(s);
  const cube: Pt[][] = [];
  for (const [i, j] of [
    [0, 1],
    [1, 2],
    [2, 3],
    [3, 0],
  ] as const) {
    cube.push(...projectSegment(m, b[i], b[j], rMax), ...projectSegment(m, t[i], t[j], rMax), ...projectSegment(m, b[i], t[i], rMax, 4));
  }
  const o = cam([0, 0, 0]);
  const L = h;
  const base = b.map((p) => projectCameraPoint(m, p, rMax));
  return {
    base: base.every((p): p is Pt => p !== null) ? base : null,
    cube,
    axes: {
      x: projectSegment(m, o, cam([L, 0, 0]), rMax, 4),
      y: projectSegment(m, o, cam([0, L, 0]), rMax, 4),
      z: projectSegment(m, o, cam([0, 0, L]), rMax, 4),
    },
  };
}

/** The model applies to this frame (same mode) and is complete. */
export function usableModel(m: PoseModel | null | undefined, width: number, height: number): m is PoseModel {
  return (
    !!m &&
    m.width === width &&
    m.height === height &&
    [m.fx, m.fy, m.cx, m.cy, m.tagSizeM].every(Number.isFinite) &&
    m.fx > 0 &&
    m.fy > 0 &&
    m.tagSizeM > 0 &&
    Array.isArray(m.distCoeffs)
  );
}

/** Drawn dimmed and dashed: the daemon flags single-tag poses above maxAmbiguity as unreliable (the mirror solution fits almost as well). */
export function isAmbiguous(ambiguity: number | null | undefined, m: PoseModel): boolean {
  return typeof ambiguity === 'number' && Number.isFinite(ambiguity) && ambiguity > (Number.isFinite(m.maxAmbiguity) ? m.maxAmbiguity : 0.2);
}
