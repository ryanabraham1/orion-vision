#!/usr/bin/env python3
"""Tests for tools/orion-mount-calib against synthetic data with known ground truth (no camera needed).

1. Corner order: tags rendered from the real AprilTag code table (detector/third_party/apriltag/
   tag36h11.c, the same bits oriond's synthetic scene draws) are detected with OpenCV's aruco and
   the corners must come back in AprilTag order, at any in-plane rotation.
2. Solver: two cameras with known mounts ride a known trajectory on the 2026 field; the field tags
   are projected through a distorted camera model with 0.5 px noise, the robot log has gyro drift
   and odometry with a 3 % scale error. Each mount must come back within 1 cm / 0.3°.
3. Observability: a drive without rotation must warn that x / y are not constrained; a spin in
   place without a log (yaw held with --fix) must recover x / y.
4. End to end: rendered MJPEG frames in an MKV + frames.csv + sidecar + .wpilog, through the CLI.

    python tools/tests/test_orion_mount_calib.py      (needs numpy, scipy, opencv-python)
"""
from __future__ import annotations

import importlib.machinery
import importlib.util
import json
import math
import os
import re
import shutil
import struct
import subprocess
import sys
import tempfile

import cv2
import numpy as np

HERE = os.path.dirname(os.path.abspath(__file__))
ROOT = os.path.abspath(os.path.join(HERE, "..", ".."))
TOOL = os.path.join(HERE, "..", "orion-mount-calib")
loader = importlib.machinery.SourceFileLoader("orion_mount_calib", TOOL)
spec = importlib.util.spec_from_loader("orion_mount_calib", loader)
mc = importlib.util.module_from_spec(spec)
sys.modules["orion_mount_calib"] = mc   # dataclasses look their module up
loader.exec_module(mc)

FAILS = []


def check(cond, msg):
    print(("ok   " if cond else "FAIL ") + msg)
    if not cond:
        FAILS.append(msg)


# ---------------------------------------------------------------------------------------------
# Tag images from the AprilTag code table
# ---------------------------------------------------------------------------------------------
def tag36h11_table():
    src = open(os.path.join(ROOT, "detector", "third_party", "apriltag", "tag36h11.c")).read()
    codes = [int(c, 16) for c in re.findall(r"0x([0-9a-fA-F]+)UL", src)]
    bx = {int(i): int(v) for i, v in re.findall(r"bit_x\[(\d+)\] = (\d+);", src)}
    by = {int(i): int(v) for i, v in re.findall(r"bit_y\[(\d+)\] = (\d+);", src)}
    return codes, bx, by


TABLE = tag36h11_table()


def tag_texture(tag_id, px_per_cell=16):
    """10x10-cell image (1-cell white quiet zone around the 8x8 black-bordered tag), as printed."""
    codes, bx, by = TABLE
    g = np.zeros((8, 8), np.uint8)
    for i in range(36):
        if (codes[tag_id] >> (35 - i)) & 1:
            g[by[i], bx[i]] = 255
    big = np.full((10, 10), 255, np.uint8)
    big[1:9, 1:9] = g
    return cv2.resize(big, (10 * px_per_cell, 10 * px_per_cell), interpolation=cv2.INTER_NEAREST)


def test_corner_order():
    det = mc.make_detector("tag36h11")
    for tid in (0, 5, 17, 31):
        tex = tag_texture(tid, 30)                     # 300x300, black square from 30 to 270
        img = cv2.copyMakeBorder(tex, 60, 60, 60, 60, cv2.BORDER_CONSTANT, value=255)
        s0, s1 = 60 + 30 - 0.5, 60 + 270 - 0.5        # pixel-centre convention
        want = np.array([[s0, s1], [s1, s1], [s1, s0], [s0, s0]])   # BL, BR, TR, TL as printed
        ctr = np.array([(img.shape[1] - 1) / 2, (img.shape[0] - 1) / 2])
        for rot in range(4):
            im = img
            w = want.copy()
            for _ in range(rot):    # rotate the image 90° counter-clockwise: (x, y) -> (y, W-1-x)
                im = cv2.rotate(im, cv2.ROTATE_90_COUNTERCLOCKWISE)
                w = np.stack([w[:, 1], 2 * ctr[0] - w[:, 0]], 1)
            got = mc.detect_tags(im, det, 10)
            ok = len(got) == 1 and got[0][0] == tid and np.abs(got[0][1] - w).max() < 1.5
            check(ok, f"tag {tid} rotated {90 * rot}°: id and AprilTag corner order"
                      + ("" if ok else f" got {got and got[0][1].round(1).tolist()} want {w.tolist()}"))


# ---------------------------------------------------------------------------------------------
# Synthetic world
# ---------------------------------------------------------------------------------------------
LAYOUT = mc.load_field("2026-rebuilt-welded")
TAG = 0.1651


def make_cam(name, w=1600, h=1200, f=1100.0, dist=(-0.08, 0.03, 0.0005, -0.0003, 0.0)):
    K = np.array([[f, 0, w / 2 - 3.5], [0, f * 1.001, h / 2 + 2.25], [0, 0, 1]])
    return mc.Camera(name, name, K, np.array(dist, float), w, h, TAG)


def field_cam(robot, mount):
    x, y, th = robot
    R_fr = mc.rot_z(th)
    R_fc = R_fr @ mc.rot_rpy(*mount[3:])
    t_fc = np.array([x, y, 0.0]) + R_fr @ np.array(mount[:3])
    return R_fc, t_fc


def visible_tags(cam, R_fc, t_fc, max_dist=6.5, min_side=18.0):
    R_f_cv = R_fc @ mc.CV_TO_WPI_CAM
    out = []
    for tid, (R_t, t_t) in LAYOUT.items():
        d = t_fc - t_t
        dist = np.linalg.norm(d)
        if dist > max_dist or R_t[:, 0] @ d < math.cos(math.radians(70)) * dist:
            continue
        P = mc.tag_corners_field(LAYOUT, tid, TAG)
        pc = (R_f_cv.T @ (P - t_fc).T).T
        if np.any(pc[:, 2] < 0.3) or np.any(np.abs(pc[:, :2] / pc[:, 2:3]) > 1.2):
            continue
        px = cam.project(pc)
        if np.any(px < 8) or np.any(px[:, 0] > cam.width - 8) or np.any(px[:, 1] > cam.height - 8):
            continue
        if min(np.linalg.norm(px[k] - px[(k + 1) % 4]) for k in range(4)) < min_side:
            continue
        out.append((tid, px, pc))
    return out


def traj_drive(t):
    """Loop through the field, turning continuously (swerve)."""
    x = 8.27 + 4.6 * math.sin(0.21 * t)
    y = 4.03 + 2.3 * math.sin(0.37 * t + 0.4)
    th = 0.9 * math.sin(0.23 * t) + 0.35 * t
    return x, y, th


def traj_straight(t):
    """Back and forth without turning (yaw constant)."""
    return 8.27 + 4.5 * math.sin(0.25 * t), 4.03 + 1.6 * math.sin(0.17 * t), 0.0


def traj_spin(t):
    return 3.2 + 0.004 * math.sin(3 * t), 4.03 + 0.004 * math.cos(2 * t), 0.7 * t


def simulate(traj, cams, mounts, T=30.0, fps=30.0, noise_px=0.5, seed=7, log=True, odo_scale=1.03,
             gyro_drift_deg_s=0.01, server_offset=1_700_000_000_000):
    rng = np.random.default_rng(seed)
    frames = []
    truth = []
    t0_mono = 1_000_000_000
    for ci, (cam, m) in enumerate(zip(cams, mounts)):
        phase = 0.013 * ci
        k = 0
        while True:
            t = phase + k / fps + rng.uniform(-0.002, 0.002)
            if t > T:
                break
            k += 1
            R_fc, t_fc = field_cam(traj(t), m)
            vis = visible_tags(cam, R_fc, t_fc)
            if not vis:
                continue
            tags = [(tid, px + rng.normal(0, noise_px, px.shape)) for tid, px, _ in vis]
            mono = t0_mono + int(round(t * 1e6))
            frames.append(mc.Frame(ci, mono, mono + server_offset, tags, k))
            truth.append((ci, t, vis))
    heading = pose = None
    if log:
        ts = np.arange(0, T + 0.5, 0.01)
        true = np.array([traj(t) for t in ts])
        yaw_true = np.unwrap(true[:, 2])
        gyro = yaw_true + math.radians(gyro_drift_deg_s) * ts + rng.normal(0, math.radians(0.02), ts.size)
        # odometry: integrate the true body-frame velocity with a scale error, rotated by the gyro
        odo = np.zeros((ts.size, 2))
        odo[0] = true[0, :2] + [0.4, -0.3]          # the odometry origin is off too
        for i in range(1, ts.size):
            dw = true[i, :2] - true[i - 1, :2]
            body = mc.rot_z(-yaw_true[i - 1])[:2, :2] @ dw
            odo[i] = odo[i - 1] + mc.rot_z(gyro[i - 1])[:2, :2] @ (body * odo_scale)
        rate = np.gradient(gyro, ts)
        tus = (t0_mono + ts * 1e6).astype(np.int64) + server_offset
        heading = mc.Signal(tus, np.stack([gyro, rate], 1), angle_cols=(0,))
        vel = np.gradient(odo, ts, axis=0)
        pose = mc.Signal(tus, np.column_stack([odo, gyro, vel]), angle_cols=(2,))
        series = (ts, tus, gyro, rate, odo, vel)
    else:
        series = None
    return frames, heading, pose, truth, series


def mount_err(rep_cam, m):
    r = rep_cam["robotToCamera"]
    dt = math.dist([r["x"], r["y"], r["z"]], m[:3])
    da = max(abs(r["rollDeg"] - math.degrees(m[3])), abs(r["pitchDeg"] - math.degrees(m[4])),
             abs(((r["yawDeg"] - math.degrees(m[5])) + 180) % 360 - 180))
    return dt, da


MOUNTS = [
    [0.305, 0.112, 0.468, math.radians(1.2), math.radians(-17.0), math.radians(6.0)],      # front, tilted up
    [-0.262, 0.281, 0.612, math.radians(-2.1), math.radians(-24.0), math.radians(158.0)],  # back-left
]


def fresh_cams(init=None):
    cams = [make_cam("front"), make_cam("back", w=1280, h=960, f=900.0)]
    for c, m in zip(cams, init or [[0.25, 0.05, 0.5, 0, math.radians(-10), math.radians(0)],
                                   [-0.2, 0.2, 0.55, 0, math.radians(-20), math.radians(170)]]):
        c.init = list(m)
        c.init_source = "tape measure"
    return cams


def test_drive():
    cams = fresh_cams()
    frames, heading, pose, _, _ = simulate(traj_drive, cams, MOUNTS)
    print(f"     drive: {len(frames)} frames, {sum(len(f.tags) for f in frames)} tag views")
    rep = mc.calibrate(cams, LAYOUT, frames, mc.Options(), heading, pose)
    mc.print_report(rep)
    for rc, m in zip(rep["cameras"], MOUNTS):
        dt, da = mount_err(rc, m)
        check(dt < 0.01 and da < 0.3, f"drive + log, {rc['name']}: mount within 1 cm / 0.3° "
                                      f"(off by {dt * 100:.2f} cm, {da:.3f}°)")
        check(not rc["warnings"], f"drive + log, {rc['name']}: no warnings {rc['warnings']}")
        s = rc["sigma"]
        check(max(s["x"], s["y"], s["z"]) < 0.01 and max(s["rollDeg"], s["pitchDeg"], s["yawDeg"]) < 0.5,
              f"drive + log, {rc['name']}: reported uncertainty is small ({s})")
        check(rc["reprojectionPx"]["rms"] < 1.0, f"drive + log, {rc['name']}: reprojection RMS "
                                                 f"{rc['reprojectionPx']['rms']:.2f} px")
    # gyro only (no odometry): the gyro says how far the robot turned but not about which point, so
    # nothing ties the robot centre down: x, y and yaw must be reported as not observed
    cams = fresh_cams()
    rep = mc.calibrate(cams, LAYOUT, frames, mc.Options(odometry=False), heading, None)
    for rc, m in zip(rep["cameras"], MOUNTS):
        w = " | ".join(rc["warnings"])
        check(all(f"{a} NOT OBSERVED" in w for a in ("x", "y", "yaw")) and "no odometry" in w,
              f"drive + gyro only, {rc['name']}: x / y / yaw reported NOT OBSERVED")
        r = rc["robotToCamera"]
        check(abs(r["z"] - m[2]) < 0.005 and abs(r["pitchDeg"] - math.degrees(m[4])) < 0.1,
              f"drive + gyro only, {rc['name']}: z / pitch still exact")


def test_no_rotation():
    cams = fresh_cams()
    frames, heading, pose, _, _ = simulate(traj_straight, cams, MOUNTS, T=20.0)
    rep = mc.calibrate(cams, LAYOUT, frames, mc.Options(), heading, pose)
    for rc, m in zip(rep["cameras"], MOUNTS):
        w = " | ".join(rc["warnings"])
        check(re.search(r"\bx (NOT OBSERVED|poorly)", w) and re.search(r"\by (NOT OBSERVED|poorly)", w),
              f"no rotation, {rc['name']}: x and y flagged ({w[:160]}...)")
        r = rc["robotToCamera"]
        check(abs(r["z"] - m[2]) < 0.01 and abs(r["pitchDeg"] - math.degrees(m[4])) < 0.3
              and abs(r["rollDeg"] - math.degrees(m[3])) < 0.3,
              f"no rotation, {rc['name']}: z / roll / pitch still recovered from vision + flat floor")
        check(abs(((r["yawDeg"] - math.degrees(m[5])) + 180) % 360 - 180) < 0.5,
              f"no rotation, {rc['name']}: yaw recovered from odometry translation")


def test_spin():
    cams = fresh_cams()
    frames, _, _, _, _ = simulate(traj_spin, cams, MOUNTS, T=12.0, log=False)
    # without a log the robot's forward direction is unknown in a pure spin: hold yaw at a known value
    init = [list(MOUNTS[0][:5]) + [MOUNTS[0][5]], list(MOUNTS[1][:5]) + [MOUNTS[1][5]]]
    for c, m in zip(cams, init):
        c.init = [0.0, 0.0, 0.5, 0.0, math.radians(-15), m[5]]
    rep = mc.calibrate(cams, LAYOUT, frames, mc.Options(spin=True, fix=("yaw",)), init_given=[True, True])
    for rc, m in zip(rep["cameras"], MOUNTS):
        dt, da = mount_err(rc, m)
        check(dt < 0.01 and da < 0.3, f"spin in place (no log, yaw fixed), {rc['name']}: within 1 cm / 0.3° "
                                      f"(off {dt * 100:.2f} cm, {da:.3f}°)")
    cams = fresh_cams()
    rep = mc.calibrate(cams, LAYOUT, frames, mc.Options(spin=True))
    for rc in rep["cameras"]:
        check(any(w.startswith("yaw") for w in rc["warnings"]),
              f"spin in place without heading, {rc['name']}: yaw flagged as unobservable")
    # without --spin and without a log nothing ties the poses: x, y, yaw not observed
    rep = mc.calibrate(fresh_cams(), LAYOUT, frames, mc.Options())
    w = " | ".join(rep["cameras"][0]["warnings"])
    check("x NOT OBSERVED" in w and "yaw NOT OBSERVED" in w, "vision only: x / yaw reported NOT OBSERVED")


# ---------------------------------------------------------------------------------------------
# End to end through files
# ---------------------------------------------------------------------------------------------
def render(cam, R_fc, t_fc, rng):
    img = np.full((cam.height, cam.width), 110, np.float32)
    img += rng.normal(0, 3, img.shape).astype(np.float32)
    R_f_cv = R_fc @ mc.CV_TO_WPI_CAM
    ppc = 16
    cell = TAG / 8
    # texture px (u, v) -> tag OpenCV frame: x = (u + 0.5) / ppc * cell - 5 cell
    A = np.array([[cell / ppc, 0, cell / ppc * 0.5 - 5 * cell], [0, cell / ppc, cell / ppc * 0.5 - 5 * cell], [0, 0, 1]])
    for tid, _, _ in visible_tags(cam, R_fc, t_fc, min_side=22):
        R_t, t_t = LAYOUT[tid]
        R = R_f_cv.T @ R_t @ mc.CV_TO_WPI_TAG
        t = R_f_cv.T @ (t_t - t_fc)
        H = cam.K @ np.column_stack([R[:, 0], R[:, 1], t]) @ A
        tex = tag_texture(tid, ppc).astype(np.float32) * 0.8 + 20
        warped = cv2.warpPerspective(tex, H, (cam.width, cam.height), flags=cv2.INTER_LINEAR)
        mask = cv2.warpPerspective(np.ones_like(tex), H, (cam.width, cam.height), flags=cv2.INTER_LINEAR)
        img = img * (1 - mask) + warped
    img = cv2.GaussianBlur(img, (3, 3), 0.6)
    return np.clip(img, 0, 255).astype(np.uint8)


def write_wpilog(path, entries):
    """Minimal WPILOG v1.0 writer: entries = {name: (type, [(ts_us, bytes)])}."""
    out = bytearray(b"WPILOG" + struct.pack("<HI", 0x0100, 0))

    def rec(eid, ts, body):
        out.extend(bytes([0x7F]) + struct.pack("<IIQ", eid, len(body), ts) + body)

    def s(x):
        b = x.encode()
        return struct.pack("<I", len(b)) + b

    for k, (name, (typ, _)) in enumerate(entries.items(), 1):
        rec(0, 0, bytes([0]) + struct.pack("<I", k) + s(name) + s(typ) + s(""))
    for k, (name, (typ, samples)) in enumerate(entries.items(), 1):
        for ts, body in samples:
            rec(k, ts, body)
    with open(path, "wb") as f:
        f.write(out)


def test_end_to_end():
    sys.path.insert(0, HERE)
    import test_orion_sync as tos   # its minimal MKV writer (oriond's layout: one cluster per frame)
    work = tempfile.mkdtemp(prefix="orion-mount-calib-test-")
    try:
        rng = np.random.default_rng(3)
        cams = [make_cam("front", 960, 720, 700.0, (0, 0, 0, 0, 0)), make_cam("back", 960, 720, 640.0, (0, 0, 0, 0, 0))]
        T, fps, OFF = 24.0, 10.0, 1_700_000_000_000
        _, heading, pose, _, series = simulate(traj_drive, cams, MOUNTS, T=T, fps=fps, seed=11)
        ts, tus, gyro, rate, odo, vel = series
        rec = os.path.join(work, "20261214-120000")
        os.makedirs(rec)
        M0 = 1_000_000_000
        for ci, (cam, m) in enumerate(zip(cams, MOUNTS)):
            rows, jpegs, pts = [], [], []
            k = 0
            while k / fps <= T:
                t = k / fps + 0.013 * ci
                R_fc, t_fc = field_cam(traj_drive(t), m)
                img = render(cam, R_fc, t_fc, rng)
                jpegs.append(cv2.imencode(".jpg", img, [cv2.IMWRITE_JPEG_QUALITY, 92])[1].tobytes())
                mono = M0 + int(round(t * 1e6))
                pts.append(mono - M0)
                ntag = len(visible_tags(cam, R_fc, t_fc, min_side=22))
                rows.append([k, mono, mono + OFF, 1, 2000, ntag, 0])
                k += 1
            mkv = os.path.join(rec, f"{cam.name}.mkv")
            tos.write_mkv(mkv, jpegs, pts, cam.width, cam.height)
            for r, (off, _) in zip(rows, mc.mkv_blocks(mkv)):
                r[6] = off
            with open(os.path.join(rec, f"{cam.name}.frames.csv"), "w") as f:
                f.write("frame_index,capture_mono_us,capture_server_us,synced,exposure_us,num_tags,file_offset\n")
                for r in rows:
                    f.write(",".join(map(str, r)) + "\n")
            meta = {"camera": f"cam{ci}", "nickname": cam.name, "video": f"{cam.name}.mkv",
                    "index": f"{cam.name}.frames.csv", "width": cam.width, "height": cam.height,
                    "startMonoUs": rows[0][1], "startServerUs": rows[0][2], "startSynced": True,
                    "camera_meta": {"calibration": {"width": cam.width, "height": cam.height,
                                                    "cameraMatrix": cam.K.ravel().tolist(), "distCoeffs": [0, 0, 0, 0, 0]},
                                    "config": {"robotToCamera": {"x": m[0] + 0.04, "y": m[1] - 0.03, "z": m[2] + 0.05,
                                                                 "rollDeg": 0, "pitchDeg": math.degrees(m[4]) + 4,
                                                                 "yawDeg": math.degrees(m[5]) - 5},
                                               "pose": {"tagSizeM": TAG}, "detector": {"family": "tag36h11"}}}}
            with open(os.path.join(rec, f"{cam.name}.json"), "w") as f:
                json.dump(meta, f)
        log = os.path.join(work, "robot.wpilog")
        write_wpilog(log, {
            "NT:/orion/robot/heading": ("double[]", [(int(t), struct.pack("<2d", g, r)) for t, g, r in zip(tus, gyro, rate)]),
            "NT:/orion/robot/pose": ("double[]", [(int(t), struct.pack("<6d", o[0], o[1], g, v[0], v[1], r))
                                                  for t, o, g, v, r in zip(tus, odo, gyro, vel, rate)]),
        })
        out = os.path.join(work, "report.json")
        r = subprocess.run([sys.executable, TOOL, rec, "--log", log, "-o", out, "--detections",
                            os.path.join(work, "det.json")], capture_output=True, text=True, encoding="utf-8")
        print("\n".join("     | " + ln for ln in r.stdout.splitlines()))
        check(r.returncode == 0, f"CLI exit status 0 ({r.stderr.strip()[-400:]})")
        if r.returncode == 0:
            rep = json.load(open(out))
            truth = {c.name: m for c, m in zip(cams, MOUNTS)}
            for rc in rep["cameras"]:
                dt, da = mount_err(rc, truth[rc["name"]])
                check(dt < 0.02 and da < 0.5, f"end to end, {rc['name']}: mount within 2 cm / 0.5° "
                                              f"(off {dt * 100:.2f} cm, {da:.3f}°, {rc['tagViews']} tag views, "
                                              f"RMS {rc['reprojectionPx']['rms']:.2f} px)")
            check(rep["robotLog"]["gyro_links"] > 100 and rep["robotLog"]["odometry_links"] > 100,
                  "end to end: gyro and odometry read from the .wpilog")
            check('"robotToCamera"' in r.stdout and "PUT /api/v1/cameras/cam0/config" in r.stdout,
                  "end to end: prints the config snippet")
        # cached detections are reused (and give the same answer)
        r2 = subprocess.run([sys.executable, TOOL, rec, "--log", log, "--json", "--detections",
                             os.path.join(work, "det.json")], capture_output=True, text=True, encoding="utf-8")
        check(r2.returncode == 0 and "loaded" in r2.stderr, "detections cache reused")
    finally:
        shutil.rmtree(work, ignore_errors=True)


def main():
    for stream in (sys.stdout, sys.stderr):
        stream.reconfigure(encoding="utf-8", errors="replace")
    test_corner_order()
    test_drive()
    test_no_rotation()
    test_spin()
    test_end_to_end()
    print(f"\n{'FAILED: ' + str(len(FAILS)) if FAILS else 'all passed'}")
    return 1 if FAILS else 0


if __name__ == "__main__":
    sys.exit(main())
