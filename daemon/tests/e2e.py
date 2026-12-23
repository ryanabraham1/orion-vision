#!/usr/bin/env python3
"""oriond end-to-end test.

Two synthetic 1600x1200@60 cameras against a pyntcore NT4 server (the "robot") plus the Python
UDP time responder. Checks every endpoint of docs/API.md, SSE, NT observation decoding against the
spec, pose error and timestamp error against the synthetic ground truth, a full recording, a full
calibration session (ChArUco views rendered through a known camera model, replayed with file:),
config persistence across a restart, and fps / latency.

    .deps/py/venv/bin/python daemon/tests/e2e.py --binary build/daemon-host/daemon/oriond
"""
from __future__ import annotations

import argparse
import io
import json
import math
import os
import re
import shutil
import struct
import subprocess
import sys
import tempfile
import threading
import time
import zipfile

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from hlib import (Daemon, NotTestable, NtServer, Results, Sse, UdpTimeServer, check, decode_obs, finite_obs, mono_us,  # noqa: E402
                  quantile, wait_for)

R = Results()
METRICS = {}


# ---------------------------------------------------------------------------------------------
def render_charuco_views(out_dir, w=1280, h=960, views=14, repeats=8, seed=3):
    """ChArUco views through a known distorted pinhole (ground truth for the calibration test)."""
    import cv2
    import numpy as np
    K = np.array([[920.0, 0, 643.5], [0, 921.0, 478.0], [0, 0, 1]])
    D = np.array([-0.11, 0.08, 0.0006, -0.0004, -0.02])
    board = cv2.aruco.CharucoBoard((8, 6), 0.040, 0.030, cv2.aruco.getPredefinedDictionary(cv2.aruco.DICT_5X5_100))
    ppm = 4000
    tex = board.generateImage((int(8 * 0.04 * ppm), int(6 * 0.04 * ppm)), marginSize=0, borderBits=1)
    tex = cv2.GaussianBlur(tex, (0, 0), 1.2)
    ys, xs = np.mgrid[0:h, 0:w].astype(np.float32)
    pts = np.stack([xs.ravel(), ys.ravel()], axis=1).reshape(-1, 1, 2)
    und = cv2.undistortPoints(pts, K, D, criteria=(cv2.TERM_CRITERIA_COUNT | cv2.TERM_CRITERIA_EPS, 50, 1e-10))
    und = und.reshape(h, w, 2)
    rng = np.random.default_rng(seed)
    n = 0
    for v in range(views):
        z = 0.55 + 0.35 * rng.random()
        r = np.array([0.6 * rng.uniform(-1, 1), 0.6 * rng.uniform(-1, 1), 0.3 * rng.uniform(-1, 1)])
        R, _ = cv2.Rodrigues(r)
        centre = np.array([0.45 * z * rng.uniform(-1, 1), 0.33 * z * rng.uniform(-1, 1), z])
        t = centre - R @ np.array([0.16, 0.12, 0])
        H = np.column_stack([R[:, 0], R[:, 1], t])
        Hi = np.linalg.inv(H)
        ray = np.concatenate([und, np.ones((h, w, 1))], axis=2) @ Hi.T
        mx = (ray[..., 0] / ray[..., 2] * ppm - 0.5).astype(np.float32)
        my = (ray[..., 1] / ray[..., 2] * ppm - 0.5).astype(np.float32)
        mx[ray[..., 2] <= 0] = -1
        img = cv2.remap(tex, mx, my, cv2.INTER_LINEAR, borderMode=cv2.BORDER_CONSTANT, borderValue=128)
        noise = rng.normal(0, 2.0, img.shape)
        img = np.clip(img.astype(np.float64) + noise, 0, 255).astype(np.uint8)
        for k in range(repeats):
            with open(os.path.join(out_dir, f"v{v:03d}_{k:02d}.pgm"), "wb") as f:
                f.write(f"P5\n{w} {h}\n255\n".encode() + img.tobytes())
            n += 1
    return K, D


def ffmpeg():
    import imageio_ffmpeg
    return imageio_ffmpeg.get_ffmpeg_exe()


# ---------------------------------------------------------------------------------------------
def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--binary", default=os.path.join(os.path.dirname(__file__), "../../build/daemon-host/daemon/oriond"))
    ap.add_argument("--keep", action="store_true")
    ap.add_argument("--seconds", type=float, default=8.0, help="observation collection window")
    args = ap.parse_args()
    binary = os.path.abspath(args.binary)
    work = tempfile.mkdtemp(prefix="orion-e2e-")
    data = os.path.join(work, "data")
    os.makedirs(data)

    nt = NtServer()
    udp = UdpTimeServer(nt.server_now)
    d = Daemon(binary, data, env={"ORION_TIMESYNC_PORT": str(udp.port), "ORION_FFMPEG": ffmpeg()})
    sse = None
    try:
        d.start()
        sse = Sse(d.base + "/events")
        # ---- setup: robot connection, two cameras -------------------------------------------
        r = d.put("/settings", {"ntServer": f"127.0.0.1:{nt.port}", "teamNumber": 9999})
        check(r.status_code == 200, r.text)
        d.add_synthetic("cam0", "front", fmt="MJPG", r2c={"x": 0.3, "y": 0.0, "z": 0.5, "rollDeg": 0, "pitchDeg": -10, "yawDeg": 0})
        d.add_synthetic("cam1", "back", fmt="YUYV", query="?seed=2",
                        r2c={"x": -0.3, "y": 0.1, "z": 0.45, "rollDeg": 0, "pitchDeg": -12, "yawDeg": 180})
        truth = {c: d.calibrate_from_truth(c) for c in ("cam0", "cam1")}
        for c in ("cam0", "cam1"):
            d.wait_streaming(c, 60)
        obs_subs = {c: nt.raw_sub(f"/orion/{n}/observation") for c, n in (("cam0", "front"), ("cam1", "back"))}
        fidx_sub = nt.generic_sub("/orion/front/recording/frame_index", "int")

        def nt_ok():
            s = d.status()["nt"]
            return s["connected"] and s["timeSynced"] and s["syncSource"] == "udp" and s
        nts = wait_for(nt_ok, 20, what="NT connected + UDP time sync")
        R.add("NT4 connect + UDP time sync (syncSource=udp)", "pass",
              f"rtt {nts['rttUs']} µs, jitter {nts['jitterUs']} µs, protocol {nts['protocol']}")
        time.sleep(2.0)   # let rates and the latency stats settle

        # ---- observations: decode, timestamps, pose ------------------------------------------
        R.run("NT observations: decode, flags, timestamps, pose vs ground truth", check_observations, d, nt, obs_subs, truth,
              args.seconds)
        R.run("fps and latency budget (2 x 1600x1200@60)", check_rates, d)
        R.run("JPEG decoder: switch cam0 from the two-core decoder to libjpeg-turbo and back (same tags, no corrupt frames)",
              jpeg_decoder_switch, d, obs_subs["cam0"])

        # ---- API surface ---------------------------------------------------------------------
        R.run("API: status / settings / logs", api_status_settings, d)
        R.run("settings.hostname -> NT client identity (live)", hostname_identity, d, nt)
        R.run("API: cameras (list/get/config/controls/delete)", api_cameras, d)
        R.run("API: MJPEG stream + snapshot", api_stream, d)
        R.run("API: field layouts", api_fields, d)
        R.run("API: calibrations (native / PhotonVision import, delete, board.svg)", api_calibrations, d)
        R.run("Calibration session end-to-end (ChArUco via file:, auto-capture, solve, accept)", calibration_session, d, work)
        R.run("Recording: start/stop, MKV + sidecars, NT frame_index, Range, zip, delete", recording, d, nt, fidx_sub)
        R.run("Tracking: config defaults, validation, live on/off toggle (no capture restart)", tracking_toggle, d, nt)
        R.run("Tracking on vs off, 'field' motion: same tags, corners, poses, timestamps", tracking_equivalence, d, nt,
              "cam0", "front", None, True)
        R.run("Tracking on vs off, 'sweep' motion (tags enter / leave)", tracking_sweep, d, nt)
        R.run("Map-guided: /orion/robot/pose -> hints, exact observations, pixel fraction", map_guided_robot_pose, d, nt)
        R.run("Map-trusted (experimental): poses still publish, pixel fraction vs map-guided alone", map_trusted, d, nt)
        R.run("Map-guided: vision_gyro (heading only) and a wrong robot pose (2 m / 30 deg off)", map_guided_fallbacks,
              d, nt)
        R.run("Pose covariance: COVARIANCE flag, correlations, JSON covariance / cornerSd, weightedSolve off", pose_covariance,
              d, nt)
        R.run("API: export / import round trip", api_export_import, d)
        R.run("API: errors, 404s, reboot 403", api_errors, d)
        R.run("Dashboard serving (embedded web/dist: bytes, MIME, cache headers, SPA fallback)", dashboard_serving, d)
        R.run("SSE: status / frame / log / recording / calibration events", check_sse, sse)
        sse.close()
        R.run("Config persistence across restart (SIGTERM exit 0, same data dir)", persistence, d)
        R.run("POST /system/restart re-executes and comes back", api_restart, d)
    finally:
        if sse:
            sse.close()
        rc = d.stop() if d.alive() else None
        udp.close()
        nt.close()
        if rc not in (None, 0):
            R.add("clean shutdown exit code", "fail", f"exit {rc}")
        print("\nmetrics:", json.dumps(METRICS, indent=1))
        if args.keep:
            print("work dir kept:", work)
        else:
            shutil.rmtree(work, ignore_errors=True)
    return 0 if R.summary() else 1


# ---------------------------------------------------------------------------------------------
def check_observations(d, nt, subs, truth, seconds):
    for s in subs.values():
        s.readQueue()
    t_end = time.time() + seconds
    got = {c: [] for c in subs}
    while time.time() < t_end:
        for c, s in subs.items():
            got[c].extend(s.readQueue())
        time.sleep(0.05)
    off_true = nt.offset_from_mono()   # server - CLOCK_MONOTONIC
    detail = []
    for c, vals in got.items():
        t = truth[c]
        check(len(vals) > seconds * 50, f"{c}: only {len(vals)} observations in {seconds}s")
        ts_err, pos_err, yaw_err, lat, seqs = [], [], [], [], []
        valid = multi = 0
        for v in vals:
            o = decode_obs(bytes(v.value))
            check(o.version == 1 and o.width == 1600 and o.height == 1200, "header")
            check(o.synced and o.calibrated, f"flags {o.flags:#x}")
            check(finite_obs(o), "non-finite values in an observation")
            check(v.serverTime == o.capture_time_us,
                  f"NT value timestamp {v.serverTime} != capture_time_us {o.capture_time_us}")
            k = o.frame_seq
            mid_local = t["t0MonoUs"] + k * t["periodUs"]
            ts_err.append(o.capture_time_us - (mid_local + off_true))
            lat.append(o.latency_us / 1000)
            seqs.append(k)
            ids = [g["id"] for g in o.tags]
            check(ids == sorted(ids), "tags must be sorted by id")
            if o.pose_valid:
                valid += 1
                multi += o.multi_tag
                p = t["robotPoses"][k % t["frames"]]
                pos_err.append(math.hypot(o.pose[0] - p[0], o.pose[1] - p[1]))
                w, x, y, z = p[3:7]
                yaw_t = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
                yaw_err.append(abs((o.yaw() - yaw_t + math.pi) % (2 * math.pi) - math.pi))
        gaps = sum(1 for a, b in zip(seqs, seqs[1:]) if b != a + 1)
        check(all(b > a for a, b in zip(seqs, seqs[1:])), "frame_seq must increase")
        med_ts, p99_ts = quantile([abs(x) for x in ts_err], 0.5), quantile([abs(x) for x in ts_err], 0.99)
        check(med_ts < 300, f"{c}: median |timestamp error| {med_ts:.0f} µs")
        check(p99_ts < 1500, f"{c}: p99 |timestamp error| {p99_ts:.0f} µs")
        check(valid > 0.5 * len(vals), f"{c}: only {valid}/{len(vals)} valid poses")
        med_pos, p95_pos = quantile(pos_err, 0.5), quantile(pos_err, 0.95)
        check(med_pos < 0.03, f"{c}: median position error {med_pos:.3f} m")
        check(p95_pos < 0.15, f"{c}: p95 position error {p95_pos:.3f} m")
        check(quantile(yaw_err, 0.5) < math.radians(1.0), f"{c}: yaw error")
        METRICS[c] = {"observations": len(vals), "seq_gaps": gaps, "valid_poses": valid, "multi_tag": multi,
                      "ts_err_us_median": round(med_ts, 1), "ts_err_us_p99": round(p99_ts, 1),
                      "ts_err_us_mean_signed": round(sum(ts_err) / len(ts_err), 1),
                      "pos_err_m_median": round(med_pos, 4), "pos_err_m_p95": round(p95_pos, 4),
                      "yaw_err_deg_median": round(math.degrees(quantile(yaw_err, 0.5)), 3),
                      "latency_ms_median": round(quantile(lat, 0.5), 2), "latency_ms_p99": round(quantile(lat, 0.99), 2)}
        detail.append(f"{c}: ts err med {med_ts:.0f} µs p99 {p99_ts:.0f} µs, pos err med {med_pos * 100:.1f} cm "
                      f"p95 {p95_pos * 100:.1f} cm, {valid}/{len(vals)} valid")
    # Convenience topics
    tid = nt.generic_sub("/orion/front/tag_ids", "int[]")
    wait_for(lambda: len(tid.readQueue()) > 0, 5, what="tag_ids values")
    return "; ".join(detail)


def check_rates(d):
    s = d.status()
    out = []
    for c in s["cameras"]:
        if c["id"] not in ("cam0", "cam1"):
            continue
        lm = c["latencyMs"]
        METRICS.setdefault(c["id"], {}).update({"fps": c["fps"], "captureFps": c["captureFps"], "latencyMs": lm,
                                               "latencyP99Ms": c["latencyP99Ms"], "droppedFrames": c["droppedFrames"],
                                               "timestampDetail": c["timestampDetail"]})
        check(c["captureFps"] > 57, f"{c['id']} capture fps {c['captureFps']}")
        check(c["fps"] > 55, f"{c['id']} processing fps {c['fps']}")
        check(c["timestampSource"] == "kernel", "timestamp source")
        # transfer component = sensor latency + transfer time of the synthetic camera (16.2 ms)
        check(15.0 < lm["transfer"] < 25.0, f"transfer {lm['transfer']}")
        check(lm["total"] < 60, f"total latency {lm['total']}")
        out.append(f"{c['id']}: {c['fps']:.1f} fps, total {lm['total']:.1f} ms (p99 {c['latencyP99Ms']:.1f}) = exp/2 "
                   f"{lm['exposure']:.1f} + transfer {lm['transfer']:.1f} + decode {lm['decode']:.1f} + detect "
                   f"{lm['detect']:.1f} + pose {lm['pose']:.2f} + publish {lm['publish']:.2f}")
    METRICS["system"] = {"rssKb": s["system"]["rssKb"], "openFds": s["system"]["openFds"]}
    return "; ".join(out)


def jpeg_decoder_switch(d, sub):
    # The two-core decoder is the default. "libjpeg-turbo" as the running decoder means this CPU
    # cannot run it (x86-64 without AVX2): then both settings decode the same way.
    cam = d.get("/cameras/cam0").json()
    check(cam["config"]["jpegDecoder"] == "parallel", cam["config"].get("jpegDecoder"))
    dec0 = cam["status"]["decoder"]
    check(dec0.startswith("parallel") or dec0 == "libjpeg-turbo", dec0)

    def sample(settle=1.0):
        d.wait_streaming("cam0", 60, fps=50)
        time.sleep(settle)
        obs = collect_obs(sub, 2.0)
        check(len(obs) > 60, f"{len(obs)} observations in 2 s")
        st = d.cam_status("cam0")
        ids = set(t["id"] for o in obs for t in o.tags)
        counts = sorted(len(o.tags) for o in obs)
        return st, ids, counts[len(counts) // 2]

    st0, ids0, n0 = sample()
    check(len(ids0) > 0, f"no tags with {dec0}")
    check(st0["latencyMs"]["decode"] > 0, st0["latencyMs"])
    r = d.put("/cameras/cam0/config", {"jpegDecoder": "turbo"})
    check(r.status_code == 200 and r.json()["config"]["jpegDecoder"] == "turbo", r.text)
    st1, ids1, n1 = sample(settle=8.0)   # the latency medians cover the last 512 frames (8.5 s)
    check(st1["decoder"] == "libjpeg-turbo", st1["decoder"])
    check(ids1 == ids0 and n1 == n0, f"tags differ: {sorted(ids0)} x{n0} vs {sorted(ids1)} x{n1}")
    check(st1["counters"]["corruptFrames"] == st0["counters"]["corruptFrames"], "corrupt frames differ between the decoders")
    METRICS["jpeg_decode_ms"] = {st0["decoder"]: st0["latencyMs"]["decode"], st1["decoder"]: st1["latencyMs"]["decode"]}
    r = d.put("/cameras/cam0/config", {"jpegDecoder": "fastest"})
    check(r.status_code == 400 and "jpegDecoder" in r.text, f"bad jpegDecoder must be 400: {r.status_code} {r.text}")
    r = d.put("/cameras/cam0/config", {"jpegDecoder": "parallel"})
    check(r.status_code == 200, r.text)
    st2, ids2, n2 = sample()
    check(st2["decoder"] == dec0 and ids2 == ids0 and n2 == n0, st2["decoder"])
    check(st2["counters"]["corruptFrames"] == st0["counters"]["corruptFrames"], "corrupt frames after switching back")
    return (f"{st0['decoder']} {st0['latencyMs']['decode']} ms -> {st1['decoder']} {st1['latencyMs']['decode']} ms decode, "
            f"tags {sorted(ids0)}")


def api_status_settings(d):
    s = d.status()
    for k in ("version", "gitSha", "hostname", "uptimeS", "simdBackend", "nt", "system", "cameras", "recording"):
        check(k in s, f"status.{k}")
    for k in ("connected", "server", "teamNumber", "timeSynced", "syncSource", "rttUs", "offsetUs", "jitterUs",
              "lastSyncAgeMs", "syncSteps"):
        check(k in s["nt"], f"status.nt.{k}")
    for k in ("cpuTempC", "cpuLoad", "cpuFreqMHz", "memUsedMb", "memTotalMb", "diskFreeMb", "diskTotalMb", "throttled",
              "deviceModel", "throttleTempC", "criticalTempC", "throttledAboveC", "thermalTrips", "network"):
        check(k in s["system"], f"status.system.{k}")
    for n in s["system"]["network"]:
        check({"name", "mac", "operstate", "speedMbps", "ipv4", "ipv6"} <= set(n) and n["name"] != "lo", f"network {n}")
    for t in s["system"]["thermalTrips"]:
        check({"zone", "zoneType", "type", "tempC"} <= set(t), f"thermal trip {t}")
    cs = s["cameras"][0]
    for k in ("id", "nickname", "connected", "streaming", "error", "mode", "fps", "captureFps", "droppedFrames",
              "tagsSeen", "poseValid", "calibrated", "timestampSource", "latencyMs", "latencyP99Ms"):
        check(k in cs, f"CameraStatus.{k}")
    st = d.get("/settings").json()
    check(st["teamNumber"] == 9999 and st["fieldLayout"] == "2026-rebuilt-welded", st)
    r = d.put("/settings", {"recording": {"maxDiskUseMb": 5000}})
    check(r.status_code == 200 and r.json()["recording"]["maxDiskUseMb"] == 5000 and r.json()["teamNumber"] == 9999,
          "partial merge")
    r = d.put("/settings", {"fieldLayout": "nope"})
    check(r.status_code == 400 and r.json()["error"]["code"], "unknown layout must be 400")
    lg = d.get("/logs?limit=5").json()
    check(len(lg["lines"]) == 5 and {"tsMs", "level", "msg"} <= set(lg["lines"][0]), "logs")
    return f"version {s['version']} ({s['gitSha']}), simd {s['simdBackend']}"


def hostname_identity(d, nt):
    """settings.hostname is the device name: it renames the NT client live; the OS hostname stays."""
    os_host = d.status()["hostname"]
    r = d.put("/settings", {"hostname": "e2edev"})
    check(r.status_code == 200, r.text)
    ids = wait_for(lambda: (lambda c: c if any(x.remote_id.startswith("orion-e2edev") for x in c) else None)(
        nt.connections()), 10, 0.1, what="NT reconnect as orion-e2edev")
    check(d.status()["hostname"] == os_host, "OS hostname unchanged")
    wait_for(lambda: d.status()["nt"]["connected"], 10, what="NT connected again")
    return f"NT identity {[x.remote_id for x in ids]}; OS hostname {os_host!r} unchanged"


def api_cameras(d):
    cams = d.get("/cameras").json()
    ids = [c["id"] for c in cams]
    check({"cam0", "cam1"} <= set(ids), ids)
    check(all(c["configured"] is True for c in cams if c["id"] in ("cam0", "cam1")), "configured flag")
    c = d.get("/cameras/cam0").json()
    for k in ("id", "status", "config", "modes", "controls", "device"):
        check(k in c, f"Camera.{k}")
    check(c["device"]["driver"] == "synthetic", c["device"])
    ctl = {x["id"]: x for x in c["controls"]}
    check("exposure_time_absolute" in ctl, ctl.keys())
    r = d.put("/cameras/cam0/controls", {"exposure_time_absolute": 1500})
    check(r.status_code == 200, r.text)
    check({x["id"]: x for x in r.json()}["exposure_time_absolute"]["value"] == 1500, "control read back")
    check(d.get("/cameras/cam0").json()["config"]["controls"]["exposure_time_absolute"] == 1500, "control persisted")
    r = d.put("/cameras/cam0/controls", {"exposure_time_absolute": 10 ** 9})
    check(r.status_code == 400, "out of range control must be 400")
    r = d.put("/cameras/cam0/controls", {"no_such_control": 1})
    check(r.status_code == 400, "unknown control must be 400")
    # live config change that does not restart the stream
    seq0 = d.cam_status("cam0")["counters"]["reconnects"]
    r = d.put("/cameras/cam0/config", {"pose": {"maxAmbiguity": 0.15}})
    check(r.status_code == 200 and r.json()["config"]["pose"]["maxAmbiguity"] == 0.15, r.text)
    check(d.cam_status("cam0")["streaming"] and d.cam_status("cam0")["counters"]["reconnects"] == seq0, "no restart")
    # a third camera: create, conflict, delete
    r = d.put("/cameras/cam9/config", {"nickname": "front", "source": "synthetic:empty"})
    check(r.status_code == 409, "duplicate nickname must be 409")
    r = d.put("/cameras/cam9/config", {"nickname": "spare", "source": "synthetic:empty",
                                       "mode": {"width": 640, "height": 480, "fps": 30, "format": "GREY"}})
    check(r.status_code == 200, r.text)
    wait_for(lambda: d.cam_status("cam9") and d.cam_status("cam9")["streaming"], 30, what="cam9 streaming")
    check(d.delete("/cameras/cam9").status_code == 204, "delete")
    check(d.get("/cameras/cam9").status_code == 404, "deleted camera 404")
    check(d.delete("/cameras/cam9").status_code == 404, "double delete 404")
    return f"{len(cams)} cameras, controls read back"


def api_stream(d):
    import numpy as np
    import cv2
    import requests
    with requests.get(d.base + "/cameras/cam0/stream.mjpg?overlay=1&scale=4&fps=20", stream=True, timeout=10) as r:
        check(r.status_code == 200 and r.headers["Content-Type"].startswith("multipart/x-mixed-replace"), r.headers)
        buf = b""
        t0 = time.time()
        parts = 0
        for chunk in r.iter_content(8192):
            buf += chunk
            while True:
                m = re.search(rb"--orionframe\r\nContent-Type: image/jpeg\r\nContent-Length: (\d+)\r\n\r\n", buf)
                if not m or len(buf) < m.end() + int(m.group(1)):
                    break
                jpg = buf[m.end():m.end() + int(m.group(1))]
                img = cv2.imdecode(np.frombuffer(jpg, np.uint8), cv2.IMREAD_GRAYSCALE)
                check(img is not None and img.shape == (300, 400), f"preview shape {None if img is None else img.shape}")
                buf = buf[m.end() + int(m.group(1)):]
                parts += 1
            if parts >= 20:
                break
        rate = parts / (time.time() - t0)
    check(parts >= 20 and rate < 24, f"{parts} parts at {rate:.1f}/s (limit 20)")
    r = d.get("/cameras/cam1/snapshot.jpg?full=1")
    check(r.status_code == 200 and r.headers["Content-Type"] == "image/jpeg", r.status_code)
    img = cv2.imdecode(np.frombuffer(r.content, np.uint8), cv2.IMREAD_GRAYSCALE)
    check(img.shape == (1200, 1600), img.shape)
    check(d.get("/cameras/nope/snapshot.jpg").status_code == 404, "snapshot 404")
    return f"stream {rate:.1f} fps @ scale 4, full snapshot 1600x1200"


def api_fields(d):
    fl = d.get("/fields").json()
    names = [f["name"] for f in fl]
    check({"2025-reefscape-welded", "2026-rebuilt-welded"} <= set(names), names)
    check("tags" not in fl[0] or fl[0]["tags"] is None or len(fl[0]["tags"]) == 0, "no tags unless full")
    full = d.get("/fields?full=1").json()
    check(all(len(f["tags"]) > 0 for f in full), "full=1 includes tags")
    f26 = d.get("/fields/2026-rebuilt-welded").json()
    check(len(f26["tags"]) == 32 and f26["builtin"], "2026 layout")
    t = f26["tags"][0]["pose"]
    check({"x", "y", "z", "rollDeg", "pitchDeg", "yawDeg"} <= set(t), t)
    custom = {"tags": [{"ID": 1, "pose": {"translation": {"x": 1, "y": 2, "z": 0.5},
                                          "rotation": {"quaternion": {"W": 1, "X": 0, "Y": 0, "Z": 0}}}}],
              "field": {"length": 10, "width": 5}}
    r = d.put("/fields/practice", custom)
    check(r.status_code == 200 and r.json()["name"] == "practice" and not r.json()["builtin"], r.text)
    check(d.put("/fields/2026-rebuilt-welded", custom).status_code == 403, "overwrite builtin -> 403")
    check(d.put("/fields/bad", {"tags": "x"}).status_code == 400, "bad layout -> 400")
    check(d.delete("/fields/2025-reefscape-welded").status_code == 403, "delete builtin 403")
    check(d.delete("/fields/practice").status_code == 204, "delete custom")
    check(d.get("/fields/practice").status_code == 404, "deleted 404")
    return f"{len(names)} layouts"


def api_calibrations(d):
    cals = d.get("/cameras/cam0/calibrations").json()
    check(len(cals) == 1 and cals[0]["width"] == 1600, cals)
    c = cals[0]
    for k in ("camera", "width", "height", "createdAt", "cameraMatrix", "distCoeffs", "rmsErrorPx", "perViewErrorsPx",
              "numViews", "fovDeg", "board", "source"):
        check(k in c, f"Calibration.{k}")
    pv = {"resolution": {"width": 1280.0, "height": 720.0},
          "cameraIntrinsics": {"rows": 3, "cols": 3, "type": 6, "data": [900, 0, 640, 0, 900, 360, 0, 0, 1]},
          "distCoeffs": {"rows": 1, "cols": 8, "type": 6, "data": [0.1, -0.2, 0, 0, 0.05, 0, 0, 0]},
          "observations": [], "calobjectSpacing": 0.0254}
    r = d.put("/cameras/cam0/calibrations", pv)
    check(r.status_code == 200 and r.json()["source"] == "import" and r.json()["width"] == 1280, r.text)
    check(len(d.get("/cameras/cam0/calibrations").json()) == 2, "two resolutions")
    check(d.delete("/cameras/cam0/calibrations/1280x720").status_code == 204, "delete calibration")
    check(d.delete("/cameras/cam0/calibrations/1280x720").status_code == 404, "delete again 404")
    check(d.put("/cameras/cam0/calibrations", {"cameraMatrix": [1, 2]}).status_code == 400, "bad calibration 400")
    r = d.get("/calibration/board.svg?type=charuco&squaresX=7&squaresY=5&squareLengthMm=35&markerLengthMm=26"
              "&dictionary=DICT_4X4_50&legacyPattern=1")
    check(r.status_code == 200 and r.headers["Content-Type"].startswith("image/svg+xml") and b"<svg" in r.content, r.status_code)
    check(b'width="265.000mm"' in r.content, "true size")
    check(d.get("/calibration/board.svg?squaresX=abc").status_code == 400, "bad board param")
    check(d.get("/calibration/board.svg?type=chessboard&innerCornersX=9&innerCornersY=6").status_code == 200, "chessboard")
    return "native + PhotonVision import, board svg"


def calibration_session(d, work):
    imgdir = os.path.join(work, "charuco")
    os.makedirs(imgdir)
    K, D = render_charuco_views(imgdir)
    r = d.put("/cameras/calib/config", {"nickname": "calib", "source": "file:" + imgdir,
                                        "mode": {"width": 1280, "height": 960, "fps": 8, "format": "GREY"}})
    check(r.status_code == 200, r.text)
    wait_for(lambda: d.cam_status("calib")["streaming"], 30, what="calib camera streaming")
    check(d.get("/cameras/calib/calibration/session").status_code == 404, "no session yet -> 404")
    r = d.post("/cameras/calib/calibration/session", {"board": {"type": "charuco", "squaresX": 8, "squaresY": 6,
                                                                "squareLengthMm": 40, "markerLengthMm": 30,
                                                                "dictionary": "DICT_5X5_100", "legacyPattern": False},
                                                      "autoCapture": True})
    check(r.status_code == 200 and r.json()["state"] == "collecting", r.text)
    check(d.post("/cameras/calib/calibration/session/solve").status_code == 409, "solve with no captures -> 409")
    wait_for(lambda: len(d.get("/cameras/calib/calibration/session").json()["captures"]) >= 10, 90, 0.5,
             what="10 auto-captures")
    # auto-capture can be switched off / on mid-session (captures are kept)
    r = d.put("/cameras/calib/calibration/session", {"autoCapture": False})
    check(r.status_code == 200 and r.json()["autoCapture"] is False, r.text)
    n_off = len(r.json()["captures"])
    time.sleep(2.0)
    check(len(d.get("/cameras/calib/calibration/session").json()["captures"]) == n_off, "no auto-captures while off")
    check(d.put("/cameras/calib/calibration/session", {"autoCapture": "yes"}).status_code == 400, "autoCapture type")
    r = d.put("/cameras/calib/calibration/session", {"autoCapture": True})
    check(r.status_code == 200 and r.json()["autoCapture"] is True and len(r.json()["captures"]) >= n_off, r.text)
    s = d.get("/cameras/calib/calibration/session").json()
    check(s["live"] is not None and s["coverage"]["cols"] == 8 and len(s["coverage"]["cells"]) == 48, "session shape")
    first = s["captures"][0]["id"]
    r = d.delete(f"/cameras/calib/calibration/session/captures/{first}")
    check(r.status_code == 200 and all(c["id"] != first for c in r.json()["captures"]), "delete capture")
    check(d.delete("/cameras/calib/calibration/session/captures/99999").status_code == 404, "unknown capture 404")
    r = d.post("/cameras/calib/calibration/session/solve")
    check(r.status_code == 202, r.text)
    s = wait_for(lambda: (lambda j: j["state"] in ("solved", "failed") and j)(d.get("/cameras/calib/calibration/session").json()),
                 120, 0.5, what="solve")
    check(s["state"] == "solved", s.get("error"))
    res = s["result"]
    fx, fy, cx, cy = res["cameraMatrix"][0], res["cameraMatrix"][4], res["cameraMatrix"][2], res["cameraMatrix"][5]
    check(abs(fx - 920) / 920 < 0.01 and abs(fy - 921) / 921 < 0.01, f"fx {fx} fy {fy}")
    check(abs(cx - 643.5) < 6 and abs(cy - 478) < 6, f"cx {cx} cy {cy}")
    check(res["rmsErrorPx"] < 0.6, f"rms {res['rmsErrorPx']}")
    check(all(c["reprojErrorPx"] is not None for c in s["captures"]), "per-capture errors")
    r = d.post("/cameras/calib/calibration/session/accept")
    check(r.status_code == 200 and r.json()["width"] == 1280, r.text)
    check(d.get("/cameras/calib/calibration/session").status_code == 404, "session ended")
    wait_for(lambda: d.cam_status("calib")["calibrated"], 10, what="calib camera calibrated")
    # second session, cancelled
    d.post("/cameras/calib/calibration/session", {"board": {"type": "chessboard", "innerCornersX": 9, "innerCornersY": 6,
                                                            "squareLengthMm": 25}})
    check(d.post("/cameras/calib/calibration/session/capture").status_code == 409, "board not visible -> 409")
    check(d.delete("/cameras/calib/calibration/session").status_code == 204, "cancel")
    check(d.post("/cameras/calib/calibration/session", {"board": {"type": "circles"}}).status_code == 400, "bad board 400")
    d.delete("/cameras/calib")
    METRICS["calibration"] = {"fx": fx, "fy": fy, "cx": cx, "cy": cy, "rms": res["rmsErrorPx"], "views": res["numViews"]}
    return f"fx {fx:.1f} (true 920) fy {fy:.1f} (921) cx {cx:.1f} (643.5) cy {cy:.1f} (478), rms {res['rmsErrorPx']:.3f} px, {res['numViews']} views"


def recording(d, nt, fidx_sub):
    fidx_sub.readQueue()
    check(d.post("/recording/stop").status_code == 200, "stop when idle is fine")
    r = d.post("/recording/start", {"label": "e2e test", "cameras": ["cam0", "cam1"]})
    check(r.status_code == 200 and r.json()["active"], r.text)
    check(d.post("/recording/start", {}).status_code == 409, "second start -> 409")
    check(d.post("/recording/start", {"cameras": "cam0"}).status_code == 400, "bad body -> 400")
    time.sleep(4)
    st = d.get("/recording").json()
    check(st["active"] and st["trigger"] == "manual" and len(st["files"]) == 2, st)
    check(all(f["skippedFrames"] > 0 for f in st["files"]), f"frames above maxFps counted as skipped: {st['files']}")
    r = d.post("/recording/stop")
    check(r.status_code == 200 and not r.json()["active"], r.text)
    rid = r.json()["id"]
    vals = fidx_sub.readQueue()
    # 4 s of two 60 fps cameras, recorded at the default recording.maxFps = 30
    check(len(vals) > 90, f"frame_index NT values: {len(vals)}")
    recs = d.get("/recordings").json()
    check(any(x["id"] == rid for x in recs), "listed")
    rec = d.get(f"/recordings/{rid}").json()
    check(rec["label"] == "e2e test" and rec["timeSynced"] and len(rec["files"]) == 2, rec)
    f0 = [f for f in rec["files"] if f["camera"] == "cam0"][0]
    # sidecars
    csv = d.get(f"/recordings/{rid}/files/{f0['index']}").text.strip().split("\n")
    check(csv[0].startswith("frame_index,capture_mono_us,capture_server_us,synced,exposure_us,num_tags,file_offset"), csv[0])
    rows = [list(map(int, x.split(","))) for x in csv[1:]]
    check(len(rows) == f0["frames"] and len(rows) > 90, f"{len(rows)} rows vs {f0['frames']} frames")
    gaps = sorted(b[1] - a[1] for a, b in zip(rows, rows[1:]))
    check(25000 < gaps[len(gaps) // 2] < 42000, f"recorded at ~30 fps: median frame gap {gaps[len(gaps) // 2]} us")
    check(all(r_[3] == 1 for r_ in rows), "all synced")
    # NT frame_index values carry the capture server time of the same frame
    csv_by_idx = {r_[0]: r_[2] for r_ in rows}
    matched = sum(1 for v in vals if v.value in csv_by_idx and v.serverTime == csv_by_idx[v.value])
    check(matched > 0.9 * len(vals), f"frame_index NT timestamps match the CSV ({matched}/{len(vals)})")
    meta = d.get(f"/recordings/{rid}/files/{f0['meta']}").json()
    check(meta["complete"] and meta["passthrough"] and meta["camera_meta"]["calibration"], "sidecar json")
    # MKV: Range request + ffmpeg decode with per-frame timestamps
    r = d.get(f"/recordings/{rid}/files/{f0['video']}", headers={"Range": "bytes=0-99"})
    check(r.status_code == 206 and len(r.content) == 100 and r.content[:4] == b"\x1a\x45\xdf\xa3", "range")
    full = d.get(f"/recordings/{rid}/files/{f0['video']}")
    path = os.path.join(tempfile.mkdtemp(), "v.mkv")
    with open(path, "wb") as f:
        f.write(full.content)
    p = subprocess.run([ffmpeg(), "-v", "info", "-i", path, "-vf", "showinfo", "-f", "null", "-"],
                       capture_output=True, text=True, timeout=120)
    pts = [float(m) for m in re.findall(r"pts_time:([0-9.]+)", p.stderr)]
    check(re.search(r"Video: mjpeg.*, 30 fps", p.stderr) is not None and pts and pts[0] == 0,
          f"MKV reports its frame rate and starts at 0: {[l for l in p.stderr.splitlines() if 'Video:' in l]} first pts {pts[:1]}")
    p = subprocess.run([ffmpeg(), "-v", "error", "-i", path, "-f", "null", "-"], capture_output=True, text=True, timeout=120)
    check(len(pts) == len(rows), f"ffmpeg decoded {len(pts)} frames, csv has {len(rows)}")
    t0 = rows[0][1]
    worst = max(abs(pts[i] * 1e6 - (rows[i][1] - t0)) for i in range(len(rows)))
    check(worst < 1000, f"MKV pts vs capture_mono_us: worst {worst:.0f} µs")
    errors = [l for l in p.stderr.split("\n") if l.strip()]
    check(not errors, f"ffmpeg errors: {errors[:3]}")
    # zip download
    z = d.get(f"/recordings/{rid}/download", timeout=60)
    check(z.status_code == 200, z.status_code)
    zf = zipfile.ZipFile(io.BytesIO(z.content))
    check(zf.testzip() is None and len(zf.namelist()) == 6, zf.namelist())
    # tools/orion-sync on the downloaded zip: video time 0 = log time of the first frame
    zpath = os.path.join(tempfile.mkdtemp(), "rec.zip")
    with open(zpath, "wb") as f:
        f.write(z.content)
    tool = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..", "tools", "orion-sync")
    p = subprocess.run([sys.executable, tool, "info", zpath, "--camera", "front", "--json"], capture_output=True, text=True)
    check(p.returncode == 0, f"orion-sync: {p.stderr or p.stdout}")
    sync = json.loads(p.stdout)[0]
    # (the offset is a median over frames; the clock filter slews by a few µs during a recording)
    check(abs(sync["offset_s"] * 1e6 - rows[0][2]) < 200 and sync["offset_spread_us"] < 500, f"orion-sync offset {sync}")
    METRICS["orion_sync"] = {"offset_minus_first_frame_us": round(sync["offset_s"] * 1e6 - rows[0][2], 1),
                                "offset_spread_us": sync["offset_spread_us"]}
    # the recordings list carries the same placement as the tool (first synced frame, no sidecar fetch)
    lf = [f for f in d.get(f"/recordings/{rid}").json()["files"] if f["camera"] == "cam0"][0]
    check(lf["startSynced"] is True and isinstance(lf["startMonoUs"], int) and isinstance(lf["startServerUs"], int), lf)
    check(lf["videoStartServerUs"] is not None and abs(lf["videoStartServerUs"] - rows[0][2]) < 200,
          f"videoStartServerUs {lf['videoStartServerUs']} vs first frame {rows[0][2]}")
    check(d.get("/recordings/nope").status_code == 404, "unknown recording 404")
    check(d.get(f"/recordings/{rid}/files/..%2Fconfig.json").status_code in (400, 404), "traversal")

    # MP4 export: both cameras, H.264, every frame at its recorded time
    check(lf.get("mp4", "missing") is None, f"no mp4 before export: {lf.get('mp4', 'missing')}")
    check(d.get("/export").json()["available"] is True, f"export available: {d.get('/export').json()}")
    r = d.post(f"/recordings/{rid}/export", {})
    check(r.status_code == 200 and r.json()["state"] in ("running", "done") and r.json()["count"] == 2, f"export start {r.status_code} {r.text}")
    check(d.post(f"/recordings/{rid}/export", {}).status_code in (409, 404), "second export while one runs -> 409")
    check(d.post("/recordings/nope/export", {}).status_code == 404, "export of an unknown recording -> 404")
    t_end = time.time() + 120
    while time.time() < t_end and d.get("/export").json()["state"] in ("running", "paused"):
        time.sleep(0.2)
    ex = d.get("/export").json()
    check(ex["state"] == "done" and len(ex["outputs"]) == 2, f"export finished: {ex}")
    lf = [f for f in d.get(f"/recordings/{rid}").json()["files"] if f["camera"] == "cam0"][0]
    check(isinstance(lf.get("mp4"), str) and lf["mp4"].endswith(".mp4"), f"mp4 listed: {lf}")
    mp4 = d.get(f"/recordings/{rid}/files/{lf['mp4']}")
    check(mp4.status_code == 200 and mp4.headers.get("Content-Type", "").startswith("video/mp4") and mp4.content[4:8] == b"ftyp",
          f"mp4 served: {mp4.status_code} {mp4.headers.get('Content-Type')}")
    mp4_path = os.path.join(tempfile.mkdtemp(prefix="orion-e2e-mp4-"), "cam0.mp4")
    with open(mp4_path, "wb") as fh:
        fh.write(mp4.content)
    p = subprocess.run([ffmpeg(), "-hide_banner", "-nostdin", "-i", mp4_path, "-map", "0:v", "-c", "copy", "-f", "framemd5", "-"],
                       capture_output=True, text=True)
    check("Video: h264" in p.stderr, f"mp4 is H.264: {p.stderr[-400:]}")
    tb = re.search(r"#tb 0: (\d+)/(\d+)", p.stdout)
    mp4_pts = sorted(int(l.split(",")[2]) * int(tb.group(1)) * 1_000_000 // int(tb.group(2))
                     for l in p.stdout.splitlines() if l and not l.startswith("#"))
    check(len(mp4_pts) == len(rows), f"mp4 has every frame: {len(mp4_pts)} vs {len(rows)}")
    mkv_rel = [r[1] - rows[0][1] for r in rows]
    mp4_worst = max(abs(a - b) for a, b in zip(mp4_pts, mkv_rel))
    check(mp4_worst <= 1000, f"mp4 frame times within 1 ms of the recording (worst {mp4_worst} µs)")
    check(d.post(f"/recordings/{rid}/export", {}).status_code == 404, "nothing left to export -> 404")
    METRICS["mp4_export"] = {"frames": len(mp4_pts), "pts_worst_us": mp4_worst, "encoder": ex["encoder"]}

    check(d.delete(f"/recordings/{rid}").status_code == 204, "delete")
    check(d.get(f"/recordings/{rid}").status_code == 404, "deleted")
    METRICS["recording"] = {"frames_cam0": len(rows), "mkv_pts_worst_us": round(worst, 1), "ffmpeg_frames": len(pts)}
    return f"{len(rows)} frames cam0, ffmpeg decodes all, MKV pts within {worst:.0f} µs of the CSV"


def api_export_import(d):
    r = d.get("/system/export")
    check(r.status_code == 200 and r.headers["Content-Type"] == "application/zip", r.status_code)
    zf = zipfile.ZipFile(io.BytesIO(r.content))
    names = zf.namelist()
    check("config.json" in names and any(n.startswith("calibrations/cam0/") for n in names), names)
    exported = r.content
    cfg = json.loads(zf.read("config.json"))
    cams = cfg.get("cameras", {})
    check("tracking" in cams.get("cam0", {}) and "enabled" in cams["cam0"]["tracking"], "tracking config exported")
    # change something, then import the export back
    d.put("/settings", {"hostname": "changed"})
    check(d.put("/cameras/cam0/config", {"tracking": {"scanBands": 7}}).status_code == 200, "tracking change")
    r = d.post("/system/import", data=exported, headers={"Content-Type": "application/zip"})
    check(r.status_code == 200, r.text)
    check(d.get("/settings").json()["hostname"] != "changed", "import restored settings")
    check(d.get("/cameras/cam0").json()["config"]["tracking"]["scanBands"] ==
          cams["cam0"]["tracking"]["scanBands"], "import restored the tracking config")
    check(d.post("/system/import", data=b"not a zip").status_code == 400, "bad zip 400")
    bad = io.BytesIO()
    with zipfile.ZipFile(bad, "w") as z:
        z.writestr("config.json", json.dumps({"schemaVersion": 1, "settings": {"teamNumber": "abc"}}))
    check(d.post("/system/import", data=bad.getvalue()).status_code == 400, "invalid config in zip 400")
    # A refused archive changes nothing, also not the files next to its config.json.
    with open(os.path.join(os.path.dirname(__file__), "../resources/fields/2026-rebuilt-welded.json"), "rb") as f:
        layout = f.read()
    for cfg in ({"schemaVersion": 1, "settings": {"teamNumber": "abc"}}, {"schemaVersion": "1"}):
        bad = io.BytesIO()
        with zipfile.ZipFile(bad, "w") as z:
            z.writestr("config.json", json.dumps(cfg))
            z.writestr("fields/from-bad-zip.json", layout)
        r = d.post("/system/import", data=bad.getvalue())
        check(r.status_code == 400, f"{cfg}: {r.status_code} {r.text}")
        check(d.get("/fields/from-bad-zip").status_code == 404, "layout of a refused archive was stored")
    d.wait_streaming("cam0", 30)
    return f"{len(names)} files"


def api_errors(d):
    for path in ("/nope", "/cameras/nope", "/recordings/nope", "/fields/nope", "/cameras/nope/calibrations"):
        r = d.get(path)
        check(r.status_code == 404 and r.json()["error"]["code"], f"{path}: {r.status_code}")
    r = d.req("PUT", "/settings", data="{not json")
    check(r.status_code == 400 and r.json()["error"]["code"] == "bad_json", r.text)
    r = d.put("/settings", [1, 2])
    check(r.status_code == 400, "array body")
    r = d.put("/settings", {"teamNumber": "x"})
    check(r.status_code == 400 and "teamNumber" in r.json()["error"]["message"], r.text)
    for team in (0, 25600):
        r = d.put("/settings", {"teamNumber": team})
        check(r.status_code == 400 and "teamNumber" in r.json()["error"]["message"], r.text)
    before = d.get("/settings").json()["ntServer"]
    for bad, why in (("10.2.54.256", "IPv4"), ("10.2.54", "IPv4"), ("10.2.54.2:0", "port"), ("robot:99999", "port"),
                     ("::1", "brackets"), ("robot local", "character"), ("-robot.local", "'-'")):
        r = d.put("/settings", {"ntServer": bad})
        msg = r.json()["error"]["message"] if r.status_code == 400 else ""
        check(r.status_code == 400 and "ntServer" in msg and why in msg, f"{bad!r}: {r.status_code} {r.text}")
    check(d.get("/settings").json()["ntServer"] == before, "rejected ntServer left the setting unchanged")
    r = d.post("/system/reboot")
    check(r.status_code == 403, f"reboot as non-root must be 403 ({r.status_code})")
    check(d.post("/debug/fault", {}).status_code == 404, "fault endpoint absent without the flag")
    r = requests_get(d, "/")
    check(r.status_code == 200 and b"Orion" in r.content, "dashboard")
    r = requests_get(d, "/some/client/route")
    check(r.status_code == 200 and b"<html" in r.content.lower(), "SPA fallback")
    return "clean 4xx everywhere"


def dashboard_serving(d):
    """Every file of the dashboard embedded at CMake configure time is served byte-identical with the
    right MIME type and cache policy; client routes fall back to index.html, missing files do not."""
    import mimetypes  # noqa: PLC0415
    root = os.path.join(os.path.dirname(os.path.abspath(__file__)), "..", "..")
    dist = os.path.join(root, "web", "dist")
    if not os.path.exists(os.path.join(dist, "index.html")):
        dist = os.path.join(root, "daemon", "resources", "placeholder")
    files = sorted(os.path.relpath(os.path.join(a, f), dist) for a, _, fs in os.walk(dist) for f in fs)
    want_mime = {".html": "text/html", ".js": "text/javascript", ".css": "text/css", ".svg": "image/svg+xml",
                 ".woff2": "font/woff2", ".png": "image/png", ".json": "application/json", ".ico": "image/x-icon"}
    for rel in files:
        url = "/" + rel.replace(os.sep, "/")
        r = requests_get(d, url)
        with open(os.path.join(dist, rel), "rb") as f:
            body = f.read()
        check(r.status_code == 200 and r.content == body,
              f"{url}: {r.status_code}, {len(r.content)} vs {len(body)} bytes — binary built before this web/dist? "
              "re-run cmake and rebuild oriond")
        ext = os.path.splitext(rel)[1]
        if ext in want_mime:
            check(r.headers["Content-Type"].startswith(want_mime[ext]), f"{url}: Content-Type {r.headers['Content-Type']}")
        cc = r.headers.get("Cache-Control", "")
        if rel.startswith("assets" + os.sep):
            check("immutable" in cc and "max-age=31536000" in cc, f"{url}: Cache-Control {cc!r}")
        else:
            check(cc == "no-cache", f"{url}: Cache-Control {cc!r}")
    index = open(os.path.join(dist, "index.html"), "rb").read()
    for route in ("/", "/cameras/cam0", "/settings/network"):
        r = requests_get(d, route)
        check(r.status_code == 200 and r.content == index and r.headers["Content-Type"].startswith("text/html")
              and r.headers.get("Cache-Control") == "no-cache", f"SPA route {route}")
    for missing in ("/assets/nope-123.js", "/favicon-missing.png"):
        r = requests_get(d, missing)
        check(r.status_code == 404 and r.headers["Content-Type"].startswith("application/json"), f"{missing}: {r.status_code}")
    r = requests_get(d, "/api/v1/nope")
    check(r.status_code == 404 and r.json()["error"]["code"] == "not_found", "unknown API path -> JSON 404")
    return f"{len(files)} files from {os.path.relpath(dist, root)} byte-identical; MIME, cache headers, SPA fallback OK"


def requests_get(d, path):
    import requests
    return requests.get(f"http://127.0.0.1:{d.port}{path}", timeout=5)


# ---------------------------------------------------------------------------------------------
# Temporal tag tracking
TRACKING_DEFAULT_KEYS = ("enabled", "fullScanInterval", "scanBands", "bandOverlapPx", "roiMargin", "velocityMargin",
                         "minRoiPx", "maxRois", "maxRoiAreaFraction", "maxFrameWork", "strictRerun", "lostSearchPx",
                         "maxFrameGapUs", "maxMissedFrames", "mapGuided", "hintMotionMargin", "maxHintWork",
                         "hintedScanBands", "hintSuspendFrames", "mapPosSigmaM", "mapYawSigmaDeg", "mapTrusted",
                         "trustedFullScanInterval")


def tracking_status(d, cam):
    return d.cam_status(cam)["tracking"]


def set_tracking(d, cam, **kv):
    r = d.put(f"/cameras/{cam}/config", {"tracking": kv})
    check(r.status_code == 200, r.text)
    return r.json()


def tracking_toggle(d, nt):
    cfg = d.get("/cameras/cam0").json()["config"]
    check(set(TRACKING_DEFAULT_KEYS) <= set(cfg["tracking"]), f"tracking config fields {cfg['tracking']}")
    st = tracking_status(d, "cam0")
    for k in ("available", "enabled", "mode", "lastFallbackReason", "trackedFraction", "meanPixelFraction", "numTracks",
              "fullScansPerS", "newTags", "resets", "lastResetReason", "detectUs"):
        check(k in st, f"tracking status field {k}")
    available = st["available"]
    # invalid values: 400 naming the field, nothing changed
    for k, v in (("scanBands", 99), ("maxRoiAreaFraction", 0), ("enabled", "no"), ("maxFrameGapUs", 5)):
        r = d.put("/cameras/cam0/config", {"tracking": {k: v}})
        check(r.status_code == 400 and f"tracking.{k}" in r.json()["error"]["message"], f"{k}={v}: {r.text}")
    r = d.put("/cameras/cam0/config", {"tracking": {"scanBands": 99}})
    check(r.json()["error"]["message"] == "tracking.scanBands: must be an integer in [0, 64]", r.text)
    r = d.put("/cameras/cam0/config", {"tracking": {"maxRoiAreaFraction": 2}})
    check(r.json()["error"]["message"] == "tracking.maxRoiAreaFraction: must be in [0.01, 1]", r.text)
    check(d.get("/cameras/cam0").json()["config"]["tracking"] == cfg["tracking"], "rejected change left config as is")
    mode_sub = nt.generic_sub("/orion/front/tracking_mode", "string")
    t0 = d.truth("cam0")["t0MonoUs"]
    rc0 = d.cam_status("cam0")["counters"]["reconnects"]
    resets0 = st["resets"]
    out = []
    for rnd in range(2):
        set_tracking(d, "cam0", enabled=False)
        tt = time.time()
        s = wait_for(lambda: (lambda t: not t["enabled"] and t["mode"] == "full" and t["lastFallbackReason"] == "disabled"
                              and t)(tracking_status(d, "cam0")), 3, 0.02, what="tracking off")
        t_off = time.time() - tt
        time.sleep(1.2)
        s = tracking_status(d, "cam0")
        check(s["trackedFraction"] == 0 and abs(s["meanPixelFraction"] - 1.0) < 1e-6, f"off: {s}")
        check(s["detectUs"]["tracked"] is None or s["detectUs"]["tracked"]["n"] < 400, "off: no new tracked frames")
        set_tracking(d, "cam0", enabled=True)
        tt = time.time()
        if available:
            s = wait_for(lambda: (lambda t: t["enabled"] and t["mode"] in ("tracked", "full", "fallback_full") and
                                  t["lastFallbackReason"] != "disabled" and t)(tracking_status(d, "cam0")), 3, 0.02,
                         what="tracking on")
            time.sleep(1.2)
            s = tracking_status(d, "cam0")
            check(s["trackedFraction"] > 0.3, f"tracking on but only {s['trackedFraction']} of frames tracked: {s}")
        else:
            s = wait_for(lambda: (lambda t: t["enabled"] and t["lastFallbackReason"] == "unsupported" and t)(
                tracking_status(d, "cam0")), 3, 0.02, what="tracking on (stand-in)")
        t_on = time.time() - tt
        out.append(f"off in {t_off:.2f}s, on in {t_on:.2f}s")
    st = tracking_status(d, "cam0")
    check(st["resets"] >= resets0 + 4 and st["lastResetReason"] == "tracking_config", f"resets {st}")
    check(d.truth("cam0")["t0MonoUs"] == t0 and d.cam_status("cam0")["counters"]["reconnects"] == rc0,
          "toggling tracking must not restart capture")
    modes = {v.value for v in mode_sub.readQueue()}
    check("full" in modes, f"NT tracking_mode values {modes}")
    if available:
        check("tracked" in modes, f"NT tracking_mode values {modes}")
    else:
        raise NotTestable("tracking implementation not linked yet (status tracking.available=false): config, "
                          "validation, live toggle without restart, status / NT / SSE fields verified "
                          f"({'; '.join(out)}); tracked frames could not be observed")
    # The whole-pattern detector scans every frame in full; the tracking setting is kept for when it is off.
    for on in (True, False):
        r = d.put("/cameras/cam0/config", {"detector": {"patternFit": on}})
        check(r.status_code == 200, f"patternFit={on}: {r.text}")
        wait_for(lambda: (lambda t: t["enabled"] != on and (t["mode"] == "full") >= on)(tracking_status(d, "cam0")), 3, 0.02,
                 what=f"patternFit={on}: tracking {'off' if on else 'back on'}")
        time.sleep(1.2)
        s = tracking_status(d, "cam0")
        check(s["trackedFraction"] == 0 if on else s["trackedFraction"] > 0.3, f"patternFit={on}: {s}")
    check(d.get("/cameras/cam0").json()["config"]["tracking"]["enabled"], "patternFit must not change the tracking setting")
    return f"{'; '.join(out)}; NT modes {sorted(modes)}; {st['resets'] - resets0} resets (tracking_config)"


def collect_obs(sub, seconds):
    sub.readQueue()
    out = []
    end = time.time() + seconds
    while time.time() < end:
        out.extend(sub.readQueue())
        time.sleep(0.05)
    out.extend(sub.readQueue())
    return [decode_obs(bytes(v.value)) for v in out]


def _err_stats(obs, t, off_true):
    ts, pos = [], []
    for o in obs:
        ts.append(abs(o.capture_time_us - (t["t0MonoUs"] + o.frame_seq * t["periodUs"] + off_true)))
        if o.pose_valid:
            p = t["robotPoses"][o.frame_seq % t["frames"]]
            pos.append(math.hypot(o.pose[0] - p[0], o.pose[1] - p[1]))
    return quantile(ts, 0.5), quantile(pos, 0.5) if pos else float("nan"), len(pos)


def _drops(on, ref, n):
    """(seq, id) of tags reported on the previous frame with tracking on, seen by the full-frame
    run on this frame, but missing with tracking on."""
    out, prev = [], None
    for o in on:
        r = ref.get(o.frame_seq % n)
        if r is not None and prev is not None:
            a = {g["id"] for g in o.tags}
            out += [(o.frame_seq, tid) for tid in ({g["id"] for g in r.tags} - a) & {g["id"] for g in prev.tags}]
        prev = o
    return out


def tracking_equivalence(d, nt, cam, nick, label=None, strict_check=False):
    """Same synthetic loop with tracking on and off. Frame k of the loop is the identical image in
    both runs, so every tag reported in both must have bit-identical corners and the same pose.
    Default lost-tag policy: a tag tracked on the previous call may be missing for a frame only if
    the library counted it as lost (TrackingStatus.lostTags). strictRerun (strict_check): never."""
    t = d.truth(cam)
    secs = 1.3 * t["frames"] * t["periodUs"] / 1e6 + 0.5
    sub = nt.raw_sub(f"/orion/{nick}/observation")
    set_tracking(d, cam, enabled=True, strictRerun=False)
    time.sleep(0.5)
    lost0 = tracking_status(d, cam)["lostTags"]
    on = collect_obs(sub, secs)
    st_on = tracking_status(d, cam)
    lost = st_on["lostTags"] - lost0
    strict_on = None
    if strict_check:
        set_tracking(d, cam, strictRerun=True)
        time.sleep(0.5)
        strict_on = collect_obs(sub, secs)
        set_tracking(d, cam, strictRerun=False)
    set_tracking(d, cam, enabled=False)
    wait_for(lambda: tracking_status(d, cam)["lastFallbackReason"] == "disabled", 3, 0.02, what="tracking off")
    time.sleep(0.3)
    off = collect_obs(sub, secs)
    st_off = tracking_status(d, cam)
    set_tracking(d, cam, enabled=True)
    n = t["frames"]
    ref = {}
    for o in off:
        ref[o.frame_seq % n] = o
    check(len(ref) > 0.8 * n, f"off run covered {len(ref)}/{n} loop frames")
    compared = same_set = delayed = 0
    corner_mismatch, dropped, pose_diff = [], [], 0.0
    prev = None
    for o in on:
        r = ref.get(o.frame_seq % n)
        if r is not None:
            compared += 1
            a = {g["id"]: g["corners"] for g in o.tags}
            b = {g["id"]: g["corners"] for g in r.tags}
            for tid in a.keys() & b.keys():
                if a[tid] != b[tid]:
                    corner_mismatch.append((o.frame_seq, tid))
            check(not (a.keys() - b.keys()), f"seq {o.frame_seq}: tags {sorted(a.keys() - b.keys())} reported only "
                                             "with tracking on")
            if prev is not None:
                was = {g["id"] for g in prev.tags}
                for tid in (b.keys() - a.keys()) & was:
                    dropped.append((o.frame_seq, tid))
            missing = b.keys() - a.keys()
            if missing:
                delayed += 1
            else:
                same_set += 1
                if o.pose_valid and r.pose_valid:
                    pose_diff = max(pose_diff, max(abs(x - y) for x, y in zip(o.pose, r.pose)))
                check(o.pose_valid == r.pose_valid, f"seq {o.frame_seq}: pose validity differs")
        prev = o
    check(compared > 0.8 * n, f"only {compared} comparable frames")
    check(not corner_mismatch, f"corners differ with tracking on: {corner_mismatch[:5]}")
    check(len(dropped) <= lost, f"{len(dropped)} tracked tags missing for a frame but only {lost} counted as lost "
                                f"(lostTags): {dropped[:5]}")
    strict_note = ""
    if strict_on is not None:
        sd = _drops(strict_on, ref, n)
        check(not sd, f"strictRerun: tracked tags dropped: {sd[:5]}")
        strict_note = f"; strictRerun: 0 dropped over {len(strict_on)} frames"
    check(pose_diff < 1e-9, f"pose differs by {pose_diff} on frames with identical tags")
    off_true = nt.offset_from_mono()
    ts_on, pos_on, _ = _err_stats(on, t, off_true)
    ts_off, pos_off, _ = _err_stats(off, t, off_true)
    check(abs(pos_on - pos_off) < 0.005, f"pose error med on {pos_on:.4f} m vs off {pos_off:.4f} m")
    check(abs(ts_on - ts_off) < 100, f"timestamp error med on {ts_on:.0f} vs off {ts_off:.0f} µs")
    key = label or cam
    METRICS.setdefault("tracking", {})[key] = {
        "available": st_on["available"], "compared_frames": compared, "delayed_first_sighting_frames": delayed,
        "dropped_one_frame": len(dropped), "lost_tags": lost,
        "tracked_fraction_on": st_on["trackedFraction"], "mean_pixel_fraction_on": st_on["meanPixelFraction"],
        "detect_us_on": st_on["detectUs"], "detect_us_off": st_off["detectUs"],
        "pos_err_med_m": [round(pos_on, 4), round(pos_off, 4)], "ts_err_med_us": [round(ts_on, 1), round(ts_off, 1)]}
    msg = (f"{compared} frames compared: corners bit-identical, {len(dropped)} tracked tags missing for a frame "
           f"(all counted in lostTags, {lost}){strict_note}, {delayed} frames with a "
           f"delayed first sighting; pose err med {pos_on * 100:.2f} / {pos_off * 100:.2f} cm, ts err med "
           f"{ts_on:.0f} / {ts_off:.0f} µs (on / off); tracked {st_on['trackedFraction']}, pixel fraction "
           f"{st_on['meanPixelFraction']}")
    if not st_on["available"]:
        raise NotTestable("tracking implementation not linked yet: both runs were full-frame, so this only shows the "
                          "harness works; " + msg)
    return msg


def tracking_sweep(d, nt):
    d.add_synthetic("cam2", "sweep", scene="sweep", fmt="MJPG", w=1280, h=720, fps=60, query="?frames=180",
                    r2c={"x": 0.3, "y": 0.0, "z": 0.5, "rollDeg": 0, "pitchDeg": -10, "yawDeg": 0})
    try:
        d.calibrate_from_truth("cam2")
        d.wait_streaming("cam2", 60)
        time.sleep(1.0)
        return tracking_equivalence(d, nt, "cam2", "sweep", label="sweep")
    finally:
        d.req("DELETE", "/cameras/cam2")


# ---------------------------------------------------------------------------------------------
# Map-guided detection
class RobotStatePublisher:
    """Plays the robot: publishes /orion/robot/pose (and/or /orion/robot/heading) at ~200 Hz from the
    synthetic camera's ground truth (frame k: mid-exposure t0 + k*period, pose robotPoses[k % frames]),
    timestamped in the server time base and flushed, like orionlib. `pose_offset` = (dx, dy, dyaw)
    added to the published pose (a wrong pose)."""

    def __init__(self, nt, truth, pose=True, heading=True, pose_offset=(0.0, 0.0, 0.0)):
        self.nt, self.t = nt, truth
        self.pose_offset = pose_offset
        inst = nt.inst
        opts = nt.ntcore.PubSubOptions(sendAll=True)
        self.pub_pose = inst.getDoubleArrayTopic("/orion/robot/pose").publish(opts) if pose else None
        self.pub_head = inst.getDoubleArrayTopic("/orion/robot/heading").publish(opts) if heading else None
        self.off = nt.offset_from_mono()
        self.stop_ev = threading.Event()
        self.th = threading.Thread(target=self._run, daemon=True)
        self.th.start()

    def planar(self, mono):
        t = self.t
        f = (mono - t["t0MonoUs"]) / t["periodUs"]
        k = math.floor(f)
        a = t["robotPoses"][k % t["frames"]]
        b = t["robotPoses"][(k + 1) % t["frames"]]

        def p(v):
            w, x, y, z = v[3:7]
            return v[0], v[1], math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
        pa, pb = p(a), p(b)
        fr = f - k
        dyaw = (pb[2] - pa[2] + math.pi) % (2 * math.pi) - math.pi
        dt = t["periodUs"] * 1e-6
        x = pa[0] + fr * (pb[0] - pa[0])
        y = pa[1] + fr * (pb[1] - pa[1])
        yaw = pa[2] + fr * dyaw
        return x, y, yaw, (pb[0] - pa[0]) / dt, (pb[1] - pa[1]) / dt, dyaw / dt

    def _run(self):
        while not self.stop_ev.is_set():
            m = mono_us()
            x, y, yaw, vx, vy, w = self.planar(m)
            ts = int(m + self.off)
            if self.pub_pose:
                dx, dy, dth = self.pose_offset
                self.pub_pose.set([x + dx, y + dy, yaw + dth, vx, vy, w], ts)
            if self.pub_head:
                self.pub_head.set([yaw, w], ts)
            self.nt.inst.flush()
            time.sleep(0.005)

    def close(self, keep):
        self.stop_ev.set()
        self.th.join()
        # closing a publisher would make ntcore drop the topic for the client; keep the handles alive
        keep.extend(p for p in (self.pub_pose, self.pub_head) if p)


_KEEP_PUBS = []


def map_status(d, cam="cam0"):
    return tracking_status(d, cam)["mapGuided"]


def sample_map(d, seconds, cam="cam0"):
    """Status mapGuided + meanPixelFraction samples every 100 ms."""
    out = []
    end = time.time() + seconds
    while time.time() < end:
        st = tracking_status(d, cam)
        out.append((st["mapGuided"], st["meanPixelFraction"], st["trackedFraction"]))
        time.sleep(0.1)
    return out


def hints_stub_marker():
    path = os.path.join(os.path.dirname(os.path.abspath(__file__)), "../../detector/src/tracking.cpp")
    try:
        return "STUB (map-guided hints not implemented yet)" in open(path).read()
    except OSError:
        return False


def map_guided_robot_pose(d, nt):
    t = d.truth("cam0")
    st = tracking_status(d, "cam0")
    check(st["mapGuided"]["enabled"], f"mapGuided on by default: {st['mapGuided']}")
    cfg = d.get("/cameras/cam0").json()["config"]["tracking"]
    check(cfg.get("mapGuided") is True, "config tracking.mapGuided default true")
    # No /orion/robot/pose published yet: never robot_pose (vision_gyro only if a heading is around).
    check(map_status(d)["source"] in ("none", "vision_gyro"), f"no robot pose -> {map_status(d)}")
    set_tracking(d, "cam0", mapGuided=False)
    time.sleep(1.0)
    off = sample_map(d, 3.0)
    check(all(m["source"] == "none" and m["hints"] == 0 and not m["enabled"] for m, _, _ in off), "mapGuided off: no hints")
    set_tracking(d, "cam0", mapGuided=True)
    pub = RobotStatePublisher(nt, t, pose=True, heading=True)
    sse = Sse(d.base + "/events")
    try:
        wait_for(lambda: map_status(d)["source"] == "robot_pose", 5, 0.05, what="source robot_pose")
        time.sleep(1.0)
        on = sample_map(d, 3.0)
        srcs = [m["source"] for m, _, _ in on]
        check(srcs.count("robot_pose") >= 0.9 * len(srcs), f"source robot_pose on {srcs.count('robot_pose')}/{len(srcs)}")
        check(all(m["hints"] > 0 for m, _, _ in on if m["source"] == "robot_pose"), "hints > 0 with a robot pose")
        hf = on[-1][0]["hintedFraction"]
        check(hf is not None and hf > 0.9, f"hinted fraction {hf}")
        # Hints must be where the tags are: frame events carry them; compare with the detections.
        frames = [f for f in sse.of("frame") if f["camera"] == "cam0" and f.get("mapGuided")]
        check(frames, "frame events with mapGuided")
        hint_err = []
        for f in frames:
            mg = f["mapGuided"]
            check(set(mg) >= {"source", "hints", "hintUs", "hintsAccepted", "hintedTracks", "hintRois", "hintNewTags",
                              "residualPx", "confirmed", "suspended"}, f"frame mapGuided keys {sorted(mg)}")
            if mg["source"] != "robot_pose":
                continue
            hints = {h["id"]: h for h in mg["hints"]}
            for tg in f["tags"]:
                h = hints.get(tg["id"])
                if h:
                    hint_err.append(max(math.hypot(a[0] - b[0], a[1] - b[1]) for a, b in zip(h["corners"], tg["corners"])))
        check(len(hint_err) > 20, f"{len(hint_err)} detections with a hint")
        # Ground-truth pose, interpolated in time: hints should land within a few px of the detections
        # (the robot pose and the frame's capture time are both exact in the synthetic scene).
        med_hint_err = quantile(hint_err, 0.5)
        check(med_hint_err < 5.0, f"median hint-to-detection corner distance {med_hint_err:.2f} px")
        accepted = sum(m["hintsAccepted"] for m, _, _ in on)
        hinted_tracks = sum(m["hintedTracks"] for m, _, _ in on)
        stub = accepted == 0
        # Observations: tracking on (with hints) vs off must still be bit-identical, poses unchanged.
        eq = tracking_equivalence(d, nt, "cam0", "front", label="map_guided_robot_pose")
        pf_on = [p for _, p, _ in on if p is not None]
        pf_off = [p for _, p, _ in off if p is not None]
        mean_on, mean_off = sum(pf_on) / len(pf_on), sum(pf_off) / len(pf_off)
        METRICS.setdefault("map_guided", {})["robot_pose"] = {
            "hints_per_frame": round(sum(m["hints"] for m, _, _ in on) / len(on), 2), "hints_accepted_sum": accepted,
            "hinted_tracks_sum": hinted_tracks, "mean_pixel_fraction_hints": round(mean_on, 4),
            "mean_pixel_fraction_no_hints": round(mean_off, 4), "detector_hints": "stub" if stub else "implemented",
            "stub_marker_in_source": hints_stub_marker(), "hint_corner_err_px_med": round(med_hint_err, 3),
            "hint_corner_err_px_p95": round(quantile(hint_err, 0.95), 3)}
        msg = (f"robot_pose on {srcs.count('robot_pose')}/{len(srcs)} samples, ~{METRICS['map_guided']['robot_pose']['hints_per_frame']} "
               f"hints/frame, hint-to-detection corner distance median {med_hint_err:.2f} px; pixel fraction {mean_on:.3f} with hints vs {mean_off:.3f} without; {eq}")
        if stub:
            raise NotTestable("detector ignores hints (stub: hintsAccepted stays 0; source marker "
                              f"{'present' if hints_stub_marker() else 'absent'}): hint generation, status and exact "
                              "observations verified, hinted-track and pixel-fraction assertions skipped; " + msg)
        check(hinted_tracks > 0, f"hinted tracks {hinted_tracks}")
        check(mean_on <= mean_off + 0.02, f"pixel fraction with hints {mean_on:.3f} worse than without {mean_off:.3f}")
        return msg
    finally:
        sse.stop_flag = True
        pub.close(_KEEP_PUBS)


def map_trusted(d, nt):
    t = d.truth("cam0")
    cfg = d.get("/cameras/cam0").json()["config"]["tracking"]
    check(cfg.get("mapTrusted") is False and cfg.get("trustedFullScanInterval") == 30, f"mapTrusted defaults: {cfg}")
    mg = map_status(d)
    check(mg.get("trusted") is False and mg.get("lastFrameTrusted") is False, f"trust off by default: {mg}")
    sub = nt.raw_sub("/orion/front/observation")
    off_true = nt.offset_from_mono()
    pub = RobotStatePublisher(nt, t, pose=True, heading=True)
    sse = Sse(d.base + "/events")
    try:
        wait_for(lambda: map_status(d)["source"] == "robot_pose", 5, 0.05, what="source robot_pose")
        time.sleep(1.0)
        guided = sample_map(d, 3.0)
        obs_g = collect_obs(sub, 2.0)
        set_tracking(d, "cam0", mapTrusted=True)
        try:
            check(map_status(d)["trusted"] is True, "status trusted after PUT")
            time.sleep(1.5)
            n0 = len(sse.events)
            trusted = sample_map(d, 3.0)
            obs_t = collect_obs(sub, 2.0)
            with sse.lock:
                frames = [e[2] for e in sse.events[n0:] if e[1] == "frame" and e[2]["camera"] == "cam0"]
        finally:
            set_tracking(d, "cam0", mapTrusted=False)
        pf_g = [p for _, p, _ in guided if p is not None]
        pf_t = [p for _, p, _ in trusted if p is not None]
        mean_g, mean_t = sum(pf_g) / len(pf_g), sum(pf_t) / len(pf_t)
        tf = [m["trustedFraction"] for m, _, _ in trusted if m["trustedFraction"] is not None]
        mean_tf = sum(tf) / len(tf) if tf else 0.0
        breaks = trusted[-1][0]["trustBreaks"] - guided[-1][0]["trustBreaks"]
        reasons = sorted({m["lastBreakReason"] for m, _, _ in trusted})
        check(frames and all("trusted" in f["mapGuided"] and "breakReason" in f["mapGuided"] for f in frames),
              "frame events carry mapGuided.trusted / breakReason")
        # Poses keep publishing and stay accurate.
        valid_t = [o for o in obs_t if o.pose_valid]
        check(len(valid_t) > 0.9 * len(obs_t) and len(obs_t) > 90, f"{len(valid_t)}/{len(obs_t)} valid poses while trusted")
        _, pos_g, _ = _err_stats(obs_g, t, off_true)
        _, pos_t, _ = _err_stats(obs_t, t, off_true)
        check(pos_t < 0.01, f"pose error median {pos_t:.4f} m while trusted")
        METRICS.setdefault("map_guided", {})["trusted"] = {
            "mean_pixel_fraction_map_guided": round(mean_g, 4), "mean_pixel_fraction_trusted": round(mean_t, 4),
            "trusted_fraction": round(mean_tf, 3), "trust_breaks": breaks, "break_reasons": reasons,
            "pos_err_med_m": [round(pos_g, 4), round(pos_t, 4)], "valid_poses": [len(valid_t), len(obs_t)]}
        msg = (f"pixel fraction {mean_t:.3f} trusted vs {mean_g:.3f} map-guided alone; trusted on {mean_tf:.0%} of "
               f"frames, {breaks} trust breaks (last reasons {reasons}); {len(valid_t)}/{len(obs_t)} valid poses, "
               f"pose err med {pos_t * 100:.2f} cm (map-guided {pos_g * 100:.2f} cm)")
        if mean_tf == 0:
            raise NotTestable("detector does not run map-trusted frames yet (trustedFraction 0): config, status and "
                              "frame fields verified, pixel-fraction assertion pending; " + msg)
        check(mean_t < mean_g, f"pixel fraction trusted {mean_t:.3f} not below map-guided {mean_g:.3f}")
        return msg
    finally:
        sse.stop_flag = True
        pub.close(_KEEP_PUBS)
        time.sleep(1.2)


def map_guided_fallbacks(d, nt):
    t = d.truth("cam0")
    out = []
    # vision_gyro: only the heading is published; the camera's own last pose is turned by the gyro.
    pub = RobotStatePublisher(nt, t, pose=False, heading=True)
    try:
        time.sleep(1.5)   # the robot_pose samples of the previous case age out of the 1 s buffer
        wait_for(lambda: map_status(d)["source"] == "vision_gyro", 5, 0.05, what="source vision_gyro")
        s = sample_map(d, 2.0)
        srcs = [m["source"] for m, _, _ in s]
        check(srcs.count("vision_gyro") >= 0.8 * len(srcs), f"vision_gyro on {srcs.count('vision_gyro')}/{len(srcs)}: {srcs}")
        check(all(m["hints"] > 0 for m, _, _ in s if m["source"] == "vision_gyro"), "hints > 0 (vision_gyro)")
        out.append(f"vision_gyro on {srcs.count('vision_gyro')}/{len(srcs)} samples, "
                   f"~{sum(m['hints'] for m, _, _ in s) / len(s):.1f} hints/frame")
    finally:
        pub.close(_KEEP_PUBS)
    # Wrong pose: 2 m and 30 deg off. Hints go to the wrong places; observations must not change.
    pub = RobotStatePublisher(nt, t, pose=True, heading=True, pose_offset=(2.0, 0.0, math.radians(30)))
    try:
        wait_for(lambda: map_status(d)["source"] == "robot_pose", 5, 0.05, what="source robot_pose (wrong pose)")
        time.sleep(0.5)
        s = sample_map(d, 2.0)
        eq = tracking_equivalence(d, nt, "cam0", "front", label="map_guided_wrong_pose")
        sus = max(m["suspended"] for m, _, _ in s)
        out.append(f"wrong pose: {eq}; max hints suspended {sus}")
    finally:
        pub.close(_KEEP_PUBS)
    time.sleep(1.2)
    return "; ".join(out)


def pose_covariance(d, nt):
    sub = nt.raw_sub("/orion/front/observation")
    sse = Sse(d.base + "/events")
    try:
        sub.readQueue()
        raw = []
        end = time.time() + 2.0
        while time.time() < end:
            raw += [bytes(v.value) for v in sub.readQueue()]
            time.sleep(0.05)
        obs = [decode_obs(b) for b in raw]
        valid = [o for o in obs if o.pose_valid]
        check(len(valid) > 50, f"{len(valid)} valid poses")
        cov = [o for o in valid if o.flags & 32]
        check(len(cov) > 0.9 * len(valid), f"COVARIANCE on {len(cov)}/{len(valid)} valid poses")
        bad = [o.std for o in cov if not all(0.005 * (1 - 1e-6) <= sd <= 1000 * (1 + 1e-6) for sd in o.std)]   # f32 on the wire
        check(not bad, f"std devs outside [0.005, 1000]: {bad[:3]}")
        corr_seen = 0
        for b in raw:
            flags = b[1]
            cxy, cxt, cyt, res = struct.unpack_from("<hhhH", b, 32)   # the header's former reserved bytes
            check(res == 0, "reserved u16 = 0")
            if not flags & 32:
                check((cxy, cxt, cyt) == (0, 0, 0), "corr_* = 0 without COVARIANCE")
                continue
            check(-32767 <= min(cxy, cxt, cyt) and max(cxy, cxt, cyt) <= 32767, "corr range")
            corr_seen += (cxy != 0)
            if flags & 8:
                check(cxt == 0 and cyt == 0, "heading-constrained: yaw correlations 0")
        frames = [f for f in sse.of("frame") if f["camera"] == "cam0" and f.get("robotPose")]
        check(frames, "frame events with a robot pose")
        for f in frames:
            rp = f["robotPose"]
            c, sd = rp["covariance"], rp["stdDevs"]
            check(rp["covarianceValid"] is True and len(c) == 3 and all(len(row) == 3 for row in c), f"JSON covariance {rp}")
            for i in range(3):
                check(abs(c[i][i] - sd[i] ** 2) <= 1e-9 * max(1.0, sd[i] ** 2), "covariance diagonal = stdDevs^2")
                for k in range(3):
                    check(c[i][k] == c[k][i] and abs(c[i][k]) <= sd[i] * sd[k] * (1 + 1e-12), "covariance symmetric, |corr|<=1")
        sds = [x for f in frames for tg in f["tags"] for x in tg["cornerSd"]]
        check(sds and all(0 < x < 10 for x in sds), f"cornerSd {sds[:8]}")
        med_sd = quantile([o.std[0] for o in cov], 0.5)
        # weightedSolve off: no COVARIANCE, corr = 0, covarianceValid false.
        r = d.put("/cameras/cam0/config", {"pose": {"weightedSolve": False}})
        check(r.status_code == 200, r.text)
        try:
            time.sleep(0.5)
            n0 = len(sse.events)
            sub.readQueue()
            raw_off = []
            end = time.time() + 1.5
            while time.time() < end:
                raw_off += [bytes(v.value) for v in sub.readQueue()]
                time.sleep(0.05)
            off = [decode_obs(b) for b in raw_off]
            check(any(o.pose_valid for o in off), "poses with weightedSolve off")
            check(all(not (o.flags & 32) and struct.unpack_from("<hhh", b, 32) == (0, 0, 0) for o, b in zip(off, raw_off)),
                  "weightedSolve off: COVARIANCE clear, corr 0")
            with sse.lock:
                fr_off = [e[2] for e in sse.events[n0:] if e[1] == "frame" and e[2]["camera"] == "cam0" and e[2]["robotPose"]]
            check(fr_off and all(not f["robotPose"]["covarianceValid"] for f in fr_off), "covarianceValid false when off")
        finally:
            d.put("/cameras/cam0/config", {"pose": {"weightedSolve": True}})
        METRICS["pose_covariance"] = {"covariance_fraction": round(len(cov) / len(valid), 3),
                                      "median_std_x_m": round(med_sd, 5), "packets_with_corr_xy": corr_seen,
                                      "corner_sd_px": [round(min(sds), 3), round(quantile(sds, 0.5), 3), round(max(sds), 3)]}
        return (f"COVARIANCE on {len(cov)}/{len(valid)} valid poses, median std_x {med_sd * 1000:.1f} mm, corr_xy "
                f"non-zero on {corr_seen}/{len(raw)} packets; JSON cornerSd {min(sds):.3f}..{max(sds):.3f} px; "
                f"weightedSolve off -> flag clear, corr 0, covarianceValid false ({len(off)} packets)")
    finally:
        sse.stop_flag = True


def check_sse(sse):
    names = {}
    for _, n, _ in sse.events:
        names[n] = names.get(n, 0) + 1
    for n in ("status", "frame", "log", "recording", "calibration"):
        check(names.get(n, 0) > 0, f"no '{n}' events ({names})")
    st = sse.of("status")[-1]
    check("cameras" in st and "nt" in st, "status event payload")
    fr = sse.of("frame")[-1]
    check(isinstance(fr.get("trackingRois"), list) and all(len(q) == 4 for q in fr["trackingRois"]), "trackingRois rects")
    check(fr.get("trackingBand") is None or len(fr["trackingBand"]) == 4, "trackingBand rect")
    check(len(fr["trackingRois"]) == fr["trackingNumRois"], f"trackingNumRois {fr['trackingNumRois']} vs "
          f"{len(fr['trackingRois'])} rects ({fr['trackingMode']})")
    if any(f.get("trackingMode") == "tracked" for f in sse.of("frame")):
        check(any(f["trackingRois"] for f in sse.of("frame") if f.get("trackingMode") == "tracked"),
              "tracked frames carry their search windows")
    for k in ("camera", "frameSeq", "captureTimeUs", "width", "height", "tags", "robotPose", "timingsUs", "trackingMode",
              "pixelFraction", "trackingRois", "trackingBand", "trackingTracks", "trackingNumRois", "trackingBandIndex",
              "trackingLostTags", "trackingResearchRois", "mapGuided"):
        check(k in fr, f"FrameResult.{k}")
    check(fr["trackingResearchRois"] <= fr["trackingNumRois"], "re-search windows are among trackingRois")
    # frame events are decimated to <= Settings.network.sseFrameHz (default 10) per camera
    ts = [t for t, n, e in sse.events if n == "frame" and e["camera"] == "cam0"]
    if len(ts) > 20:
        rate = (len(ts) - 1) / (ts[-1] - ts[0])
        check(rate < 11, f"frame events at {rate:.1f} Hz (sseFrameHz 10)")
    return ", ".join(f"{k} {v}" for k, v in sorted(names.items()))


def persistence(d):
    before = d.get("/cameras/cam0").json()["config"]
    cals = d.get("/cameras/cam0/calibrations").json()
    rc = d.stop()
    check(rc == 0, f"SIGTERM exit code {rc}")
    d.start()
    after = d.get("/cameras/cam0").json()["config"]
    check(before == after, "camera config survives restart")
    check(d.get("/cameras/cam0/calibrations").json() == cals, "calibrations survive restart")
    check(d.get("/settings").json()["teamNumber"] == 9999, "settings survive restart")
    d.wait_streaming("cam0", 60)
    return "exit 0, config + calibrations intact"


def api_restart(d):
    pid = d.proc.pid
    up = d.status()["uptimeS"]
    r = d.post("/system/restart")
    check(r.status_code == 202, r.status_code)
    wait_for(lambda: d.status()["uptimeS"] < up, 20, 0.3, what="restarted daemon")
    check(d.proc.pid == pid and d.alive(), "same process re-executed")
    return "re-exec'd in place"


if __name__ == "__main__":
    sys.exit(main())
