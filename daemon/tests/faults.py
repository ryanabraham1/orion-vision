#!/usr/bin/env python3
"""oriond fault-injection suite.

Drives the real binary started with --enable-fault-injection (test-only FaultSource wrapper around
every camera source, storage hooks, /api/v1/debug/fault) against a pyntcore NT4 server, the Python
UDP time responder and a TCP proxy for network faults. Every scenario prints PASS / FAIL / N/T.

Groups: camera, NT, storage, power loss (kill -9), load (CPU hog, slow / many clients, soak),
API abuse, pose sanity.

    .deps/py/venv/bin/python daemon/tests/faults.py --binary build/daemon-host/daemon/oriond
    ... --only nt.          run the scenarios whose name contains "nt."
    ... --soak-seconds 60   shorter soak (default 600 = the required 10 minutes)
"""
from __future__ import annotations

import argparse
import concurrent.futures as cf
import io
import json
import math
import multiprocessing
import os
import random
import re
import shutil
import socket
import stat
import subprocess
import sys
import tempfile
import threading
import time

import requests

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from hlib import (Daemon, NotTestable, NtServer, Results, Sse, TcpProxy, UdpTimeServer, check, decode_obs,  # noqa: E402
                  finite_obs, free_port, mono_us, quantile, wait_for)

R = Results()
METRICS: dict = {}
W, H = 1280, 720          # main rig mode (two cameras at 60 fps)
R2C0 = {"x": 0.3, "y": 0.0, "z": 0.5, "rollDeg": 0, "pitchDeg": -10, "yawDeg": 0}
R2C1 = {"x": -0.3, "y": 0.1, "z": 0.45, "rollDeg": 0, "pitchDeg": -12, "yawDeg": 180}
OK_5XX = {501, 502, 503, 507}   # documented server-side statuses; anything else 5xx is a bug


# =============================================================================================
# Rig: daemon + robot (NT server, UDP time server) + optional proxy
# =============================================================================================
class Rig:
    def __init__(self, binary, work, name, cams=(), udp=True, proxy=False, nt=True, fault=True, nt_port=None):
        self.work = work
        self.nt = NtServer() if nt else None
        self.shift = 0                      # µs added to the UDP server's clock (clock-step faults)
        self.udp = UdpTimeServer(lambda: self.nt.server_now() + self.shift) if (udp and nt) else None
        self.udp_port = self.udp.port if self.udp else free_port(socket.SOCK_DGRAM)
        self.proxy = TcpProxy(self.nt.port) if (proxy and nt) else None
        data = os.path.join(work, name)
        os.makedirs(data, exist_ok=True)
        self.d = Daemon(binary, data, fault=fault, env={"ORION_TIMESYNC_PORT": str(self.udp_port)})
        self.d.start()
        if nt_port is None and self.nt:
            nt_port = self.proxy.port if self.proxy else self.nt.port
        if nt_port:
            r = self.d.put("/settings", {"ntServer": f"127.0.0.1:{nt_port}", "teamNumber": 9999})
            check(r.status_code == 200, r.text)
        self.nicks = {}
        self.subs = {}
        self.keep_alive = []                # NT publishers closed only at the end (see nt_malformed)
        for cam, nick, fmt, query, r2c in cams:
            self.add_cam(cam, nick, fmt, query, r2c)
        for cam in self.nicks:
            self.d.wait_streaming(cam, 90)

    def add_cam(self, cam, nick, fmt="MJPG", query="", r2c=None, w=W, h=H, fps=60, scene="field", calibrate=True):
        self.d.add_synthetic(cam, nick, scene=scene, fmt=fmt, w=w, h=h, fps=fps, query=query, r2c=r2c or R2C0)
        if calibrate:
            self.d.calibrate_from_truth(cam)
        self.nicks[cam] = nick
        if self.nt:
            self.subs[cam] = self.nt.raw_sub(f"/orion/{nick}/observation")

    def resubscribe(self):
        for cam, nick in self.nicks.items():
            self.subs[cam] = self.nt.raw_sub(f"/orion/{nick}/observation")

    def collect(self, cam, seconds):
        sub = self.subs[cam]
        sub.readQueue()
        out = []
        end = time.time() + seconds
        while time.time() < end:
            out.extend(sub.readQueue())
            time.sleep(0.05)
        out.extend(sub.readQueue())
        return [(v.serverTime, decode_obs(bytes(v.value))) for v in out]

    def wait_synced(self, source="udp", timeout=20):
        def ok():
            s = self.d.status()["nt"]
            return s["connected"] and s["timeSynced"] and (source is None or s["syncSource"] == source) and s
        return wait_for(ok, timeout, 0.1, what=f"NT connected + synced via {source}")

    def close(self):
        rc = None
        try:
            rc = self.d.stop() if self.d.alive() else None
        finally:
            if self.proxy:
                self.proxy.close()
            if self.udp:
                self.udp.close()
            if self.nt:
                for p in self.keep_alive:
                    p.close()
                self.nt.close()
        return rc


def audit(rig, cam, obs, truth=None, ts_med_us=500, ts_p99_us=2000, pos_max_m=1.0, min_obs=1, require_synced=True,
          extra_offset_us=0):
    """Invariants every observation must satisfy whatever the fault: finite values, NT timestamp ==
    capture time, synced => timestamp correct, valid pose => near the ground truth."""
    truth = truth or rig.d.truth(cam)
    off = rig.nt.offset_from_mono() + rig.shift + extra_offset_us
    check(len(obs) >= min_obs, f"{cam}: only {len(obs)} observations")
    errs, pos = [], []
    valid = 0
    for st, o in obs:
        check(finite_obs(o), f"{cam}: non-finite values in an observation (seq {o.frame_seq})")
        check(st == o.capture_time_us, f"{cam}: NT timestamp {st} != capture_time_us {o.capture_time_us}")
        if o.synced:
            errs.append(o.capture_time_us - (truth["t0MonoUs"] + o.frame_seq * truth["periodUs"] + off))
        if o.pose_valid:
            valid += 1
            p = truth["robotPoses"][o.frame_seq % truth["frames"]]
            pos.append(math.hypot(o.pose[0] - p[0], o.pose[1] - p[1]))
    if require_synced:
        check(len(errs) == len(obs), f"{cam}: {len(obs) - len(errs)}/{len(obs)} observations not TIME_SYNCED")
    st = {"n": len(obs), "synced": len(errs), "valid": valid}
    if errs:
        a = [abs(e) for e in errs]
        st.update(ts_med_us=round(quantile(a, 0.5)), ts_p99_us=round(quantile(a, 0.99)),
                  ts_mean_signed_us=round(sum(errs) / len(errs)))
        check(st["ts_med_us"] < ts_med_us, f"{cam}: median |timestamp error| {st['ts_med_us']} µs")
        check(st["ts_p99_us"] < ts_p99_us, f"{cam}: p99 |timestamp error| {st['ts_p99_us']} µs")
    if pos:
        st.update(pos_med_m=round(quantile(pos, 0.5), 4), pos_max_m=round(max(pos), 3))
        check(max(pos) < pos_max_m, f"{cam}: a valid pose is {max(pos):.2f} m from the truth")
    return st


def warnings_of(d, cam):
    c = d.cam_status(cam)
    return c["warnings"] if c else []


def has_warning(d, cam, text):
    return any(text in w for w in warnings_of(d, cam))


def counters(d, cam):
    return d.cam_status(cam)["counters"]


def fmt_st(st):
    keys = ("n", "synced", "valid", "ts_med_us", "ts_p99_us", "pos_med_m", "pos_max_m")
    return ", ".join(f"{k}={st[k]}" for k in keys if k in st)


def proc_stats(pid):
    out = {}
    with open(f"/proc/{pid}/status") as f:
        for line in f:
            k, _, v = line.partition(":")
            if k in ("VmRSS", "Threads"):
                out[k] = int(v.split()[0])
    out["fds"] = len(os.listdir(f"/proc/{pid}/fd"))
    return out


def ffmpeg_frames(path):
    import imageio_ffmpeg
    p = subprocess.run([imageio_ffmpeg.get_ffmpeg_exe(), "-v", "info", "-i", path, "-vf", "showinfo", "-f", "null", "-"],
                       capture_output=True, text=True, timeout=180)
    return len(re.findall(r"pts_time:", p.stderr)), p.returncode


def raw_request(port, path, method="GET", extra=b"", timeout=5, rcvbuf=None):
    s = socket.socket()
    if rcvbuf:
        s.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, rcvbuf)
    s.settimeout(timeout)
    s.connect(("127.0.0.1", port))
    s.sendall(f"{method} {path} HTTP/1.1\r\nHost: 127.0.0.1\r\n".encode() + extra + b"\r\n")
    return s


def read_status_line(s):
    buf = b""
    while b"\r\n" not in buf:
        c = s.recv(1)
        if not c:
            break
        buf += c
    m = re.match(rb"HTTP/1\.[01] (\d+)", buf)
    return int(m.group(1)) if m else None


def status_latency(d):
    t = time.time()
    d.status()
    return time.time() - t


# =============================================================================================
# Camera faults (main rig, cam0 MJPG + cam1 YUYV, both calibrated)
# =============================================================================================
def cam_unplug_replug(rig):
    d = rig.d
    check(d.put("/cameras/cam0/controls", {"exposure_time_absolute": 1500}).status_code == 200, "set control")
    rc0 = counters(d, "cam0")["reconnects"]
    d.fault(camera="cam0", unplugged=True)
    t0 = time.time()
    wait_for(lambda: not d.cam_status("cam0")["connected"], 5, what="cam0 disconnected")
    t_detect = time.time() - t0
    c = d.cam_status("cam0")
    check(not c["streaming"] and "disconnected" in (c["error"] or ""), c["error"])
    time.sleep(0.3)
    gone = rig.collect("cam0", 1.5)
    check(len(gone) == 0, f"{len(gone)} observations published while unplugged (must be none, never stale data)")
    check(d.cam_status("cam1")["fps"] > 50, "cam1 unaffected")
    check(d.get("/cameras/cam0/snapshot.jpg").status_code in (404, 503), "snapshot of an unplugged camera is not served")
    d.fault(camera="cam0", unplugged=False)
    t1 = time.time()
    d.wait_streaming("cam0", 30)
    t_back = time.time() - t1
    check(counters(d, "cam0")["reconnects"] > rc0, "reconnect counted")
    ctl = {x["id"]: x for x in d.get("/cameras/cam0").json()["controls"]}
    check(ctl["exposure_time_absolute"]["value"] == 1500, f"control re-applied after reconnect ({ctl['exposure_time_absolute']})")
    time.sleep(0.5)
    st = audit(rig, "cam0", rig.collect("cam0", 2.0), min_obs=90)
    METRICS["unplug"] = {"detect_s": round(t_detect, 2), "recover_s": round(t_back, 2), **st}
    return f"detected in {t_detect:.2f}s, no stale observations, back in {t_back:.2f}s, exposure re-applied; {fmt_st(st)}"


def cam_stall(rig):
    d = rig.d
    s0 = counters(d, "cam0")["stalls"]
    d.fault(camera="cam0", stallMs=2500)
    t0 = time.time()
    seen = wait_for(lambda: has_warning(d, "cam0", "no frames for") or counters(d, "cam0")["stalls"] > s0, 5, 0.05,
                    what="stall detected")
    t_detect = time.time() - t0
    check(seen, "stall warning")
    check("watchdog" in d.log_text() or counters(d, "cam0")["stalls"] > s0, "watchdog")
    d.wait_streaming("cam0", 20)
    t_back = time.time() - t0
    check(counters(d, "cam0")["stalls"] > s0, "stall counted")
    wait_for(lambda: not has_warning(d, "cam0", "no frames for"), 5, what="stall warning cleared")
    time.sleep(0.5)
    st = audit(rig, "cam0", rig.collect("cam0", 2.0), min_obs=90)
    return f"stall detected after {t_detect:.2f}s (limit 1 s), watchdog reopened, streaming again {t_back:.2f}s after the fault started; {fmt_st(st)}"


def cam_low_fps(rig):
    d = rig.d
    d.fault(camera="cam0", fpsDivisor=3)
    try:
        wait_for(lambda: has_warning(d, "cam0", "camera delivers"), 12, 0.2, what="low-fps warning")
        c = wait_for(lambda: (lambda c: 15 < c["captureFps"] < 25 and c)(d.cam_status("cam0")), 10, 0.2,
                     what="capture fps settles at 20")
        w = [x for x in c["warnings"] if "camera delivers" in x][0]
        st = audit(rig, "cam0", rig.collect("cam0", 2.0), min_obs=30)
    finally:
        d.fault(camera="cam0", fpsDivisor=1)
    wait_for(lambda: not has_warning(d, "cam0", "camera delivers"), 15, 0.2, what="low-fps warning cleared")
    return f"warning '{w[:60]}...'; capture fps {c['captureFps']:.1f}; {fmt_st(st)}; cleared after recovery"


def cam_corrupt(rig):
    d = rig.d
    out = []
    for cam, mode in (("cam0", "corrupt"), ("cam0", "truncate"), ("cam0", "zero"), ("cam0", "wrongsize"),
                      ("cam1", "truncate"), ("cam1", "zero"), ("cam1", "wrongsize")):
        c0 = counters(d, cam)["corruptFrames"]
        d.fault(camera=cam, corrupt=mode, corruptEvery=4, corruptCount=-1)
        try:
            time.sleep(0.5)
            obs = rig.collect(cam, 2.5)
            st = audit(rig, cam, obs, min_obs=60)
            n = counters(d, cam)["corruptFrames"] - c0
            if mode != "corrupt":   # flipped JPEG bytes may still decode; everything else must be caught
                check(n > 20, f"{cam}/{mode}: only {n} corrupt frames counted")
                check(has_warning(d, cam, "corrupt / short frames"), f"{cam}/{mode}: no corrupt warning")
            check(d.cam_status(cam)["streaming"], f"{cam}/{mode}: stopped streaming")
        finally:
            d.fault(camera=cam, corrupt="none")
        out.append(f"{cam}/{mode}: {n} counted, {st['valid']}/{st['n']} valid")
    wait_for(lambda: not has_warning(d, "cam0", "corrupt / short") and not has_warning(d, "cam1", "corrupt / short"), 15,
             0.2, what="corrupt warnings cleared")
    return "; ".join(out) + "; warnings cleared"


def cam_bad_timestamps(rig):
    d = rig.d
    out = []
    for mode in ("zero", "backwards", "jump"):
        b0 = counters(d, "cam0")["badTimestamps"]
        d.fault(camera="cam0", timestamps=mode, timestampJumpUs=500000)
        try:
            time.sleep(1.2)
            c = d.cam_status("cam0")
            check(c["timestampSource"] == "dequeue" and c["timestampDetail"] == "dequeue",
                  f"{mode}: timestamp source {c['timestampSource']}/{c['timestampDetail']}")
            check(has_warning(d, "cam0", "driver timestamps unusable"), f"{mode}: no warning")
            # dequeue fallback: t_dequeue - transfer - latency - exposure/2 (model), so ~ms accuracy
            st = audit(rig, "cam0", rig.collect("cam0", 2.0), ts_med_us=1500, ts_p99_us=5000, min_obs=90)
            n = counters(d, "cam0")["badTimestamps"] - b0
            check(n > 50, f"{mode}: {n} bad stamps counted")
        finally:
            d.fault(camera="cam0", timestamps="none")
        out.append(f"{mode}: {n} rejected, fallback ts err med {st['ts_med_us']} µs p99 {st['ts_p99_us']} µs")
    wait_for(lambda: d.cam_status("cam0")["timestampDetail"] == "kernel-soe", 10, 0.2, what="kernel stamps again")
    wait_for(lambda: not has_warning(d, "cam0", "driver timestamps unusable"), 10, 0.2, what="warning cleared")
    st = audit(rig, "cam0", rig.collect("cam0", 1.5), min_obs=60)
    return "; ".join(out) + f"; back to kernel-soe: {fmt_st(st)}"


def cam_usb_starvation(rig):
    d = rig.d
    lat0 = quantile([o.latency_us / 1000 for _, o in rig.collect("cam0", 1.0)], 0.5)
    d.fault(camera="cam0", extraDelayMs=12)
    try:
        time.sleep(0.5)
        obs = rig.collect("cam0", 2.0)
        st = audit(rig, "cam0", obs, min_obs=60)
        lat = quantile([o.latency_us / 1000 for _, o in obs], 0.5)
        check(lat > lat0 + 8, f"latency {lat0:.1f} -> {lat:.1f} ms: late delivery must show up in the published latency")
    finally:
        d.fault(camera="cam0", extraDelayMs=0)
    # short raw frames (bandwidth starvation on an uncompressed stream) -> corrupt warning with advice
    d.fault(camera="cam1", corrupt="wrongsize", corruptEvery=2)
    try:
        wait_for(lambda: has_warning(d, "cam1", "USB bandwidth starvation"), 5, 0.2, what="starvation warning")
    finally:
        d.fault(camera="cam1", corrupt="none")
    return (f"late delivery: kernel stamps keep capture time exact ({fmt_st(st)}), latency {lat0:.1f} -> {lat:.1f} ms; "
            "short raw frames -> 'USB bandwidth starvation' warning")


def cam_open_failure(rig):
    d = rig.d
    d.fault(camera="cam0", failOpen=True, unplugged=True)
    wait_for(lambda: not d.cam_status("cam0")["connected"], 5, what="disconnected")
    d.fault(camera="cam0", unplugged=False)
    time.sleep(2.5)
    c = d.cam_status("cam0")
    check(not c["streaming"] and "mode not supported" in (c["error"] or ""), f"error {c['error']!r}")
    check(len(rig.collect("cam0", 1.0)) == 0, "no observations while the device cannot be opened")
    d.fault(camera="cam0", failOpen=False)
    t0 = time.time()
    d.wait_streaming("cam0", 20)
    return f"error reported ({c['error'][:50]}...), retried, recovered {time.time() - t0:.2f}s after the fault cleared"


def cam_control_failure(rig):
    d = rig.d
    d.fault(camera="cam0", failControls=True)
    try:
        r = d.put("/cameras/cam0/controls", {"exposure_time_absolute": 1600})
        check(r.status_code == 502 and r.json()["error"]["code"] == "control_write_failed", f"{r.status_code} {r.text}")
        # reconnect with failing controls: streams anyway, warns
        d.fault(camera="cam0", unplugged=True)
        wait_for(lambda: not d.cam_status("cam0")["connected"], 5)
        d.fault(camera="cam0", unplugged=False)
        d.wait_streaming("cam0", 20)
        wait_for(lambda: has_warning(d, "cam0", "control write failed"), 5, what="control warning")
    finally:
        d.fault(camera="cam0", failControls=False)
    check(d.put("/cameras/cam0/controls", {"exposure_time_absolute": 1500}).status_code == 200, "controls work again")
    d.fault(camera="cam0", unplugged=True)
    wait_for(lambda: not d.cam_status("cam0")["connected"], 5)
    d.fault(camera="cam0", unplugged=False)
    d.wait_streaming("cam0", 20)
    time.sleep(0.5)
    check(not has_warning(d, "cam0", "control write failed"), "control warning cleared after a clean re-apply")
    return "PUT controls -> 502 control_write_failed; reconnect streams anyway with a warning; cleared once writes succeed"


def cam_identity(rig):
    d = rig.d
    cfg = d.get("/cameras/cam0").json()["config"]
    name0 = cfg["lastDevice"]["name"]
    check(name0.startswith("Orion synthetic"), f"first-seen identity was recorded ({cfg['lastDevice']})")

    def reconnect():
        d.fault(camera="cam0", unplugged=True)
        wait_for(lambda: not d.cam_status("cam0")["connected"], 5)
        d.fault(camera="cam0", unplugged=False)
        d.wait_streaming("cam0", 20)
        time.sleep(0.3)
    try:
        d.fault(camera="cam0", identity={"name": "Arducam OV9782 USB Camera"})
        reconnect()
        check(has_warning(d, "cam0", "CAMERA MODEL CHANGED"), warnings_of(d, "cam0"))
        r = d.put("/cameras/cam0/config", {"lastDevice": {"name": name0, "usbPath": "platform-xhci-hcd.0-usb-0:1.2:1.0"}})
        check(r.status_code == 200, r.text)
        d.fault(camera="cam0", identity={"name": "", "usbPath": "platform-xhci-hcd.0-usb-0:1.3:1.0"})
        reconnect()
        check(has_warning(d, "cam0", "CAMERA MOVED PORTS") and not has_warning(d, "cam0", "CAMERA MODEL CHANGED"),
              warnings_of(d, "cam0"))
        check(d.cam_status("cam0")["streaming"], "identity warnings never stop the camera")
    finally:
        d.fault(camera="cam0", identity={"name": "", "usbPath": ""})
        d.put("/cameras/cam0/config", {"lastDevice": {"name": name0, "usbPath": ""}})
    reconnect()
    check(not has_warning(d, "cam0", "CAMERA MOVED") and not has_warning(d, "cam0", "CAMERA MODEL"), "cleared")
    return "model change and port move each raise their own warning; streaming continues; cleared when identity matches"


# =============================================================================================
# NT / time-sync faults
# =============================================================================================
def nt_absent(binary, work):
    port = free_port()
    rig = Rig(binary, work, "nt-absent", nt=False, nt_port=port)
    nt = None
    try:
        d = rig.d
        rig.add_cam("cam0", "front", w=800, h=600)
        d.wait_streaming("cam0", 60)
        time.sleep(2.5)
        s = d.status()
        check(not s["nt"]["connected"] and not s["nt"]["timeSynced"] and s["nt"]["syncSource"] is None, s["nt"])
        check(s["nt"]["lastError"], "lastError explains why")
        c = d.cam_status("cam0")
        check(c["fps"] > 55, f"pipeline must not depend on NT (fps {c['fps']})")
        # the robot comes up late, without a UDP time server: NT time sync is the fallback
        nt = NtServer(port=port)
        rig.nt = nt
        t0 = time.time()
        rig.wait_synced("nt", 20)
        t_conn = time.time() - t0
        rig.subs["cam0"] = nt.raw_sub("/orion/front/observation")
        rig.nicks["cam0"] = "front"
        time.sleep(1.0)
        st = audit(rig, "cam0", rig.collect("cam0", 2.0), min_obs=90)
        return f"runs at {c['fps']:.0f} fps with no robot ({s['nt']['lastError']}); connected + NT-synced {t_conn:.1f}s after the server appeared; {fmt_st(st)}"
    finally:
        rig.close()


# ---------------------------------------------------------------------------------------------
# Robot discovery (team-number candidate list). The daemon runs in team mode with the candidate
# list replaced through /debug/fault {"nt": {"candidates": [...]}} so that the "robot" can live on
# loopback aliases (127.0.0.2 / 127.0.0.3) and a black-holed address can be put first.
BLACKHOLE = "10.255.255.1"      # private, unrouted here: SYNs go nowhere (or fail as unreachable)


class DiscoveryRig:
    def __init__(self, binary, work, name):
        import ntcore  # noqa: PLC0415
        self.now = ntcore._now
        self.nt_port = free_port()
        self.udp_port = free_port(socket.SOCK_DGRAM)
        data = os.path.join(work, name)
        os.makedirs(data, exist_ok=True)
        self.d = Daemon(binary, data, fault=True, env={"ORION_TIMESYNC_PORT": str(self.udp_port)})
        self.d.start()
        self.nt = {}      # host -> NtServer
        self.udp = {}     # host -> UdpTimeServer

    def candidates(self, hosts):
        r = self.d.post("/debug/fault", {"nt": {"candidates": hosts}})
        check(r.status_code == 200, r.text)

    def team_mode(self, team=9999):
        r = self.d.put("/settings", {"ntServer": "", "teamNumber": team})
        check(r.status_code == 200, r.text)

    def start_nt(self, host):
        self.nt[host] = NtServer(port=self.nt_port, host=host)

    def stop_nt(self, host):
        self.nt.pop(host).close()

    def start_udp(self, host, shift_us):
        self.udp[host] = UdpTimeServer(lambda: self.now() + shift_us, port=self.udp_port, host=host)

    def nt_status(self):
        return self.d.status()["nt"]

    def wait_connected(self, host, timeout):
        def ok():
            s = self.nt_status()
            return s["connected"] and s["connectedHost"] == host and s
        return wait_for(ok, timeout, 0.02, what=f"NT connected to {host}")

    def close(self):
        rc = None
        try:
            if self.d.alive():
                t0 = time.time()
                rc = self.d.stop(timeout=10)
                METRICS.setdefault("discovery_stop_s", []).append(round(time.time() - t0, 2))
        finally:
            for x in list(self.nt.values()) + list(self.udp.values()):
                x.close()
        return rc


def cand(s, host):
    return next(c for c in s["candidates"] if c["host"] == host)


def disc_blackhole_first(binary, work):
    rig = DiscoveryRig(binary, work, "disc-blackhole")
    try:
        rig.start_nt("127.0.0.2")
        rig.team_mode()
        times = []
        for i in range(3):
            # each round: the black-holed address first, the live robot second
            t0 = time.time()
            rig.candidates([f"{BLACKHOLE}:{rig.nt_port}", f"127.0.0.2:{rig.nt_port}"])
            s = rig.wait_connected("127.0.0.2", 5)
            times.append(time.time() - t0)
            check(s["discovery"] == "team-test", s)
            check(len(s["candidates"]) == 2 and s["candidates"][0]["host"] == BLACKHOLE, s["candidates"])
            check(cand(s, "127.0.0.2")["connected"] and not cand(s, BLACKHOLE)["connected"], s["candidates"])
            # move to a list without the black hole and back, so each round starts disconnected
            rig.candidates([f"127.0.0.9:{rig.nt_port}"])
            wait_for(lambda: not rig.nt_status()["connected"], 5, 0.02, what="disconnected")
        worst = max(times)
        check(worst < 1.2, f"black-holed first candidate delayed the live one: {['%.2f' % t for t in times]}")
        # and after a robot reboot (server gone and back) with the black hole still first
        rig.candidates([f"{BLACKHOLE}:{rig.nt_port}", f"127.0.0.2:{rig.nt_port}"])
        rig.wait_connected("127.0.0.2", 5)
        rig.stop_nt("127.0.0.2")
        wait_for(lambda: not rig.nt_status()["connected"], 5, 0.02, what="disconnect noticed")
        time.sleep(1.5)       # several failed rounds, backoff at its 1 s ceiling
        s = rig.nt_status()
        err = cand(s, BLACKHOLE)["lastError"] or ""
        check("timeout" in err or "unreachable" in err, f"black hole error explained: {err!r}")
        check("refused" in (cand(s, "127.0.0.2")["lastError"] or ""), s["candidates"])
        t0 = time.time()
        rig.start_nt("127.0.0.2")
        rig.wait_connected("127.0.0.2", 5)
        t_back = time.time() - t0
        check(t_back < 2.0, f"reconnect after the robot came back took {t_back:.2f}s")
        METRICS["discovery_blackhole_connect_s"] = [round(t, 3) for t in times]
        return (f"connected past a black-holed first candidate in {', '.join('%.2fs' % t for t in times)}; "
                f"after a robot restart in {t_back:.2f}s; black-hole error: {err}")
    finally:
        rig.close()


def disc_server_moves(binary, work):
    rig = DiscoveryRig(binary, work, "disc-moves")
    try:
        rig.team_mode()
        rig.candidates([f"127.0.0.2:{rig.nt_port}", f"127.0.0.3:{rig.nt_port}"])
        rig.start_nt("127.0.0.2")
        s = rig.wait_connected("127.0.0.2", 5)
        c0 = s["connects"]
        moves = []
        for src, dst in (("127.0.0.2", "127.0.0.3"), ("127.0.0.3", "127.0.0.2"), ("127.0.0.2", "127.0.0.3")):
            rig.stop_nt(src)
            rig.start_nt(dst)
            t0 = time.time()
            s = rig.wait_connected(dst, 8)
            moves.append(time.time() - t0)
            check(s["connectedAddress"] == f"{dst}:{rig.nt_port}", s)
            check(cand(s, dst)["connected"] and not cand(s, src)["connected"], s["candidates"])
        check(s["connects"] == c0 + 3, f"one reconnect per move ({s['connects'] - c0})")
        # sticky: with both up, it stays on the one it has until that one fails
        rig.start_nt("127.0.0.2")
        time.sleep(3.0)
        s = rig.nt_status()
        check(s["connectedHost"] == "127.0.0.3" and s["connects"] == c0 + 3, f"stays on the connected host: {s}")
        rig.stop_nt("127.0.0.3")
        rig.wait_connected("127.0.0.2", 8)
        worst = max(moves)
        check(worst < 3.0, f"moves took {moves}")
        return f"followed the server across 3 moves in {', '.join('%.2fs' % t for t in moves)}; sticky while connected"
    finally:
        rig.close()


def disc_unresolvable(binary, work):
    rig = DiscoveryRig(binary, work, "disc-unresolvable")
    try:
        # roboRIO-9999-FRC.local hangs forever (a stuck mDNS lookup), robot.local fails at once
        r = rig.d.post("/debug/fault", {"resolver": {"hang": ["roboRIO-9999-FRC.local"], "fail": ["robot.local"],
                                                     "map": {"robot.lan": ["127.0.0.3"]}}})
        check(r.status_code == 200, r.text)
        rig.start_nt("127.0.0.3")
        rig.team_mode()
        t0 = time.time()
        rig.candidates([f"roboRIO-9999-FRC.local:{rig.nt_port}", f"robot.local:{rig.nt_port}",
                        f"robot.lan:{rig.nt_port}"])
        s = rig.wait_connected("robot.lan", 5)
        t_conn = time.time() - t0
        check(t_conn < 1.5, f"a hanging name delayed the connect: {t_conn:.2f}s")
        check(s["connectedAddress"] == f"127.0.0.3:{rig.nt_port}", s)
        time.sleep(0.5)
        s = rig.nt_status()
        hang_err = cand(s, "roboRIO-9999-FRC.local")["lastError"]
        fail_err = cand(s, "robot.local")["lastError"]
        check(hang_err and "resolving" in hang_err, s["candidates"])
        check(fail_err and "resolve" in fail_err, s["candidates"])
        check(cand(s, "robot.lan")["address"] == "127.0.0.3", s["candidates"])
        lat = status_latency(rig.d)
        check(lat < 0.5, f"API slowed down ({lat:.2f}s)")
        # a settings change while the lookup still hangs must not block either
        t1 = time.time()
        r = rig.d.put("/settings", {"teamNumber": 9998})
        check(r.status_code == 200 and time.time() - t1 < 1.0, f"settings PUT took {time.time() - t1:.2f}s")
        # shutdown with the lookup still hanging
        t2 = time.time()
        rc = rig.d.stop(timeout=10)
        t_stop = time.time() - t2
        check(rc == 0, f"exit code {rc}")
        check(t_stop < 3.0, f"shutdown blocked by a hung lookup: {t_stop:.2f}s")
        return (f"connected to the third candidate in {t_conn:.2f}s while the first never resolves "
                f"({hang_err}; {fail_err}); clean exit in {t_stop:.2f}s with the lookup still hung")
    finally:
        rig.close()


def disc_timesync_follows(binary, work):
    rig = DiscoveryRig(binary, work, "disc-timesync")
    try:
        # time servers on both robots' addresses, clocks 3 s apart; NT only on .3 (listed second)
        shift = {"127.0.0.2": 0, "127.0.0.3": 3_000_000}
        for h, sh in shift.items():
            rig.start_udp(h, sh)
        rig.start_nt("127.0.0.3")
        rig.team_mode()
        rig.candidates([f"127.0.0.2:{rig.nt_port}", f"127.0.0.3:{rig.nt_port}"])
        rig.wait_connected("127.0.0.3", 5)

        def offset_ok(host):
            s = rig.nt_status()
            if not (s["timeSynced"] and s["syncSource"] == "udp" and s["udpTarget"] == host):
                return False
            a = mono_us()
            want = shift[host] + rig.now() - (a + mono_us()) / 2
            return abs(s["offsetUs"] - want) < 5_000 and s

        t0 = time.time()
        s = wait_for(lambda: offset_ok("127.0.0.3"), 15, 0.05, what="UDP sync to the NT host (.3)")
        t_a = time.time() - t0
        off_a = s["offsetUs"]
        p2 = rig.udp["127.0.0.2"].pings
        time.sleep(1.0)
        check(rig.udp["127.0.0.2"].pings == p2, "still probing the other time server while NT is up")
        # the robot moves: NT now on .2; time sync must follow it
        rig.stop_nt("127.0.0.3")
        rig.start_nt("127.0.0.2")
        rig.wait_connected("127.0.0.2", 8)
        t1 = time.time()
        s = wait_for(lambda: offset_ok("127.0.0.2"), 15, 0.05, what="UDP sync follows NT to .2")
        t_b = time.time() - t1
        check(abs((off_a - s["offsetUs"]) - 3_000_000) < 10_000, f"offset change {off_a - s['offsetUs']}")
        return (f"synced to the NT host's time server in {t_a:.2f}s (the other answered too, 3 s off, and was "
                f"ignored); followed the move to .2 in {t_b:.2f}s (offset -3.000 s)")
    finally:
        rig.close()


# ---------------------------------------------------------------------------------------------
# Temporal tag tracking: every continuity break resets it, and it recovers.
def trk(d, cam="cam0"):
    return d.cam_status(cam)["tracking"]


def trk_wait_reset(d, cam, resets0, reasons, timeout=10):
    """Wait until the daemon reset tracking (counter moved) for one of `reasons`."""
    seen = set()

    def ok():
        t = trk(d, cam)
        if t["resets"] > resets0:
            seen.add(t["lastResetReason"])
        return t["resets"] > resets0 and (seen & set(reasons)) and t
    return wait_for(ok, timeout, 0.02, what=f"tracking reset ({'/'.join(reasons)}); seen {seen}")


# The main rig's 1280x720 cameras run the shipping defaults: since the library scales its pixel
# parameters by width / 1600 (detector 2ebd820), the defaults track ~97 % of 720p frames (before,
# 4 bands + 192 px overlap covered 52 % of a 720-row frame per band and nearly every frame ran in
# full, so the rig needed 8 bands / 64 px).
TRK_RIG = {"enabled": True}
TRK_BASE = {}


def trk_prepare(rig, cam="cam0"):
    """Tracking on with the rig tuning; remember the steady-state tracked fraction."""
    d = rig.d
    cur = d.get(f"/cameras/{cam}").json()["config"]["tracking"]
    if any(cur[k] != v for k, v in TRK_RIG.items()):
        check(d.put(f"/cameras/{cam}/config", {"tracking": TRK_RIG}).status_code == 200, "tracking config")
        time.sleep(1.5)
    if cam not in TRK_BASE:
        TRK_BASE[cam] = trk(d, cam)["trackedFraction"] or 0.0
    return TRK_BASE[cam]


def trk_recovered(rig, cam="cam0", timeout=10):
    """Back to normal: streaming, and tracked frames back at (half of) the pre-fault steady state."""
    d = rig.d
    d.wait_streaming(cam, 30)
    t = trk(d, cam)
    base = TRK_BASE.get(cam, 0.0)
    if t["available"] and base > 0.05:
        t = wait_for(lambda: (lambda x: (x["trackedFraction"] or 0) >= 0.5 * base and x)(trk(d, cam)), timeout, 0.1,
                     what=f"tracked frames again (baseline {base:.2f})")
    time.sleep(0.5)
    st = audit(rig, cam, rig.collect(cam, 2.0), min_obs=60)
    return t, st


def trk_note(t):
    if t["available"]:
        return (f"tracked {t['trackedFraction']:.2f} (baseline {TRK_BASE.get('cam0', 0):.2f}), pixel fraction "
                f"{t['meanPixelFraction']:.2f}")
    return "tracking stand-in (tracked frames not observable)"


def tracking_unplug(rig):
    d = rig.d
    trk_prepare(rig)
    r0 = trk(d)["resets"]
    d.fault(camera="cam0", unplugged=True)
    wait_for(lambda: not d.cam_status("cam0")["connected"], 5, what="cam0 disconnected")
    d.fault(camera="cam0", unplugged=False)
    t = trk_wait_reset(d, "cam0", r0, ("reconnect",), 30)
    t2, st = trk_recovered(rig)
    return f"reset ({t['lastResetReason']}), recovered: {trk_note(t2)}; {fmt_st(st)}"


def tracking_frame_gap(rig):
    d = rig.d
    trk_prepare(rig)
    out = []
    stalls0 = counters(d, "cam0")["stalls"]
    modes = rig.nt.generic_sub(f"/orion/{rig.nicks['cam0']}/tracking_mode", "string")
    time.sleep(0.5)
    modes.readQueue()
    # a 300 ms hole in capture time (below the 1 s stall watchdog, above maxFrameGapUs): the first
    # frame after it must not be a tracked one (the capture timestamp shows the gap)
    d.fault(camera="cam0", stallMs=300)
    time.sleep(1.0)
    vals = modes.readQueue()
    after = [b.value for a, b in zip(vals, vals[1:]) if b.serverTime - a.serverTime > 250_000]
    check(len(after) == 1, f"expected one 300 ms gap in the tracking_mode stream, saw {len(after)}")
    check(after[0] != "tracked", f"first frame after the gap was '{after[0]}'")
    out.append(f"first frame after a 300 ms gap: {after[0]}")
    check(counters(d, "cam0")["stalls"] == stalls0, "a 300 ms gap must not trigger the stall watchdog")
    t2, st = trk_recovered(rig)
    # bad driver timestamps: the stamp source flips to dequeue time and back -> reset
    r0 = trk(d)["resets"]
    d.fault(camera="cam0", timestamps="backwards")
    try:
        t = trk_wait_reset(d, "cam0", r0, ("timestamp_source",), 10)
        out.append(f"timestamp source switch -> reset ({t['lastResetReason']})")
    finally:
        d.fault(camera="cam0", timestamps="none")
    t2, st = trk_recovered(rig)
    return "; ".join(out) + f"; recovered: {trk_note(t2)}; {fmt_st(st)}"


def tracking_resolution(rig):
    d = rig.d
    trk_prepare(rig)
    cfg = d.get("/cameras/cam0").json()["config"]
    mode0 = cfg["mode"]
    r0 = trk(d)["resets"]
    try:
        r = d.put("/cameras/cam0/config", {"mode": {**mode0, "width": 800, "height": 600}})
        check(r.status_code == 200, r.text)
        t = trk_wait_reset(d, "cam0", r0, ("stream_start",), 40)
        d.wait_streaming("cam0", 40)
        check(d.cam_status("cam0")["mode"]["width"] == 800, "mode applied")
    finally:
        r1 = trk(d)["resets"]
        check(d.put("/cameras/cam0/config", {"mode": mode0}).status_code == 200, "restore mode")
        trk_wait_reset(d, "cam0", r1, ("stream_start",), 40)
    t2, st = trk_recovered(rig)
    return f"800x600 and back: reset each time ({t['lastResetReason']}); recovered: {trk_note(t2)}; {fmt_st(st)}"


def tracking_clock_step(rig):
    d = rig.d
    trk_prepare(rig)
    r0 = trk(d)["resets"]
    s0 = d.status()["nt"]["syncSteps"]
    rig.shift += 1_500_000
    try:
        wait_for(lambda: d.status()["nt"]["syncSteps"] > s0, 15, 0.05, what="clock step detected")
        t = trk_wait_reset(d, "cam0", r0, ("clock_step",), 10)
    finally:
        s1 = d.status()["nt"]["syncSteps"]
        rig.shift -= 1_500_000
        wait_for(lambda: d.status()["nt"]["syncSteps"] > s1, 15, 0.05, what="step back detected")
    wait_for(lambda: abs(d.status()["nt"]["offsetUs"] - rig.nt.offset_from_mono()) < 3000, 15, 0.1,
             what="sync settled")
    t2, st = trk_recovered(rig)
    return f"robot clock +1.5 s and back: reset ({t['lastResetReason']}); recovered: {trk_note(t2)}; {fmt_st(st)}"


def tracking_cpu_hog(rig):
    d = rig.d
    trk_prepare(rig)
    n = os.cpu_count() or 4
    stop_at = time.time() + 10
    procs = [multiprocessing.Process(target=_burn, args=(stop_at,)) for _ in range(n)]
    for p in procs:
        p.start()
    try:
        time.sleep(2)
        obs = rig.collect("cam0", 4.0)
        t = trk(d)
        st = audit(rig, "cam0", obs, min_obs=60, ts_med_us=1500, ts_p99_us=5000)
    finally:
        for p in procs:
            p.join()
    check(t["enabled"], "tracking enabled")
    t2, st2 = trk_recovered(rig)
    return (f"{n} CPU hogs with tracking on: {len(obs)} observations, {fmt_st(st)}; under load {trk_note(t) if t['mode'] else ''}; "
            f"after: {trk_note(t2)}")


def tracking_calibration(rig):
    d = rig.d
    trk_prepare(rig)
    check(trk(d)["enabled"], "tracking enabled")
    r0 = trk(d)["resets"]
    board = {"type": "charuco", "squaresX": 8, "squaresY": 6, "squareLengthMm": 40, "markerLengthMm": 30,
             "dictionary": "DICT_5X5_100", "legacyPattern": False}
    r = d.post("/cameras/cam0/calibration/session", {"board": board, "autoCapture": False})
    check(r.status_code == 200, r.text)
    try:
        t = trk_wait_reset(d, "cam0", r0, ("calibration",), 10)
        time.sleep(0.5)
        obs = rig.collect("cam0", 2.0)   # detection keeps running (tracking on) during a session
        st = audit(rig, "cam0", obs, min_obs=60)
        r1 = trk(d)["resets"]
    finally:
        check(d.req("DELETE", "/cameras/cam0/calibration/session").status_code == 204, "cancel session")
    trk_wait_reset(d, "cam0", r1, ("calibration",), 10)
    t2, st2 = trk_recovered(rig)
    return f"session start / cancel each reset tracking; during the session {fmt_st(st)}; after: {trk_note(t2)}"


def nt_restart(rig):
    d = rig.d
    s0 = d.status()["nt"]
    port, uport = rig.nt.port, rig.udp.port
    rig.udp.close()
    rig.nt.close()
    t0 = time.time()
    wait_for(lambda: not d.status()["nt"]["connected"], 10, 0.1, what="disconnect noticed")
    t_detect = time.time() - t0
    check(d.cam_status("cam0")["fps"] > 55, "cameras keep running while the robot is gone")
    time.sleep(1.0)
    rig.nt = NtServer(port=port)
    rig.udp = UdpTimeServer(lambda: rig.nt.server_now() + rig.shift, port=uport)   # new epoch: code restart
    rig.resubscribe()
    t1 = time.time()
    s1 = rig.wait_synced("udp", 20)
    t_back = time.time() - t1
    check(s1["connects"] > s0["connects"], "reconnect counted")
    time.sleep(1.0)
    st = audit(rig, "cam0", rig.collect("cam0", 2.0), min_obs=90)
    return f"disconnect noticed in {t_detect:.2f}s, reconnected + re-synced (new epoch) {t_back:.2f}s after restart; {fmt_st(st)}"


def nt_blackhole(rig):
    d = rig.d
    rig.proxy.blackhole = True
    t0 = time.time()
    try:
        wait_for(lambda: not d.status()["nt"]["connected"], 10, 0.1, what="dead link detected")
        t_detect = time.time() - t0
        fps = d.cam_status("cam0")["fps"]
        lat = status_latency(d)
        check(fps > 55, f"pipeline blocked by a black-holed NT link (fps {fps})")
        check(lat < 0.5, f"API slowed down ({lat:.2f}s)")
        s = d.status()["nt"]
        check(s["timeSynced"] and s["syncSource"] == "udp", "UDP time sync is independent of the NT link")
    finally:
        rig.proxy.blackhole = False
        rig.proxy.cut()
    t1 = time.time()
    rig.wait_synced("udp", 20)
    t_back = time.time() - t1
    time.sleep(1.0)
    st = audit(rig, "cam0", rig.collect("cam0", 2.0), min_obs=90)
    return f"dead link detected in {t_detect:.1f}s (3 s rx timeout), fps {fps:.0f} meanwhile, reconnected in {t_back:.1f}s; {fmt_st(st)}"


def nt_latency(rig):
    d = rig.d
    p = rig.proxy
    out = []
    try:
        # 1. symmetric 50 ms + 10 ms jitter on NT, UDP sync direct: timestamps unaffected
        p.delay_up = p.delay_down = 0.05
        p.jitter = 0.01
        time.sleep(3)
        check(d.status()["nt"]["connected"], "stays connected with 100 ms RTT")
        st = audit(rig, "cam0", rig.collect("cam0", 3.0), min_obs=90)
        out.append(f"NT +50±10 ms, UDP sync: {fmt_st(st)}")
        # 2. UDP time server gone -> NT sync through the slow link (min-RTT filter)
        rig.udp.drop = True
        rig.wait_synced("nt", 20)
        time.sleep(4)
        st = audit(rig, "cam0", rig.collect("cam0", 3.0), ts_med_us=3000, ts_p99_us=8000, min_obs=90)
        out.append(f"NT-only sync over 100 ms RTT: ts err med {st['ts_med_us']} µs p99 {st['ts_p99_us']} µs")
        # 3. asymmetric: two-way sync cannot see asymmetry; expected bias = (up - down)/2 = -20 ms
        p.delay_up, p.delay_down, p.jitter = 0.0, 0.04, 0.0
        time.sleep(8)
        st = audit(rig, "cam0", rig.collect("cam0", 2.0), ts_med_us=1e9, ts_p99_us=1e9, min_obs=60)
        bias = st["ts_mean_signed_us"]
        check(abs(bias - (-20000)) < 5000, f"asymmetric bias {bias} µs (expected ≈ -20000)")
        out.append(f"asymmetric 0/40 ms: bias {bias / 1000:.1f} ms (theory -20 ms, inherent to two-way sync; UDP is the cure)")
    finally:
        p.delay_up = p.delay_down = p.jitter = 0.0
        rig.udp.drop = False
    rig.wait_synced("udp", 20)
    return "; ".join(out)


def nt_clock_step(rig):
    d = rig.d
    out = []
    # Start from a quiet, UDP-synced state: an earlier scenario (NT latency) may still have the NT
    # filter re-stepping, which would also bump syncSteps.
    rig.wait_synced("udp", 15)
    quiet = {"steps": d.status()["nt"]["syncSteps"], "since": time.time()}

    def settled():
        n = d.status()["nt"]["syncSteps"]
        if n != quiet["steps"]:
            quiet.update(steps=n, since=time.time())
        return time.time() - quiet["since"] > 2.0
    wait_for(settled, 30, 0.1, what="time sync settled")
    off0 = d.status()["nt"]["offsetUs"]
    # 1. forward step, same epoch (no restart signalled): needs 3 consistent samples
    rig.shift += 2_000_000
    t0 = time.time()
    wait_for(lambda: abs(d.status()["nt"]["offsetUs"] - off0 - 2_000_000) < 5_000, 15, 0.05,
             what="forward step detected (offset +2 s)")
    out.append(f"+2 s step (same epoch) detected in {time.time() - t0:.2f}s")
    rig.wait_synced("udp", 10)
    time.sleep(0.5)
    st = audit(rig, "cam0", rig.collect("cam0", 2.0), min_obs=90)
    out.append(f"timestamps follow: {fmt_st(st)}")
    # 2. backwards, same epoch: immediate re-acquire
    steps1 = d.status()["nt"]["syncSteps"]
    rig.shift -= 5_000_000
    t0 = time.time()
    wait_for(lambda: d.status()["nt"]["syncSteps"] > steps1, 10, 0.02, what="backwards step detected")
    out.append(f"-5 s (backwards) detected in {time.time() - t0:.2f}s")
    rig.wait_synced("udp", 10)
    # ntcore ignores values whose timestamp is older than the topic's last value, so the NT server
    # (whose own clock did not step) drops observations until time passes the +2 s ones.
    t0 = time.time()
    rig.subs["cam0"].readQueue()
    wait_for(lambda: rig.subs["cam0"].readQueue(), 15, 0.05, what="observations accepted by the NT server again")
    out.append(f"(ntcore dropped older-stamped values for {time.time() - t0:.1f}s)")
    audit(rig, "cam0", rig.collect("cam0", 1.5), min_obs=60)
    # 3. new epoch (robot code restart) with a small forward change
    steps2 = d.status()["nt"]["syncSteps"]
    rig.udp.epoch ^= 0x5A5A5A5A
    rig.shift = 0
    t0 = time.time()
    wait_for(lambda: d.status()["nt"]["syncSteps"] > steps2, 10, 0.02, what="epoch change detected")
    out.append(f"epoch change re-acquired in {time.time() - t0:.2f}s")
    rig.wait_synced("udp", 10)
    rig.subs["cam0"].readQueue()
    wait_for(lambda: rig.subs["cam0"].readQueue(), 15, 0.05, what="observations again")
    st = audit(rig, "cam0", rig.collect("cam0", 2.0), min_obs=90)
    check("epoch changed" in d.log_text(), "epoch change logged")
    return "; ".join(out) + f"; after: {fmt_st(st)}"


def nt_clock_step_nt_only(rig):
    raise NotTestable("pyntcore's server clock cannot be stepped (wpi::Now is process-wide); the NT path uses the "
                      "same TimeSyncFilter as UDP, whose step/backwards logic is covered above and in daemon.unit")


def nt_malformed(rig):
    d = rig.d
    out = []
    s0 = d.status()["nt"]
    # a) well-formed WebSocket frames with bad payloads: dropped, counted, connection kept
    rig.proxy.inject_down(b"\x82\x05\xc1\xc1\xc1\xc1\xc1")          # binary frame, invalid msgpack
    rig.proxy.inject_down(b"\x81\x05[{{{[")                           # text frame, invalid JSON
    rig.proxy.inject_down(b"\x81\x1c" + b'[{"method":"announce"}]    ')   # JSON with missing fields
    wait_for(lambda: d.status()["nt"]["malformed"] > s0["malformed"], 5, what="malformed counted")
    s1 = d.status()["nt"]
    out.append(f"bad payloads: malformed {s0['malformed']}->{s1['malformed']}")
    # b) garbage that breaks WebSocket framing: the connection is dropped and re-established
    rig.proxy.inject_down(bytes([0x8F, 0xFF]) + os.urandom(200))
    wait_for(lambda: d.status()["nt"]["connects"] > s1["connects"], 15, 0.1, what="reconnect after framing garbage")
    rig.wait_synced("udp", 15)
    out.append("framing garbage: reconnected")
    # c) wrong types / sizes / NaN on robot -> coprocessor topics
    inst, opts = rig.nt.inst, rig.nt.ntcore.PubSubOptions(sendAll=True)
    pubs = [inst.getStringTopic("/orion/robot/enabled").publish(opts),
            inst.getDoubleTopic("/orion/robot/match").publish(opts),
            inst.getStringTopic("/orion/control/allowed_tag_ids").publish(opts),
            inst.getDoubleArrayTopic("/orion/robot/heading").publish(opts)]
    pubs[0].set("yes")
    pubs[1].set(42.0)
    pubs[2].set("1,2,3")
    for v in ([], [1.0], [float("nan"), 0.0], [float("inf"), float("nan")], [1e308, -1e308, 5.0]):
        pubs[3].set(v, rig.nt.server_now())
        time.sleep(0.05)
    d.put("/cameras/cam0/config", {"pose": {"headingConstrained": "always"}})
    try:
        for _ in range(30):
            pubs[3].set([float("nan"), float("nan")], rig.nt.server_now())
            time.sleep(0.02)
        st = audit(rig, "cam0", rig.collect("cam0", 1.5), min_obs=60)
    finally:
        d.put("/cameras/cam0/config", {"pose": {"headingConstrained": "auto"}})
        # Not closed here: closing a server-local publisher makes ntcore's server (2026.2.2 and
        # 2027-alpha-6, C++ and pyntcore alike) ignore topics that clients publish afterwards, so the
        # daemon's cameras added later would never appear. They are closed with the rig.
        rig.keep_alive.extend(pubs)
    # d) UDP time server replies with garbage: ignored (falls back to NT sync), then recovers
    rig.udp.malformed = True
    try:
        rig.wait_synced("nt", 15)
    finally:
        rig.udp.malformed = False
    rig.wait_synced("udp", 15)
    check(d.alive(), "alive")
    out.append(f"wrong-typed / NaN robot topics ignored ({fmt_st(st)}); garbage UDP replies ignored -> NT sync -> UDP again")
    return "; ".join(out)


# =============================================================================================
# Pose sanity (main rig; cam0 is synthetic:field?pin=1 so its world does not follow config edits)
# =============================================================================================
def pose_uncalibrated(rig):
    d = rig.d
    cal = d.get("/cameras/cam0/calibrations").json()[0]
    check(d.delete(f"/cameras/cam0/calibrations/{W}x{H}").status_code == 204, "delete calibration")
    try:
        wait_for(lambda: has_warning(d, "cam0", "NOT CALIBRATED"), 5, what="calibration warning")
        obs = rig.collect("cam0", 1.5)
        st = audit(rig, "cam0", obs, min_obs=60)
        check(all(not o.calibrated and not o.pose_valid for _, o in obs), "uncalibrated: CALIBRATED clear, no pose")
    finally:
        r = d.put("/cameras/cam0/calibrations", {k: cal[k] for k in ("width", "height", "cameraMatrix", "distCoeffs",
                                                                     "rmsErrorPx")})
        check(r.status_code == 200, r.text)
    wait_for(lambda: not has_warning(d, "cam0", "NOT CALIBRATED"), 5, what="warning cleared")
    return f"no pose, flag clear, warning; {fmt_st(st)}"


def pose_mode_mismatch(rig):
    d = rig.d
    r = d.put("/cameras/cam0/config", {"mode": {"width": 1600, "height": 1200, "fps": 60, "format": "MJPG"}})
    check(r.status_code == 200, r.text)
    try:
        d.wait_streaming("cam0", 60)
        wait_for(lambda: has_warning(d, "cam0", "NOT CALIBRATED for the current mode"), 10, what="per-mode warning")
        time.sleep(0.5)
        obs = rig.collect("cam0", 1.5)
        check(len(obs) > 30 and all(not o.calibrated and not o.pose_valid for _, o in obs),
              "a calibration for another resolution must never be scaled and used")
    finally:
        d.put("/cameras/cam0/config", {"mode": {"width": W, "height": H, "fps": 60, "format": "MJPG"}})
        d.wait_streaming("cam0", 60)
    wait_for(lambda: not has_warning(d, "cam0", "NOT CALIBRATED"), 10, what="warning cleared")
    time.sleep(0.5)
    st = audit(rig, "cam0", rig.collect("cam0", 1.5), min_obs=60)
    return f"1600x1200 with only a {W}x{H} calibration: no pose + warning; back: {fmt_st(st)}"


def pose_wrong_layout(rig):
    d = rig.d
    with open(os.path.join(os.path.dirname(__file__), "..", "resources", "fields", "2026-rebuilt-welded.json")) as f:
        lay = json.load(f)
    for t in lay["tags"]:
        t["pose"]["translation"]["x"] += 40.0     # every tag 40 m off: any solve lands off the field
    check(d.put("/fields/shifted", lay).status_code == 200, "upload layout")
    try:
        check(d.put("/settings", {"fieldLayout": "shifted"}).status_code == 200, "select")
        time.sleep(1.0)
        obs = rig.collect("cam0", 2.0)
        check(len(obs) > 60, "observations keep flowing")
        valid = sum(o.pose_valid for _, o in obs)
        check(valid == 0, f"{valid} poses reported valid against a wrong layout")
        check(all(finite_obs(o) for _, o in obs), "finite")
        tags = sum(len(o.tags) for _, o in obs)
    finally:
        d.put("/settings", {"fieldLayout": "2026-rebuilt-welded"})
        d.delete("/fields/shifted")
    time.sleep(1.0)
    st = audit(rig, "cam0", rig.collect("cam0", 1.5), min_obs=60)
    check(st["valid"] > 0, "valid again with the right layout")
    return f"0/{len(obs)} valid ('pose outside field'), {tags} tag detections still reported; back: {fmt_st(st)}"


def pose_far_and_empty(rig):
    d = rig.d
    out = []
    rig.add_cam("cam2", "far", scene="far", w=800, h=600, fps=30)
    try:
        d.wait_streaming("cam2", 60)
        time.sleep(1.0)
        obs = rig.collect("cam2", 2.0)
        st = audit(rig, "cam2", obs, min_obs=30, pos_max_m=1.0)
        out.append(f"far scene: {fmt_st(st)}")
        r = d.put("/cameras/cam2/config", {"pose": {"maxTagDistanceM": 1.5}})
        check(r.status_code == 200, r.text)
        time.sleep(0.5)
        obs = rig.collect("cam2", 1.5)
        check(len(obs) > 20 and all(not o.pose_valid for _, o in obs), "tags beyond maxTagDistanceM must not give a pose")
        out.append("maxTagDistanceM 1.5: no pose")
        d.put("/cameras/cam2/config", {"source": "synthetic:empty"})
        d.wait_streaming("cam2", 60)
        time.sleep(0.5)
        obs = rig.collect("cam2", 1.5)
        check(len(obs) > 20, "observations without tags are still published (latency / heartbeat)")
        check(all(not o.pose_valid and not o.tags and finite_obs(o) for _, o in obs), "empty scene")
        out.append("empty scene: no tags, no pose, finite")
    finally:
        d.delete("/cameras/cam2")
        rig.nicks.pop("cam2", None)
        rig.subs.pop("cam2", None)
    return "; ".join(out)


def pose_heading(rig):
    d = rig.d
    truth = d.truth("cam0")
    inst = rig.nt.inst
    pub = inst.getDoubleArrayTopic("/orion/robot/heading").publish(rig.nt.ntcore.PubSubOptions(sendAll=True))
    bias = [0.0]
    stop = threading.Event()
    off = rig.nt.offset_from_mono()

    def yaw_at(mono):
        k = int(round((mono - truth["t0MonoUs"]) / truth["periodUs"]))
        w, x, y, z = truth["robotPoses"][k % truth["frames"]][3:7]
        return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))

    def run():
        from hlib import mono_us
        while not stop.is_set():
            m = mono_us()
            pub.set([yaw_at(m) + bias[0], 0.0], int(m + off))
            inst.flush()      # ntcore's server otherwise sends to clients only every 100 ms
            time.sleep(0.005)
    th = threading.Thread(target=run, daemon=True)
    th.start()
    out = []
    try:
        d.put("/cameras/cam0/config", {"pose": {"headingConstrained": "always"}})
        time.sleep(1.5)
        obs = rig.collect("cam0", 2.0)
        st = audit(rig, "cam0", obs, min_obs=90)
        hc = sum(1 for _, o in obs if o.flags & 8)
        check(hc > 0.9 * len(obs), f"only {hc}/{len(obs)} heading-constrained")
        out.append(f"true gyro heading: {hc}/{len(obs)} heading-constrained, {fmt_st(st)}")
        bias[0] = math.radians(90)
        time.sleep(1.0)
        obs = rig.collect("cam0", 2.0)
        # a wildly wrong gyro must not produce confident wrong poses
        st = audit(rig, "cam0", obs, min_obs=90, pos_max_m=1.0)
        out.append(f"gyro off by 90°: {st['valid']}/{st['n']} valid (all within {st.get('pos_max_m', 0)} m)")
    finally:
        stop.set()
        th.join()
        rig.keep_alive.append(pub)   # see nt_malformed: closing would hide later client topics
        d.put("/cameras/cam0/config", {"pose": {"headingConstrained": "auto"}})
    return "; ".join(out)


# =============================================================================================
# Storage faults (own daemon)
# =============================================================================================
class StorageRig(Rig):
    def __init__(self, binary, work, name="storage"):
        super().__init__(binary, work, name, cams=(("cam0", "front", "MJPG", "", R2C0),), udp=True)


def chmod_tree(path, mode_dir):
    for root, dirs, _ in os.walk(path):
        for x in dirs:
            os.chmod(os.path.join(root, x), mode_dir)
    os.chmod(path, mode_dir)


def storage_readonly(srig):
    d = srig.d
    data = d.data_dir
    host0 = d.get("/settings").json()["hostname"]
    chmod_tree(data, 0o555)
    try:
        r = d.put("/settings", {"hostname": "ro-test"})
        check(r.status_code == 507 and "NOT saved" in r.json()["error"]["message"], f"{r.status_code} {r.text}")
        check(d.get("/settings").json()["hostname"] == "ro-test", "applied in memory")
        r = d.put("/cameras/cam0/controls", {"exposure_time_absolute": 1700})
        check(r.status_code == 507, f"controls on read-only storage: {r.status_code}")
        r = d.post("/recording/start", {})
        check(r.status_code in (409, 507) and r.json()["error"]["message"], f"recording on read-only storage: {r.status_code}")
        check(not d.get("/recording").json()["active"], "not recording")
        check(d.cam_status("cam0")["fps"] > 55, "vision unaffected")
        # restart on a read-only data dir: must come up and run the cameras from the existing config
        d.stop()
        d.start()
        d.wait_streaming("cam0", 60)
        check(d.get("/settings").json()["hostname"] == host0, "old saved settings loaded")
    finally:
        chmod_tree(data, 0o755)
    check(d.put("/settings", {"hostname": "rw-again"}).status_code == 200, "writable again")
    return "settings/controls -> 507 'applied but NOT saved', recording refused, cameras unaffected, restart on a read-only dir works"


def storage_enospc_recording(srig):
    d = srig.d
    settle(d, ["cam0"])
    r = d.post("/recording/start", {"label": "enospc"})
    check(r.status_code == 200, r.text)
    time.sleep(2.0)
    d.fault(storage={"enospc": True})
    try:
        st = wait_for(lambda: (lambda j: not j["active"] and j)(d.get("/recording").json()), 10, 0.1,
                      what="recording stopped on ENOSPC")
        check(st.get("error") and "write failed" in st["error"], st)
        fps = d.cam_status("cam0")["fps"]
        check(fps > 55, f"vision unaffected (fps {fps})")
        rid = st["id"]
    finally:
        d.fault(storage={"enospc": False})
    rec = d.get(f"/recordings/{rid}").json()
    f0 = rec["files"][0]
    path = os.path.join(srig.work, "enospc.mkv")
    with open(path, "wb") as f:
        f.write(d.get(f"/recordings/{rid}/files/{f0['video']}").content)
    n, _ = ffmpeg_frames(path)
    check(n >= 60, f"ffmpeg decodes only {n} frames of the cut recording")
    r = d.post("/recording/start", {"label": "after"})
    check(r.status_code == 200, "recording works again once space is back")
    time.sleep(1.0)
    d.post("/recording/stop")
    return f"stopped with error '{st['error'][:60]}', partial MKV decodes ({n} frames), next recording OK"


def storage_enospc_config(srig):
    d = srig.d
    cfg_path = os.path.join(d.data_dir, "config.json")
    before = open(cfg_path).read()
    host0 = json.loads(before)["settings"]["hostname"]
    d.fault(storage={"enospc": True})
    try:
        r = d.put("/settings", {"hostname": "nospace"})
        check(r.status_code == 507 and "NOT saved" in r.text, f"{r.status_code} {r.text}")
        r = d.put("/cameras/cam0/calibrations", {"width": 320, "height": 240, "cameraMatrix": [300, 0, 160, 0, 300, 120, 0, 0, 1],
                                                 "distCoeffs": [0, 0, 0, 0, 0]})
        check(r.status_code == 507, f"calibration save on full disk: {r.status_code}")
    finally:
        d.fault(storage={"enospc": False})
    after = open(cfg_path).read()
    check(after == before, "config.json untouched by the failed save (atomic write)")
    leftovers = [n for n in os.listdir(d.data_dir) if ".tmp" in n]
    check(not leftovers, f"temp files left behind: {leftovers}")
    check(all(c["width"] != 320 for c in d.get("/cameras/cam0/calibrations").json()), "failed calibration not listed")
    d.stop()
    d.start()
    check(d.get("/settings").json()["hostname"] == host0, "restart loads the last saved config")
    d.wait_streaming("cam0", 60)
    return "507 on settings + calibration, config.json byte-identical, no temp files, restart loads the old config"


def storage_corrupt_files(srig):
    d = srig.d
    data = d.data_dir
    out = []
    # a recording with a corrupt sidecar + a calibration file + a custom layout + config.json
    d.post("/recording/start", {"label": "victim"})
    time.sleep(1.0)
    rid = d.post("/recording/stop").json()["id"]
    lay = {"tags": [{"ID": 1, "pose": {"translation": {"x": 1, "y": 1, "z": 1},
                                       "rotation": {"quaternion": {"W": 1, "X": 0, "Y": 0, "Z": 0}}}}],
           "field": {"length": 10, "width": 5}}
    check(d.put("/fields/custom", lay).status_code == 200, "custom layout")
    d.stop()
    cal_dir = os.path.join(data, "calibrations", "cam0")
    cal_files = [f for f in os.listdir(cal_dir) if f.endswith(".json")]
    with open(os.path.join(cal_dir, cal_files[0]), "wb") as f:
        f.write(b'{"cameraMatrix": [1, 2, \x00\x00')
    rec_dir = os.path.join(data, "recordings", rid)
    meta = [f for f in os.listdir(rec_dir) if f.endswith(".json")][0]
    with open(os.path.join(rec_dir, meta), "wb") as f:
        f.write(os.urandom(300))
    fields_dir = [os.path.join(r, n) for r, _, fs in os.walk(data) for n in fs if n == "custom.json"]
    check(fields_dir, "custom layout file on disk")
    with open(fields_dir[0], "w") as f:
        f.write("{\"tags\": [")
    d.start()
    check(d.cam_status("cam0") is not None, "camera config kept")
    wait_for(lambda: any(".corrupt" in n for n in os.listdir(cal_dir)), 30, what="corrupt calibration moved aside")
    wait_for(lambda: has_warning(d, "cam0", "NOT CALIBRATED"), 30, what="uncalibrated warning")
    check(d.get("/fields/custom").status_code == 404, "corrupt layout ignored")
    r = d.get("/recordings")
    check(r.status_code == 200, "recordings list survives a corrupt sidecar")
    check(d.get(f"/recordings/{rid}").status_code in (200, 404), "corrupt recording sidecar handled")
    out.append("corrupt calibration / layout / sidecar: daemon up, file moved aside or ignored, warnings")
    # config.json: garbage, empty (the backup is used), then valid JSON with one invalid value
    # (only that value is lost)
    path = os.path.join(data, "config.json")
    for name, content in (("garbage", os.urandom(500)), ("empty", b"")):
        d.stop()
        with open(path, "wb") as f:
            f.write(content)
        d.start()
        check(d.cam_status("cam0") is not None, f"config {name}: camera restored from the backup")
        check(any("backup" in w for w in d.status()["warnings"]), f"config {name}: warned")
        out.append(f"config.json {name}: backup loaded, original kept as config.json.corrupt-N")
    d.stop()
    with open(path) as f:
        cfg = json.load(f)
    cfg["settings"]["teamNumber"] = "abc"
    with open(path, "w") as f:
        json.dump(cfg, f)
    d.start()
    check(d.cam_status("cam0") is not None, "config bad value: camera kept")
    check(any("teamNumber" in w for w in d.status()["warnings"]), "config bad value: warned")
    out.append("config.json bad value: only that value reset")
    backups = [n for n in os.listdir(data) if n.startswith("config.json.corrupt-")]
    check(len(backups) == 3, backups)
    return "; ".join(out)


def storage_retention(srig):
    d = srig.d
    if d.cam_status("cam0") is None:
        srig.add_cam("cam0", "front")
    d.wait_streaming("cam0", 60)
    for r in d.get("/recordings").json():
        d.delete(f"/recordings/{r['id']}")
    check(d.put("/settings", {"recording": {"maxDiskUseMb": 20000, "reserveFreeMb": 0}}).status_code == 200, "limits")
    ids = []
    for i in range(4):
        r = d.post("/recording/start", {"label": f"ret{i}"})
        check(r.status_code == 200, r.text)
        time.sleep(1.0)
        ids.append(d.post("/recording/stop").json()["id"])
        time.sleep(1.1)   # distinct mtimes
    rec_root = os.path.join(d.data_dir, "recordings")

    def mb(rid):
        p_ = os.path.join(rec_root, rid)
        return sum(os.path.getsize(os.path.join(r_, f)) for r_, _, fs in os.walk(p_) for f in fs) / 1048576
    sizes = {rid: round(mb(rid), 1) for rid in ids}
    cap = max(10, math.ceil(sizes[ids[2]] + sizes[ids[3]] + 0.5))
    check(sum(sizes.values()) > cap, f"recordings too small for the test: {sizes}")
    check(d.put("/settings", {"recording": {"maxDiskUseMb": cap}}).status_code == 200, "cap")
    # the next start enforces the cap first: oldest go, the newest that fit stay
    r = d.post("/recording/start", {"label": "ret4"})
    check(r.status_code == 200, r.text)
    time.sleep(0.5)
    d.post("/recording/stop")
    left = [r["id"] for r in d.get("/recordings").json()]
    check(ids[0] not in left and ids[1] not in left, f"oldest recordings should have been deleted (sizes {sizes}, cap {cap})")
    check(ids[2] in left and ids[3] in left, f"newest recordings that fit the cap must be kept (sizes {sizes}, cap {cap})")
    out = f"cap {cap} MB over recordings of {list(sizes.values())} MB: 2 oldest deleted, 2 newest kept"
    # near full: reserve 1000 MB, fake free space 1500 then 500 MB
    d.put("/settings", {"recording": {"maxDiskUseMb": 20000, "reserveFreeMb": 1000}})
    d.fault(storage={"diskFreeMb": 1500})
    try:
        check(d.post("/recording/start", {"label": "nearfull"}).status_code == 200, "start with 1.5 GB free")
        time.sleep(1.0)
        d.fault(storage={"diskFreeMb": 500})
        st = wait_for(lambda: (lambda j: not j["active"] and j)(d.get("/recording").json()), 10, 0.1,
                      what="stopped below the reserve")
        check("reserve" in (st.get("error") or ""), st)
        r = d.post("/recording/start", {})
        check(r.status_code == 507, f"start below the reserve -> {r.status_code}")
        wait_for(lambda: d.status()["system"]["diskFreeMb"] == 500, 5, 0.2,
                 what="status reports the (simulated) free space")
    finally:
        d.fault(storage={"diskFreeMb": None})
    return out + f"; below reserve: recording stopped ('{st['error'][:50]}'), start -> 507, oldest recordings purged"


# =============================================================================================
# Power loss: kill -9
# =============================================================================================
def kill_during_recording(srig):
    d = srig.d
    d.put("/settings", {"recording": {"maxDiskUseMb": 20000, "reserveFreeMb": 0}})
    r = d.post("/recording/start", {"label": "powercut"})
    check(r.status_code == 200, r.text)
    time.sleep(3.0)
    rid = d.get("/recording").json()["id"]
    d.kill9()
    d.start()
    rec = d.get(f"/recordings/{rid}").json()
    f0 = rec["files"][0]
    check(f0.get("interrupted") is True and f0.get("complete") is False, f0)
    check(f0["frames"] > 75, f"frames counted from the CSV: {f0['frames']}")   # 3 s at recording.maxFps = 30
    path = os.path.join(srig.work, "cut.mkv")
    with open(path, "wb") as f:
        f.write(d.get(f"/recordings/{rid}/files/{f0['video']}").content)
    n, _ = ffmpeg_frames(path)
    check(f0["frames"] <= n <= f0["frames"] + 2, f"ffmpeg decodes {n} frames, the CSV indexes {f0['frames']}")
    rec_dir = os.path.join(d.data_dir, "recordings", rid)
    check(not [x for x in os.listdir(rec_dir) if ".tmp" in x], "no temp files after recovery")
    d.wait_streaming("cam0", 60)
    return f"marked interrupted, {f0['frames']} frames indexed, ffmpeg decodes {n}"


def kill_during_config_save(binary, work, iterations=12):
    data = os.path.join(work, "kill-config")
    os.makedirs(data)
    d = Daemon(binary, data)
    written = {"orion"}
    rnd = random.Random(7)
    for it in range(iterations):
        d.start()
        stop = threading.Event()

        def hammer():
            i = 0
            s = requests.Session()
            while not stop.is_set():
                name = f"h{it}-{i}"
                written.add(name)
                try:
                    s.put(d.base + "/settings", json={"hostname": name, "recording": {"maxDiskUseMb": 1000 + i}}, timeout=2)
                    s.put(d.base + "/cameras/cam0/config", json={"nickname": f"n{i}", "source": "synthetic:empty",
                                                                 "enabled": False}, timeout=2)
                except requests.RequestException:
                    return
                i += 1
        ths = [threading.Thread(target=hammer, daemon=True) for _ in range(3)]
        for t in ths:
            t.start()
        time.sleep(rnd.uniform(0.2, 0.8))
        d.kill9()
        stop.set()
        for t in ths:
            t.join()
        with open(os.path.join(data, "config.json")) as f:
            j = json.load(f)   # must always parse
        check(j["settings"]["hostname"] in written, j["settings"]["hostname"])
    d.start()
    check(not [n for n in os.listdir(data) if "corrupt" in n], "never needed the corrupt-config fallback")
    check(not [n for n in os.listdir(data) if ".tmp" in n], "temp files cleaned on start")
    check("config.json was not readable" not in d.log_text() and "invalid values" not in d.log_text(),
          "no invalid config on any restart")
    d.stop()
    return f"{iterations} kills mid-save: config.json always complete and valid"


def kill_during_calibration_solve(binary, work):
    from e2e import render_charuco_views
    imgdir = os.path.join(work, "kill-calib-img")
    os.makedirs(imgdir)
    render_charuco_views(imgdir)
    data = os.path.join(work, "kill-calib")
    os.makedirs(data)
    d = Daemon(binary, data)
    d.start()
    try:
        r = d.put("/cameras/calib/config", {"nickname": "calib", "source": "file:" + imgdir,
                                            "mode": {"width": 1280, "height": 960, "fps": 8, "format": "GREY"}})
        check(r.status_code == 200, r.text)
        wait_for(lambda: d.cam_status("calib")["streaming"], 30, what="streaming")
        board = {"type": "charuco", "squaresX": 8, "squaresY": 6, "squareLengthMm": 40, "markerLengthMm": 30,
                 "dictionary": "DICT_5X5_100", "legacyPattern": False}
        check(d.post("/cameras/calib/calibration/session", {"board": board, "autoCapture": True}).status_code == 200, "session")
        wait_for(lambda: len(d.get("/cameras/calib/calibration/session").json()["captures"]) >= 10, 120, 0.5,
                 what="10 captures")
        check(d.post("/cameras/calib/calibration/session/solve").status_code == 202, "solve")
        state = d.get("/cameras/calib/calibration/session").json()["state"]
        d.kill9()
        check(state == "solving", f"kill did not land mid-solve (state {state})")
        d.start()
        check(d.get("/cameras/calib/calibrations").json() == [], "no partial calibration after a kill mid-solve")
        cdir = os.path.join(data, "calibrations")
        junk = [os.path.join(r, n) for r, _, fs in os.walk(cdir) for n in fs] if os.path.isdir(cdir) else []
        check(not junk, f"files left in calibrations/: {junk}")
        check(d.get("/cameras/calib/calibration/session").status_code == 404, "session does not survive (by design)")
        wait_for(lambda: d.cam_status("calib")["streaming"], 30, what="streaming after restart")
        # and a new session still works end to end
        d.post("/cameras/calib/calibration/session", {"board": board, "autoCapture": True})
        wait_for(lambda: len(d.get("/cameras/calib/calibration/session").json()["captures"]) >= 8, 120, 0.5)
        d.post("/cameras/calib/calibration/session/solve")
        s = wait_for(lambda: (lambda j: j["state"] in ("solved", "failed") and j)(
            d.get("/cameras/calib/calibration/session").json()), 120, 0.5)
        check(s["state"] == "solved", s.get("error"))
        check(d.post("/cameras/calib/calibration/session/accept").status_code == 200, "accept")
        return f"killed while '{state}': no calibration written, no junk files, a fresh session solves and saves"
    finally:
        d.stop()


# =============================================================================================
# Load
# =============================================================================================
def _burn(stop_at):
    x = 0
    while time.time() < stop_at:
        x = (x * 1103515245 + 12345) & 0xFFFFFFFF


def load_cpu_hog(rig):
    d = rig.d
    n = os.cpu_count() or 4
    stop_at = time.time() + 14
    procs = [multiprocessing.Process(target=_burn, args=(stop_at,)) for _ in range(n)]
    for p in procs:
        p.start()
    try:
        time.sleep(3)
        lats = [status_latency(d) for _ in range(5)]
        obs = {c: rig.collect(c, 4.0) for c in ("cam0", "cam1")}
        fps = {c: d.cam_status(c)["fps"] for c in ("cam0", "cam1")}
        p99 = {c: d.cam_status(c)["latencyP99Ms"] for c in ("cam0", "cam1")}
        sts = {c: audit(rig, c, obs[c], min_obs=60, ts_med_us=1500, ts_p99_us=5000) for c in obs}
    finally:
        for p in procs:
            p.join()
    check(max(lats) < 2.0, f"API latency under load {max(lats):.2f}s")
    METRICS["cpu_hog"] = {"hogs": n, "fps": fps, "latencyP99Ms": p99, "api_s_max": round(max(lats), 3),
                          **{c: sts[c] for c in sts}}
    return (f"{n} busy processes on {n} CPUs: fps {fps['cam0']:.0f}/{fps['cam1']:.0f}, latency p99 "
            f"{p99['cam0']:.0f}/{p99['cam1']:.0f} ms, API {max(lats) * 1000:.0f} ms max; capture timestamps stay exact "
            f"(med {sts['cam0'].get('ts_med_us')}/{sts['cam1'].get('ts_med_us')} µs)")


def settle(d, cams=("cam0", "cam1"), timeout=20):
    """Wait until the cameras are back at full rate (rate meters lag a previous fault)."""
    wait_for(lambda: all(d.cam_status(c)["fps"] > 57 for c in cams), timeout, 0.25, what="full frame rate")


def load_slow_clients(rig):
    d = rig.d
    settle(d)
    socks = [raw_request(d.port, "/api/v1/cameras/cam0/stream.mjpg?scale=1&quality=95&fps=30", rcvbuf=4096)
             for _ in range(8)]
    sse_socks = [raw_request(d.port, "/api/v1/events", rcvbuf=4096) for _ in range(4)]
    fps, lats = [], []
    t_end = time.time() + 12
    while time.time() < t_end:
        for s in socks + sse_socks:
            try:
                s.recv(512)
            except OSError:
                pass
        fps.append(min(d.cam_status("cam0")["fps"], d.cam_status("cam1")["fps"]))
        lats.append(status_latency(d))
        time.sleep(0.5)
    st = audit(rig, "cam0", rig.collect("cam0", 2.0), min_obs=90)
    rss = proc_stats(d.proc.pid)["VmRSS"]
    for s in socks + sse_socks:
        s.close()
    check(min(fps[4:]) > 55, f"slow clients slowed the pipeline: min fps {min(fps[4:])}")
    check(max(lats) < 1.0, f"API latency {max(lats):.2f}s")
    return f"8 MJPEG + 4 SSE clients reading 1 KB/s: pipeline min fps {min(fps[4:]):.0f}, API max {max(lats) * 1000:.0f} ms, RSS {rss // 1024} MB; {fmt_st(st)}"


def load_many_clients(rig):
    d = rig.d
    settle(d)
    base_fds = proc_stats(d.proc.pid)["fds"]
    socks, codes = [], []
    for _ in range(40):
        s = raw_request(d.port, "/api/v1/cameras/cam1/stream.mjpg?scale=4&fps=5")
        codes.append(read_status_line(s))
        socks.append(s)
    n200, n503 = codes.count(200), codes.count(503)
    check(n200 <= 32 and n503 >= 8 and n200 + n503 == 40, f"stream admission: {n200} x 200, {n503} x 503, other {codes}")
    # 400 concurrent short requests while 32 streams are open
    with cf.ThreadPoolExecutor(48) as ex:
        t0 = time.time()
        res = list(ex.map(lambda i: requests.get(d.base + ("/status" if i % 2 else "/cameras"), timeout=10).status_code,
                          range(400)))
        dt = time.time() - t0
    check(all(r == 200 for r in res), f"concurrent requests: {sorted(set(res))}")
    for s in socks:
        s.close()
    # 100 SSE clients that connect and vanish
    for _ in range(100):
        s = raw_request(d.port, "/api/v1/events")
        read_status_line(s)
        s.close()
    wait_for(lambda: proc_stats(d.proc.pid)["fds"] <= base_fds + 4, 20, 0.5, what="fds back to baseline")
    s = raw_request(d.port, "/api/v1/cameras/cam1/stream.mjpg?scale=4")
    check(read_status_line(s) == 200, "stream slots released")
    s.close()
    check(min(d.cam_status("cam0")["fps"], d.cam_status("cam1")["fps"]) > 55, "pipeline unaffected")
    return f"40 streams: {n200} admitted, {n503} x 503; 400 concurrent API calls OK in {dt:.1f}s; 100 vanishing SSE clients: fds back to {proc_stats(d.proc.pid)['fds']} (base {base_fds})"


def load_soak(rig, seconds):
    d = rig.d
    settle(d)
    pid = d.proc.pid
    samples = []
    stream = requests.get(d.base + "/cameras/cam0/stream.mjpg?scale=4&fps=10", stream=True, timeout=10)
    sse = Sse(d.base + "/events")
    stop = threading.Event()

    def drain():
        try:
            for _ in stream.iter_content(65536):
                if stop.is_set():
                    break
        except Exception:  # noqa: BLE001 - closed under us at the end
            pass
    th = threading.Thread(target=drain, daemon=True)
    th.start()
    for s in rig.subs.values():
        s.readQueue()
    t_start = time.time()
    n_obs = {c: 0 for c in rig.subs}
    seq_gaps = {c: 0 for c in rig.subs}
    last_seq = {c: None for c in rig.subs}
    errors = []
    rec_cycles = 0
    next_sample = t_start
    next_rec = t_start + 30
    recording = False
    off = rig.nt.offset_from_mono()
    truth = {c: d.truth(c) for c in rig.subs}
    ts_err = {c: [] for c in rig.subs}
    while time.time() - t_start < seconds:
        for c, s in rig.subs.items():
            for v in s.readQueue():
                o = decode_obs(bytes(v.value))
                n_obs[c] += 1
                if not finite_obs(o) or not o.synced:
                    errors.append(f"{c}: bad observation seq {o.frame_seq}")
                if last_seq[c] is not None and o.frame_seq != last_seq[c] + 1:
                    seq_gaps[c] += 1
                last_seq[c] = o.frame_seq
                if n_obs[c] % 50 == 0:
                    t = truth[c]
                    ts_err[c].append(o.capture_time_us - (t["t0MonoUs"] + o.frame_seq * t["periodUs"] + off))
        now = time.time()
        if now >= next_rec:   # record 20 s of every 60 s
            if not recording:
                r = d.post("/recording/start", {"label": "soak"})
                recording = r.status_code == 200
                rec_cycles += recording
                next_rec = now + 20
            else:
                d.post("/recording/stop")
                recording = False
                next_rec = now + 40
        if now >= next_sample:
            ps = proc_stats(pid)
            s = d.status()
            samples.append({"t": round(now - t_start), "rec": recording, "rss_mb": round(ps["VmRSS"] / 1024, 1),
                            "fds": ps["fds"], "threads": ps["Threads"],
                            "fps": [round(c["fps"], 1) for c in s["cameras"]],
                            "p99": [round(c["latencyP99Ms"], 1) for c in s["cameras"]], "nt": s["nt"]["connected"]})
            next_sample = now + 10
        time.sleep(0.05)
    if recording:
        d.post("/recording/stop")
    stop.set()
    sse.close()
    th.join(5)
    stream.close()
    METRICS["soak"] = {"seconds": seconds, "samples": samples, "observations": n_obs, "seq_gaps": seq_gaps,
                       "ts_err_med_us": {c: quantile([abs(x) for x in v], 0.5) for c, v in ts_err.items()},
                       "recordings": rec_cycles}
    check(d.alive(), "daemon alive")
    check(not errors, f"{len(errors)} bad observations, e.g. {errors[:3]}")
    for c in n_obs:
        check(n_obs[c] > 0.97 * 60 * seconds, f"{c}: {n_obs[c]} observations in {seconds}s")
        check(max(abs(x) for x in ts_err[c]) < 2000, f"{c}: timestamp error up to {max(abs(x) for x in ts_err[c])} µs")
    idle = [s for s in samples if not s["rec"] and s["t"] >= 60]
    check(all(min(s["fps"]) > 55 for s in samples[2:]), "fps stayed above 55")
    check(all(s["nt"] for s in samples), "NT stayed connected")
    rss_growth = 0.0
    if len(idle) >= 2:
        rss_growth = idle[-1]["rss_mb"] - idle[0]["rss_mb"]
        check(rss_growth < 25, f"RSS grew {rss_growth:.1f} MB between idle samples")
        check(max(s["fds"] for s in idle) - min(s["fds"] for s in idle) <= 4, "fd count drifts")
        check(max(s["threads"] for s in idle) == min(s["threads"] for s in idle), "thread count drifts")
    return (f"{seconds}s: {sum(n_obs.values())} observations, seq gaps {seq_gaps}, {rec_cycles} record cycles, RSS "
            f"{samples[0]['rss_mb']}->{samples[-1]['rss_mb']} MB (idle growth {rss_growth:+.1f} MB), fds "
            f"{min(s['fds'] for s in samples)}-{max(s['fds'] for s in samples)}, threads "
            f"{min(s['threads'] for s in samples)}-{max(s['threads'] for s in samples)}, p99 latency max "
            f"{max(max(s['p99']) for s in samples)} ms")


# =============================================================================================
# API abuse (own daemon: destructive calls are fine here)
# =============================================================================================
def api_abuse(binary, work):
    rig = Rig(binary, work, "abuse", nt=False)
    d = rig.d
    out = []
    try:
        rig.add_cam("cam0", "front", w=640, h=480, fps=30, calibrate=False)
        d.wait_streaming("cam0", 60)
        u = f"http://127.0.0.1:{d.port}"
        # oversized bodies
        r = requests.put(d.base + "/settings", data=b"{" + b" " * (2 << 20) + b"}", timeout=20,
                         headers={"Content-Type": "application/json"})
        check(r.status_code == 413, f"2 MB JSON -> {r.status_code}")
        # One model file is limited to 64 MB; an import may carry several (256 MB).
        r = requests.post(d.base + "/models?filename=big-640-640-yolov8n.rknn", data=b"\0" * (65 << 20), timeout=60)
        check(r.status_code == 413, f"65 MB model upload -> {r.status_code}")
        r = requests.post(d.base + "/system/import", data=b"\0" * (65 << 20), timeout=60)
        check(r.status_code == 400, f"65 MB of zeros as an import -> {r.status_code}")
        r = requests.post(d.base + "/system/import", data=b"\0" * (257 << 20), timeout=120)
        check(r.status_code == 413, f"257 MB import -> {r.status_code}")
        out.append("oversized bodies -> 413")
        # pathological JSON
        for name, body in (("deep nesting", b"[" * 200000 + b"]" * 200000), ("NaN", b'{"teamNumber": NaN}'),
                           ("invalid UTF-8", b'{"hostname": "\xff\xfe"}'), ("trailing junk", b'{"hostname":"a"} x'),
                           ("huge number", b'{"teamNumber": 1e400}'), ("dup keys", b'{"teamNumber":1,"teamNumber":"x"}'),
                           ("null", b"null"), ("empty", b""), ("unicode", '{"hostname": "ünï‮code"}'.encode())):
            r = requests.put(d.base + "/settings", data=body, timeout=20, headers={"Content-Type": "application/json"})
            check(r.status_code < 500 and d.alive(), f"{name}: {r.status_code}")
        out.append("pathological JSON -> 4xx")
        # bad values
        for path, body in (("/cameras/cam0/config", {"mode": {"width": -1, "height": 10, "fps": 1e308, "format": "X"}}),
                           ("/cameras/cam0/config", {"source": "v4l2:/../../etc/passwd"}),
                           ("/cameras/cam0/config", {"robotToCamera": {"x": float("1e999") if False else 1e300}}),
                           ("/cameras/" + "a" * 300 + "/config", {"source": "synthetic:empty"}),
                           ("/cameras/..%2F..%2Fetc/config", {"source": "synthetic:empty"}),
                           ("/cameras/cam0/controls", {"exposure_time_absolute": "high"}),
                           ("/settings", {"recording": {"maxDiskUseMb": -5}}),
                           ("/fields/..%2Fconfig", {"tags": []})):
            r = d.put(path, body)
            check(400 <= r.status_code < 500, f"PUT {path} {body} -> {r.status_code}")
        out.append("invalid values / ids -> 400")
        # traversal / long URLs / header floods
        for path in ("/api/v1/recordings/..%2F..%2F..%2Fetc/files/passwd", "/api/v1/recordings/x/files/..%2F..%2Fconfig.json",
                     "/%2e%2e/%2e%2e/etc/passwd", "/../../../etc/passwd", "/api/v1/fields/..%2F..%2Fconfig"):
            r = requests.get(u + path, timeout=5)
            leaked = b"root:" in r.content or b"schemaVersion" in r.content
            spa = r.status_code == 200 and b"<html" in r.content.lower()   # client-side route fallback
            check(not leaked and (r.status_code in (400, 404) or spa), f"{path} -> {r.status_code}")
        r = requests.get(u + "/api/v1/status?" + "a" * 200000, timeout=10)
        check(r.status_code in (200, 400, 414, 431), f"200 KB URL -> {r.status_code}")
        try:
            r = requests.get(d.base + "/status", headers={f"X-{i}": "y" * 100 for i in range(2000)}, timeout=10)
            check(r.status_code in (200, 400, 431), f"2000 headers -> {r.status_code}")
        except requests.ConnectionError:
            pass   # closing the connection is an acceptable answer
        out.append("traversal / long URL / header flood rejected")
        # garbage on the socket
        for junk in (b"\x16\x03\x01\x02\x00" + os.urandom(300), b"GET / HTTP/9.9\r\n\r\n", b"\r\n" * 5000,
                     b"POST /api/v1/recording/start HTTP/1.1\r\nContent-Length: 99999999999\r\n\r\n{}",
                     b"POST /api/v1/recording/start HTTP/1.1\r\nTransfer-Encoding: chunked\r\n\r\nzz\r\n"):
            s = socket.create_connection(("127.0.0.1", d.port), timeout=5)
            try:
                s.sendall(junk)
                s.recv(4096)
            except OSError:
                pass
            s.close()
        check(d.alive() and d.get("/status").status_code == 200, "alive after socket garbage")
        out.append("raw socket garbage survived")
        # slowloris: 48 connections trickling headers; the API must keep answering
        slow = []
        for _ in range(48):
            s = socket.create_connection(("127.0.0.1", d.port), timeout=5)
            s.sendall(b"GET /api/v1/status HTTP/1.1\r\nHost: x\r\n")
            slow.append(s)
        lats = []
        for k in range(6):
            for s in slow:
                try:
                    s.sendall(b"X-a: b\r\n")
                except OSError:
                    pass
            lats.append(status_latency(d))
            time.sleep(1)
        for s in slow:
            s.close()
        check(max(lats) < 2.0, f"API under slowloris {max(lats):.2f}s")
        out.append(f"48 slowloris connections: API {max(lats) * 1000:.0f} ms max")
        # random fuzz over every route (seeded), nothing may 500 or kill the daemon
        rnd = random.Random(1234)
        paths = ["/status", "/settings", "/logs?limit=%s", "/cameras", "/cameras/%s", "/cameras/%s/config",
                 "/cameras/%s/controls", "/cameras/%s/snapshot.jpg?scale=%s", "/cameras/%s/calibrations",
                 "/cameras/%s/calibrations/%sx%s", "/cameras/%s/calibration/session",
                 "/cameras/%s/calibration/session/capture", "/cameras/%s/calibration/session/solve",
                 "/cameras/%s/calibration/session/accept", "/cameras/%s/calibration/session/captures/%s",
                 "/calibration/board.svg?type=%s&squaresX=%s&squaresY=%s", "/fields", "/fields/%s", "/recording",
                 "/recording/start", "/recording/stop", "/recordings", "/recordings/%s", "/recordings/%s/files/%s",
                 "/recordings/%s/download", "/system/export", "/system/reboot", "/nope/%s"]
        atoms = ["cam0", "cam1", "0", "-1", "99999999999", "%00", "..", "%2e%2e", "a" * 300, "ü", "1e9", "null", "",
                 "charuco", "chessboard", "NaN", "640", "480"]
        bodies = [None, {}, [], "x", 1, {"a": 1}, {"source": "synthetic:empty"}, {"mode": {"fps": -1}},
                  {"board": {"type": "charuco", "squaresX": 1000000, "squaresY": 1000000}},
                  {"board": {"type": "chessboard", "innerCornersX": 2, "innerCornersY": 2, "squareLengthMm": 0}},
                  {"cameras": ["cam0"] * 1000}, {"label": "x" * 100}, {"exposure_time_absolute": None},
                  {"nickname": ""}, {"cameraMatrix": [float("1e300")] * 9, "width": 1, "height": 1}]
        bad = []
        counts = {}
        for i in range(2500):
            p = paths[rnd.randrange(len(paths))]
            p = p % tuple(rnd.choice(atoms) for _ in range(p.count("%s")))
            m = rnd.choice(["GET", "PUT", "POST", "DELETE", "PATCH"])
            b = rnd.choice(bodies)
            try:
                r = d.s.request(m, d.base + p, json=b, timeout=30) if b is not None else d.s.request(m, d.base + p, timeout=30)
            except requests.RequestException as e:
                bad.append(f"{m} {p}: {type(e).__name__}")
                continue
            counts[r.status_code] = counts.get(r.status_code, 0) + 1
            if r.status_code >= 500 and r.status_code not in OK_5XX:
                bad.append(f"{m} {p} {json.dumps(b)[:60]} -> {r.status_code} {r.text[:80]}")
            if not d.alive():
                bad.append(f"daemon died after {m} {p}")
                break
            if r.status_code == 200 and m == "POST" and p.startswith("/recording/start"):
                d.post("/recording/stop")
        check(not bad, f"{len(bad)} bad responses, e.g. {bad[:4]}")
        out.append(f"2500 random requests: {dict(sorted(counts.items()))}")
        # concurrent read-modify-write config updates (fresh camera: the fuzz may have deleted cam0)
        r = d.put("/cameras/cc/config", {"nickname": "cc", "source": "synthetic:empty",
                                         "mode": {"width": 320, "height": 240, "fps": 30, "format": "GREY"}})
        check(r.status_code == 200, r.text)

        def put(i):
            r_ = d.put("/cameras/cc/config", {"pose": {"maxAmbiguity": round(0.01 * (i + 1), 2)},
                                                "stream": {"quality": 50 + i}})
            return r_.status_code, r_.text[:200]
        with cf.ThreadPoolExecutor(16) as ex:
            res = list(ex.map(put, range(32)))
        check(all(x[0] == 200 for x in res), [x for x in res if x[0] != 200][:2])
        cfg = d.get("/cameras/cc").json()["config"]
        with open(os.path.join(d.data_dir, "config.json")) as f:
            disk = json.load(f)["cameras"]["cc"]
        check(disk["pose"]["maxAmbiguity"] == cfg["pose"]["maxAmbiguity"] and disk["stream"]["quality"] == cfg["stream"]["quality"],
              "saved config == live config after concurrent PUTs")
        check(round((cfg["pose"]["maxAmbiguity"] - 0.01) * 100) == cfg["stream"]["quality"] - 50,
              "fields of one PUT were applied together (no torn update)")
        out.append("32 concurrent config PUTs: consistent, saved == live")
        check(d.alive(), "alive")
        return "; ".join(out)
    finally:
        rc = rig.close()
        check(rc in (None, 0), f"exit code {rc} after abuse")


# =============================================================================================
def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--binary", default=os.path.join(os.path.dirname(__file__), "../../build/daemon-host/daemon/oriond"))
    ap.add_argument("--soak-seconds", type=int, default=600)
    ap.add_argument("--only", default="", help="comma-separated substrings of scenario names to run")
    ap.add_argument("--keep", action="store_true")
    args = ap.parse_args()
    binary = os.path.abspath(args.binary)
    work = tempfile.mkdtemp(prefix="orion-faults-")
    only = [x for x in args.only.split(",") if x]

    def want(name):
        return not only or any(o in name or name in o for o in only)

    def run(name, fn, *a):
        if want(name):
            R.run(name, fn, *a)

    try:
        # ---- independent daemons ---------------------------------------------------------------
        run("nt.absent: no robot at startup, robot appears later (NT sync fallback)", nt_absent, binary, work)
        run("discovery.blackhole-first: dead first candidate does not delay the live one", disc_blackhole_first, binary, work)
        run("discovery.server-moves: robot moves between candidates mid-run", disc_server_moves, binary, work)
        run("discovery.unresolvable: a host name that never resolves", disc_unresolvable, binary, work)
        run("discovery.timesync-follows: UDP time sync follows the NT host", disc_timesync_follows, binary, work)
        if any(want(n) for n in ("storage.", "power.")):
            srig = StorageRig(binary, work)
            try:
                run("storage.readonly: data dir read-only (save, controls, recording, restart)", storage_readonly, srig)
                run("storage.enospc-recording: ENOSPC while recording", storage_enospc_recording, srig)
                run("storage.enospc-config: ENOSPC during config / calibration save", storage_enospc_config, srig)
                run("power.kill9-recording: kill -9 while recording", kill_during_recording, srig)
                run("storage.corrupt: corrupt config / calibration / layout / sidecar files", storage_corrupt_files, srig)
                run("storage.retention: size cap and near-full disk", storage_retention, srig)
            finally:
                srig.close()
        run("power.kill9-config: kill -9 during config saves (12x)", kill_during_config_save, binary, work)
        run("power.kill9-calibration: kill -9 during calibration solve", kill_during_calibration_solve, binary, work)
        run("api.abuse: oversized / malformed / traversal / slowloris / fuzz / concurrent PUTs", api_abuse, binary, work)
        if want("bandwidth."):
            import bandwidth_faults  # noqa: PLC0415
            brig = None
            try:
                brig = bandwidth_faults.BwRig(binary, work)
                for name, fn in bandwidth_faults.SCENARIOS:
                    if want(name):
                        brig.reset()
                    run(name, fn, brig)
            finally:
                if brig is not None:
                    rc = brig.close()
                    R.add("bandwidth rig clean shutdown", "pass" if rc in (None, 0) else "fail", f"exit {rc}")

        # ---- main rig: two cameras, NT through a proxy, UDP time sync direct ------------------------
        main_names = ("camera.", "tracking.", "nt.restart", "nt.black", "nt.lat", "nt.clock", "nt.malformed", "pose.", "load.")
        if any(want(n) for n in main_names):
            rig = Rig(binary, work, "main", proxy=True,
                      cams=(("cam0", "front", "MJPG", "?pin=1", R2C0), ("cam1", "back", "YUYV", "?seed=2", R2C1)))
            try:
                rig.wait_synced("udp", 30)
                time.sleep(1.5)
                run("camera.unplug-replug", cam_unplug_replug, rig)
                run("camera.stall (watchdog)", cam_stall, rig)
                run("camera.low-fps", cam_low_fps, rig)
                run("camera.corrupt-frames (MJPEG + raw)", cam_corrupt, rig)
                run("camera.bad-timestamps (zero / backwards / jump)", cam_bad_timestamps, rig)
                run("camera.usb-starvation (late delivery, short frames)", cam_usb_starvation, rig)
                run("camera.open-failure", cam_open_failure, rig)
                run("camera.control-write-failure", cam_control_failure, rig)
                run("camera.identity (model change, port move)", cam_identity, rig)
                run("tracking.unplug: camera unplug / replug resets tracking, recovers", tracking_unplug, rig)
                run("tracking.frame-gap: capture gap and timestamp-source switch", tracking_frame_gap, rig)
                run("tracking.resolution: mode change resets tracking, recovers", tracking_resolution, rig)
                run("tracking.clock-step: robot clock step resets tracking, recovers", tracking_clock_step, rig)
                run("tracking.cpu-hog: tracking on under full CPU load", tracking_cpu_hog, rig)
                run("tracking.calibration: tracking enabled during a calibration session", tracking_calibration, rig)
                run("nt.restart: robot code restart (NT + UDP server, new epoch)", nt_restart, rig)
                run("nt.blackhole: link accepts bytes, delivers nothing", nt_blackhole, rig)
                run("nt.latency: delay / jitter / asymmetry, UDP vs NT sync", nt_latency, rig)
                run("nt.clock-step: UDP server clock forward / backwards / new epoch", nt_clock_step, rig)
                run("nt.clock-step (NT-only path)", nt_clock_step_nt_only, rig)
                run("nt.malformed: bad WS payloads, framing garbage, wrong-typed topics, bad UDP replies", nt_malformed, rig)
                run("pose.uncalibrated", pose_uncalibrated, rig)
                run("pose.mode-mismatch (strict per-mode calibration)", pose_mode_mismatch, rig)
                run("pose.wrong-layout", pose_wrong_layout, rig)
                run("pose.far-and-empty scenes", pose_far_and_empty, rig)
                run("pose.heading (true gyro / gyro off by 90°)", pose_heading, rig)
                run("load.cpu-hog", load_cpu_hog, rig)
                run("load.slow-clients", load_slow_clients, rig)
                run("load.many-clients", load_many_clients, rig)
                run(f"load.soak ({args.soak_seconds}s, 2 cameras, NT, stream, SSE, periodic recording)", load_soak, rig,
                    args.soak_seconds)
                check(rig.d.alive(), "main daemon alive")
            finally:
                rc = rig.close()
                if rc not in (None, 0):
                    R.add("main rig clean shutdown", "fail", f"exit {rc}")
                else:
                    R.add("main rig clean shutdown (SIGTERM -> exit 0)", "pass")
    finally:
        print("\nmetrics:", json.dumps(METRICS, indent=1, default=str)[:20000])
        if args.keep:
            print("work dir kept:", work)
        else:
            shutil.rmtree(work, ignore_errors=True)
    return 0 if R.summary() else 1


if __name__ == "__main__":
    sys.exit(main())
