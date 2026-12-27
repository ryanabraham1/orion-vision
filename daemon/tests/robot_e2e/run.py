#!/usr/bin/env python3
"""Robot end-to-end test: oriond against a real robot program built on robotlib + WPILib.

robot_sim (C++, robotlib's OrionRobotState + OrionCamera, real ntcore) is the NT server and
the UDP time server, as robot code on a roboRIO / SystemCore is. oriond runs a synthetic camera
with known ground truth. Built and run once per WPILib generation (2026.2.2 and 2027 beta).

Checks, all on what robot code receives through OrionCamera::ReadAll():
  * observations arrive, valid, accepted by the default filter, time-synced via UDP
    (status syncSource == "udp"), capture timestamps in robot time within tolerance of the truth;
  * robot_to_camera: the daemon's dashboard transform is deliberately wrong (camera rendered with
    the true one): poses are off by the error until robot code calls SetRobotToCamera(), then exact;
  * heading: with headingConstrained=always, SetHeading() makes poses heading-constrained, and a
    gyro that is 90° wrong changes the result (so the values, not just the topic, arrive);
  * enabled + match: autoRecordOnEnable starts a recording on SetEnabled(true) named after
    SetMatch(), and stops it on SetEnabled(false);
  * robotlib's counters: pings answered, no malformed packets.

    .deps/py/venv/bin/python daemon/tests/robot_e2e/run.py --binary build/daemon-host/daemon/oriond
    ... --gen 2027                 one generation only (default: 2026 and 2027)
Exit 77 (ctest skip) if no WPILib is downloaded.
"""
from __future__ import annotations

import argparse
import json
import math
import os
import queue
import shutil
import subprocess
import sys
import tempfile
import threading
import time

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, os.path.join(HERE, ".."))
from hlib import Daemon, Results, check, free_port, mono_us, quantile, wait_for  # noqa: E402

ROOT = os.path.abspath(os.path.join(HERE, "..", "..", ".."))
NICK = "front"
W, H, FPS = 1280, 720, 60
R2C_TRUE = {"x": 0.3, "y": 0.0, "z": 0.5, "rollDeg": 0, "pitchDeg": -10, "yawDeg": 0}
R2C_WRONG = dict(R2C_TRUE, x=R2C_TRUE["x"] + 0.6)       # dashboard value 60 cm off
MATCH = "2027test_qm7"


def quat_rpy(roll, pitch, yaw):
    """WPILib Rotation3d(roll, pitch, yaw) (extrinsic X-Y-Z) as (w, x, y, z)."""
    cr, sr = math.cos(roll / 2), math.sin(roll / 2)
    cp, sp = math.cos(pitch / 2), math.sin(pitch / 2)
    cy, sy = math.cos(yaw / 2), math.sin(yaw / 2)
    return (cr * cp * cy + sr * sp * sy, sr * cp * cy - cr * sp * sy,
            cr * sp * cy + sr * cp * sy, cr * cp * sy - sr * sp * cy)


class Robot:
    """robot_sim process: commands on stdin, JSON lines on stdout."""

    def __init__(self, exe, nt_port):
        self.p = subprocess.Popen([exe, str(nt_port), NICK], stdin=subprocess.PIPE, stdout=subprocess.PIPE,
                                  stderr=sys.stderr, text=True, bufsize=1)
        self.nt_port = nt_port
        self.lock = threading.Lock()
        self.obs = []
        self.stats = {}
        self.replies = queue.Queue()
        self.hello = None
        hello = threading.Event()

        def reader():
            for line in self.p.stdout:
                try:
                    m = json.loads(line)
                except ValueError:
                    print("robot_sim:", line.rstrip())
                    continue
                if "obs" in m:
                    with self.lock:
                        self.obs.append(m["obs"])
                elif "stats" in m:
                    self.stats = m["stats"]
                elif "hello" in m:
                    self.hello = m
                    hello.set()
                else:
                    self.replies.put(m)
        threading.Thread(target=reader, daemon=True).start()
        check(hello.wait(10), "robot_sim did not start")

    def send(self, *words):
        self.p.stdin.write(" ".join(str(w) for w in words) + "\n")
        self.p.stdin.flush()

    def offset(self):
        """robot time (ntc::Now) - CLOCK_MONOTONIC, µs."""
        self.send("offset")
        return self.replies.get(timeout=5)["offset"]

    def collect(self, seconds):
        with self.lock:
            self.obs.clear()
        time.sleep(seconds)
        with self.lock:
            out, self.obs = self.obs, []
        return out

    def close(self):
        try:
            self.send("quit")
            self.p.wait(10)
        except Exception:  # noqa: BLE001
            self.p.kill()


def yaw_of(q):
    w, x, y, z = q
    return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def analyse(obs, truth, off):
    """Timestamp error vs the truth (robot time) and pose error of valid poses."""
    ts, pos, yaw = [], [], []
    for o in obs:
        k = o["seq"]
        ts.append(o["tsUs"] - (truth["t0MonoUs"] + k * truth["periodUs"] + off))
        if o["poseValid"]:
            p = truth["robotPoses"][k % truth["frames"]]
            pos.append(math.hypot(o["x"] - p[0], o["y"] - p[1]))
            dy = (o["yaw"] - yaw_of(p[3:7]) + math.pi) % (2 * math.pi) - math.pi
            yaw.append(abs(dy))
    st = {"n": len(obs), "synced": sum(o["timeSynced"] for o in obs), "valid": len(pos),
          "accepted": sum(o["accepted"] for o in obs),
          "hc": sum(o["headingConstrained"] for o in obs)}
    if ts:
        a = [abs(e) for e in ts]
        st.update(ts_med_us=round(quantile(a, 0.5)), ts_p99_us=round(quantile(a, 0.99)))
    if pos:
        st.update(pos_med_m=round(quantile(pos, 0.5), 4), pos_p95_m=round(quantile(pos, 0.95), 4),
                  yaw_med_deg=round(math.degrees(quantile(yaw, 0.5)), 3))
    return st


def fmt(st):
    return ", ".join(f"{k}={v}" for k, v in st.items())


def run_generation(gen, binary, keep, R):
    exe = os.path.join(ROOT, "build", f"robot-e2e-{gen}", "robot_sim")
    b = subprocess.run(["bash", os.path.join(HERE, "build.sh"), gen], capture_output=True, text=True)
    if b.returncode == 77:
        R.add(f"robot-e2e.wpilib{gen}", "n/t", b.stderr.strip())
        return None
    if b.returncode != 0:
        R.add(f"robot-e2e.wpilib{gen}", "fail", "build failed:\n" + b.stderr[-3000:])
        return False
    work = tempfile.mkdtemp(prefix=f"orion-robot-e2e-{gen}-")
    robot = Robot(exe, free_port())
    d = Daemon(binary, os.path.join(work, "data"), env={"ORION_TIMESYNC_PORT": str(robot.hello["udpPort"])})
    os.makedirs(d.data_dir, exist_ok=True)
    metrics = {}
    stop_heading = threading.Event()
    try:
        d.start()
        r = d.put("/settings", {"ntServer": f"127.0.0.1:{robot.nt_port}", "teamNumber": 9999,
                                "recording": {"autoRecordOnEnable": True}})
        check(r.status_code == 200, r.text)
        d.add_synthetic("cam0", NICK, scene="field", w=W, h=H, fps=FPS, query="?pin=1", r2c=R2C_TRUE)
        truth = d.calibrate_from_truth("cam0")
        d.wait_streaming("cam0", 60, fps=55)

        def synced():
            s = d.status()["nt"]
            return s["connected"] and s["timeSynced"] and s["syncSource"] == "udp" and s
        nt = wait_for(synced, 20, 0.1, what="daemon connected to the robot and synced via UDP")
        metrics["protocol"] = nt["protocol"]
        metrics["rttUs"] = nt["rttUs"]

        # ---- 1. observations, timestamps, sync source
        def basics():
            time.sleep(1.0)
            off = robot.offset()
            obs = robot.collect(3.0)
            st = analyse(obs, truth, off)
            check(st["n"] >= 0.9 * 3 * FPS, f"only {st['n']} observations in 3 s")
            check(st["synced"] == st["n"], f"{st['n'] - st['synced']} not timeSynced")
            check(st["valid"] >= 0.95 * st["n"], f"only {st['valid']}/{st['n']} valid poses")
            check(st["accepted"] == st["valid"], "DefaultFilter accepts every valid, synced, calibrated observation")
            check(st["ts_med_us"] < 200 and st["ts_p99_us"] < 1000, f"timestamp error {fmt(st)}")
            check(st["pos_med_m"] < 0.02, f"pose error {fmt(st)}")
            check(d.status()["nt"]["syncSource"] == "udp", "syncSource == udp")
            seqs = [o["seq"] for o in obs]
            check(seqs == sorted(seqs) and len(set(seqs)) == len(seqs), "frames in order, no duplicates")
            metrics["basic"] = st
            return f"{fmt(st)}; syncSource=udp, protocol {nt['protocol'] or '?'}, rtt {nt['rttUs']} µs"
        R.run(f"robot-e2e.wpilib{gen}.observations+timestamps", basics)

        # ---- 2. robot_to_camera override
        def r2c():
            r = d.put("/cameras/cam0/config", {"robotToCamera": R2C_WRONG})
            check(r.status_code == 200, r.text)
            time.sleep(1.0)
            off = robot.offset()
            wrong = analyse(robot.collect(1.5), truth, off)
            check(wrong.get("pos_med_m", 0) > 0.4, f"with the wrong dashboard transform poses should be ~0.6 m off: {fmt(wrong)}")
            q = quat_rpy(0, math.radians(R2C_TRUE["pitchDeg"]), 0)
            robot.send("r2c", R2C_TRUE["x"], R2C_TRUE["y"], R2C_TRUE["z"], *q)
            time.sleep(1.0)
            fixed = analyse(robot.collect(1.5), truth, off)
            check(fixed["valid"] > 60 and fixed["pos_med_m"] < 0.02,
                  f"SetRobotToCamera() must override the dashboard transform: {fmt(fixed)}")
            metrics["r2c"] = {"dashboardWrong": wrong, "override": fixed}
            return (f"dashboard transform 0.6 m off: pose err med {wrong['pos_med_m']} m; after SetRobotToCamera: "
                    f"med {fixed['pos_med_m']} m, p95 {fixed['pos_p95_m']} m")
        R.run(f"robot-e2e.wpilib{gen}.robot_to_camera", r2c)

        # ---- 3. heading
        bias = [0.0]

        def heading_loop():
            prev = None
            while not stop_heading.is_set():
                m = mono_us()
                k = (m - truth["t0MonoUs"]) / truth["periodUs"]
                k0 = math.floor(k)
                y0 = yaw_of(truth["robotPoses"][k0 % truth["frames"]][3:7])
                y1 = yaw_of(truth["robotPoses"][(k0 + 1) % truth["frames"]][3:7])
                dy = (y1 - y0 + math.pi) % (2 * math.pi) - math.pi
                yaw = y0 + dy * (k - k0)
                rate = dy / (truth["periodUs"] / 1e6)
                robot.send("heading", f"{yaw + bias[0]:.9f}", f"{rate:.6f}")
                prev = m
                time.sleep(0.005)
            return prev

        def heading():
            th = threading.Thread(target=heading_loop, daemon=True)
            th.start()
            r = d.put("/cameras/cam0/config", {"pose": {"headingConstrained": "always"}})
            check(r.status_code == 200, r.text)
            time.sleep(1.5)
            off = robot.offset()
            good = analyse(robot.collect(2.0), truth, off)
            check(good["hc"] > 0.5 * good["n"], f"only {good['hc']}/{good['n']} heading-constrained")
            check(good["valid"] > 0.8 * good["n"] and good["pos_med_m"] < 0.03, f"true gyro: {fmt(good)}")
            # ntcore's server sends a local publisher's values to clients every 100 ms unless robot
            # code flushes; frames captured > 50 ms after the newest heading sample get no heading.
            robot.send("flush", 1)
            time.sleep(0.5)
            flushed = analyse(robot.collect(2.0), truth, off)
            check(flushed["hc"] > 0.95 * flushed["n"] and flushed["pos_med_m"] < 0.03,
                  f"heading flushed every sample: {fmt(flushed)}")
            bias[0] = math.radians(90)
            time.sleep(1.0)
            bad = analyse(robot.collect(2.0), truth, off)
            check(bad["valid"] < good["valid"] or bad.get("yaw_med_deg", 0) > 1,
                  f"a gyro 90° off must change the solution: {fmt(bad)}")
            bias[0] = 0.0
            # Robot code keeps publishing (and flushing) every loop from here on. (Stopping the
            # flushes would expose an ntcore 2026.2.2 server quirk: the next periodic update to
            # clients is then delayed by seconds; 2027.0.0-alpha-6 did not do this.)
            metrics["heading"] = {"true": good, "trueFlushed": flushed, "off90": bad}
            return (f"true gyro: {good['hc']}/{good['n']} heading-constrained (NT default 100 ms batching), "
                    f"{flushed['hc']}/{flushed['n']} with Flush() after SetHeading; pose err med {flushed['pos_med_m']} m, "
                    f"yaw err med {flushed['yaw_med_deg']}°; gyro 90° off: {bad['valid']}/{bad['n']} valid, "
                    f"{bad['hc']} heading-constrained")
        R.run(f"robot-e2e.wpilib{gen}.heading", heading)
        d.put("/cameras/cam0/config", {"pose": {"headingConstrained": "auto"}})

        # ---- 4. enabled + match -> auto-record
        def enabled():
            robot.send("match", MATCH)
            time.sleep(0.3)
            check(not d.get("/recording").json()["active"], "not recording while disabled")
            t0 = time.time()
            robot.send("enabled", 1)
            st = wait_for(lambda: (lambda s: s["active"] and s)(d.get("/recording").json()), 5, 0.05,
                          what="auto-record on enable")
            started = time.time() - t0
            check(st["trigger"] == "auto", f"trigger {st['trigger']}")
            time.sleep(2.0)
            robot.send("enabled", 0)
            wait_for(lambda: not d.get("/recording").json()["active"], 5, 0.05, what="recording stops on disable")
            rec_id = d.get("/recording").json()["id"]
            rec = d.get(f"/recordings/{rec_id}").json()
            check(rec["match"] == MATCH, f"recording match {rec['match']!r}")
            check(MATCH in rec_id or MATCH in (rec.get("label") or ""), f"match not in the recording name: {rec_id}")
            frames = sum(f["frames"] for f in rec["files"])
            check(frames > 45, f"{frames} frames recorded")   # ~2 s at the default recording.maxFps = 30
            check(rec["timeSynced"], "recording is time-synced")
            metrics["record"] = {"startS": round(started, 3), "id": rec_id, "frames": frames}
            return f"recording started {started * 1000:.0f} ms after SetEnabled(true), id {rec_id}, {frames} frames, stopped on disable"
        R.run(f"robot-e2e.wpilib{gen}.enabled+match", enabled)

        def counters():
            time.sleep(1.1)
            s = robot.stats
            check(s.get("pings", 0) > 0, f"time server answered no pings: {s}")
            check(s.get("malformed", 1) == 0, f"malformed packets: {s}")
            check(s.get("connected") == 1 and s.get("fps", 0) > 50, f"connected / fps topics: {s}")
            metrics["robotlib"] = s
            return fmt(s)
        R.run(f"robot-e2e.wpilib{gen}.robotlib-counters", counters)
    except Exception as e:  # noqa: BLE001
        R.add(f"robot-e2e.wpilib{gen}", "fail", f"{type(e).__name__}: {e}")
    finally:
        stop_heading.set()
        if d.proc:
            d.stop()
        robot.close()
        if not keep:
            shutil.rmtree(work, ignore_errors=True)
        else:
            print("kept", work)
    return metrics


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--binary", required=True)
    ap.add_argument("--gen", choices=["2026", "2027"], action="append")
    ap.add_argument("--keep", action="store_true")
    ap.add_argument("--metrics", help="write metrics JSON here")
    a = ap.parse_args()
    R = Results()
    metrics = {}
    for gen in a.gen or ["2026", "2027"]:
        metrics[gen] = run_generation(gen, os.path.abspath(a.binary), a.keep, R)
    if a.metrics:
        with open(a.metrics, "w") as f:
            json.dump(metrics, f, indent=1)
    rc = 0 if R.summary() else 1
    if all(m is None for m in metrics.values()):
        return 77
    return rc


if __name__ == "__main__":
    sys.exit(main())
