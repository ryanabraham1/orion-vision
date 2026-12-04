#!/usr/bin/env python3
"""Measure what oriond puts on the network, at the socket (client side), with no budget:

  (a) MJPEG preview bytes/s per (fps, scale, quality) point, on clean / default / noisy / clutter frames
  (b) SSE /events as the dashboard opens it (unfiltered), 1 and 2 cameras, sseFrameHz 10 vs 30
  (c) NT: oriond -> server, and server -> a dashboard subscribed to all of /orion/ (2 cameras
      1600x1200 @ 60 fps, 0 / 4 / 8 tags, convenience topics on / 10 Hz / off), per-topic cost,
      and a client that does not subscribe to the camera topics (must cost ~nothing)
  (d) GET /status polling

    .deps/py/venv/bin/python daemon/tests/bandwidth_measure.py --binary build/daemon-host/daemon/oriond \
        [--parts a,b,c,d] [--seconds 5] [--json out.json]

Every number is bytes counted on the wire (TCP payload; HTTP/WS framing included, TCP/IP headers
not), over a `--seconds` window after a 2 s settle.
"""
from __future__ import annotations

import argparse
import json
import os
import socket
import sys
import threading
import time

import requests

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from hlib import Daemon, NtServer, wait_for  # noqa: E402

R2C = {"x": 0.3, "y": 0.0, "z": 0.5, "rollDeg": 0, "pitchDeg": 0, "yawDeg": 0}
SETTLE = 2.0


def wall_layout():
    """8 tags (ids 101-108) on a wall 1.7 m in front of the 'static' scene's camera."""
    tags = []
    i = 101
    for z in (0.3, 0.7):
        for y in (3.86 - 0.75, 3.86 - 0.25, 3.86 + 0.25, 3.86 + 0.75):
            tags.append({"ID": i, "pose": {"translation": {"x": 5.5, "y": y, "z": z},
                                           "rotation": {"quaternion": {"W": 1.0, "X": 0.0, "Y": 0.0, "Z": 0.0}}}})
            i += 1
    return {"tags": tags, "field": {"length": 16.541, "width": 8.069}}


class CountProxy:
    """TCP forwarder that counts bytes in each direction (up = client -> target)."""

    def __init__(self, target_port):
        self.target = target_port
        self.up = 0
        self.down = 0
        self.lock = threading.Lock()
        self.ls = socket.socket()
        self.ls.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.ls.bind(("127.0.0.1", 0))
        self.ls.listen(8)
        self.ls.settimeout(0.2)
        self.port = self.ls.getsockname()[1]
        self.stop_flag = False
        threading.Thread(target=self._accept, daemon=True).start()

    def _accept(self):
        while not self.stop_flag:
            try:
                c, _ = self.ls.accept()
            except (socket.timeout, OSError):
                continue
            try:
                s = socket.create_connection(("127.0.0.1", self.target), timeout=2)
            except OSError:
                c.close()
                continue
            for a, b, d in ((c, s, "up"), (s, c, "down")):
                threading.Thread(target=self._pump, args=(a, b, d), daemon=True).start()

    def _pump(self, a, b, d):
        a.settimeout(0.2)
        while not self.stop_flag:
            try:
                data = a.recv(65536)
            except socket.timeout:
                continue
            except OSError:
                break
            if not data:
                break
            with self.lock:
                if d == "up":
                    self.up += len(data)
                else:
                    self.down += len(data)
            try:
                b.sendall(data)
            except OSError:
                break
        for x in (a, b):
            try:
                x.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass

    def counts(self):
        with self.lock:
            return self.up, self.down

    def rate(self, seconds):
        u0, d0 = self.counts()
        time.sleep(seconds)
        u1, d1 = self.counts()
        return (u1 - u0) / seconds, (d1 - d0) / seconds

    def close(self):
        self.stop_flag = True
        self.ls.close()


def read_stream(url, seconds, settle=SETTLE):
    """Bytes/s and frames/s of an HTTP streaming response, counted after `settle`."""
    r = requests.get(url, stream=True, timeout=10)
    if r.status_code != 200:
        return {"status": r.status_code, "error": r.text[:200]}
    t0 = time.monotonic()
    n = frames = 0
    t_start = None
    for chunk in r.raw.stream(65536, decode_content=False):
        now = time.monotonic()
        if t_start is None:
            if now - t0 < settle:
                continue
            t_start = now
        n += len(chunk)
        frames += chunk.count(b"--orionframe")
        if now - t_start >= seconds:
            break
    el = time.monotonic() - t_start if t_start else 1
    r.close()
    return {"status": 200, "Bps": n / el, "fps": frames / el, "bytesPerFrame": n / max(1, frames)}


def mbps(bps):
    return bps * 8 / 1e6


# ---------------------------------------------------------------------------------------------
POINTS = [  # name, fps, scale, quality
    ("floor", 2, 8, 30), ("low", 10, 4, 50), ("medium", 15, 2, 60), ("high", 30, 2, 70),
    ("high@60fps", 60, 2, 70), ("full", 30, 1, 85)]
SCENES = [("clean", "field", "?noise=0"), ("default", "field", ""), ("noisy", "field", "?noise=5"),
          ("clutter", "clutter", "")]


def part_a(binary, seconds, out):
    d = Daemon(binary).start()
    rows = []
    try:
        for label, scene, q in SCENES:
            d.add_synthetic("cam0", "a", scene=scene, query=q, r2c=R2C)
            d.wait_streaming("cam0")
            time.sleep(1.0)
            for name, fps, sc, qual in POINTS:
                r = read_stream(f"{d.base}/cameras/cam0/stream.mjpg?overlay=0&fps={fps}&scale={sc}&quality={qual}",
                                seconds)
                row = {"scene": label, "point": name, "fps": fps, "scale": sc, "quality": qual,
                       "w": 1600 // sc, "h": 1200 // sc, **r}
                rows.append(row)
                print(f"(a) {label:8s} {name:11s} {1600 // sc}x{1200 // sc} @ {fps} q{qual}: "
                      f"{mbps(r['Bps']):6.2f} Mbit/s, {r['fps']:.1f} fps, {r['bytesPerFrame'] / 1024:.1f} KiB/frame",
                      flush=True)
    finally:
        d.stop()
    out["preview"] = rows


def part_b(binary, seconds, out):
    rows = []
    d = Daemon(binary).start()
    try:
        d.add_synthetic("cam0", "b0", scene="field", r2c=R2C)
        d.wait_streaming("cam0")
        for ncam in (1, 2):
            if ncam == 2:
                d.add_synthetic("cam1", "b1", scene="clutter", r2c=R2C)
                d.wait_streaming("cam1")
            for hz in (10, 30):
                assert d.put("/settings", {"network": {"sseFrameHz": hz}}).status_code == 200
                time.sleep(0.5)
                r = read_stream(f"{d.base}/events", seconds)
                rows.append({"cameras": ncam, "sseFrameHz": hz, **r})
                print(f"(b) SSE, {ncam} camera(s), sseFrameHz {hz}: {mbps(r['Bps']):.3f} Mbit/s "
                      f"({r['Bps'] / 1024:.1f} KiB/s)", flush=True)
        st = d.get("/status")
        out["statusBytes2cam"] = len(st.content)
        rows_d = []
        for ncam_hz in (1, 4):
            rows_d.append({"cameras": 2, "pollHz": ncam_hz, "Bps": len(st.content) * ncam_hz})
        out["status"] = rows_d
        print(f"(d) GET /status with 2 cameras: {len(st.content)} bytes; 1 Hz poll {mbps(len(st.content)):.3f} "
              f"Mbit/s, 4 Hz {mbps(4 * len(st.content)):.3f} Mbit/s", flush=True)
    finally:
        d.stop()
    out["sse"] = rows


def part_c(binary, seconds, out):
    import ntcore  # noqa: PLC0415
    nt = NtServer()
    p_cam = CountProxy(nt.port)    # oriond <-> server (robot side, wired)
    p_dash = CountProxy(nt.port)   # server <-> dashboard (crosses the radio)
    d = Daemon(binary).start()
    rows = []
    dash = None
    try:
        assert d.put("/fields/bw8", wall_layout()).status_code == 200
        assert d.put("/settings", {"ntServer": f"127.0.0.1:{p_cam.port}", "teamNumber": 9999,
                                   "fieldLayout": "bw8"}).status_code == 200
        for cam in ("cam0", "cam1"):
            d.add_synthetic(cam, "n" + cam[-1], scene="static", r2c=R2C)
        for cam in ("cam0", "cam1"):
            d.wait_streaming(cam, fps=55)
            d.calibrate_from_truth(cam)   # so pose / tag_poses are published as on a real robot
        wait_for(lambda: len(nt.connections()) >= 1, 15, what="oriond NT connected")

        dash = ntcore.NetworkTableInstance.create()
        dash.startClient4("dashboard")
        dash.setServer("127.0.0.1", p_dash.port)
        wait_for(lambda: dash.isConnected(), 10, what="dashboard connected")

        def set_tags(n):
            ids = [] if n == 8 else ([101, 102, 103, 104] if n == 4 else [999])
            for cam in ("cam0", "cam1"):
                r = d.put(f"/cameras/{cam}/config", {"detector": {"allowedIds": ids}})
                assert r.status_code == 200, r.text

        def measure(label, sub_prefixes, opts, **extra):
            subs = ntcore.MultiSubscriber(dash, sub_prefixes, opts) if sub_prefixes else None
            time.sleep(SETTLE)
            u0, _ = p_cam.counts()
            _, d0 = p_dash.counts()
            time.sleep(seconds)
            u1, _ = p_cam.counts()
            _, d1 = p_dash.counts()
            if subs:
                subs.close()
            row = {"case": label, "orionToServerBps": (u1 - u0) / seconds, "serverToDashBps": (d1 - d0) / seconds,
                   **extra}
            rows.append(row)
            print(f"(c) {label:58s} oriond->server {mbps(row['orionToServerBps']):6.3f} Mbit/s   "
                  f"server->dashboard {mbps(row['serverToDashBps']):6.3f} Mbit/s", flush=True)
            time.sleep(0.5)
            return row

        all_opts = ntcore.PubSubOptions(sendAll=True, periodic=0.005)   # logging dashboard (AdvantageScope-like)
        def_opts = ntcore.PubSubOptions()                                # ntcore default (100 ms, latest value)
        for conv in (None, 10, 0):
            assert d.put("/settings", {"network": {"ntConvenienceHz": conv}}).status_code == 200
            for n in (0, 4, 8):
                if conv is not None and n != 8:
                    continue
                set_tags(n)
                time.sleep(1.0)
                cl = "every frame" if conv is None else ("off" if conv == 0 else f"{conv} Hz")
                measure(f"2 cams, {n} tags, convenience {cl}, sub /orion/ sendAll", ["/orion/"], all_opts,
                        tags=n, convenienceHz=conv, sub="all")
                if conv is None:
                    measure(f"2 cams, {n} tags, convenience {cl}, sub /orion/ default", ["/orion/"], def_opts,
                            tags=n, convenienceHz=conv, sub="default")
        assert d.put("/settings", {"network": {"ntConvenienceHz": None}}).status_code == 200
        set_tags(8)
        time.sleep(1.0)
        # Unsubscribed topics must cost nothing on the dashboard link.
        measure("no subscription", [], None, tags=8, sub="none")
        measure("sub /orion/status/ only", ["/orion/status/"], all_opts, tags=8, sub="status")
        # Per-topic cost (one camera's topics, sendAll), each with a fresh client so nothing else
        # is subscribed on that connection; also counts the values the client actually received.
        per = {}
        ntcore.NetworkTableInstance.destroy(dash)
        dash = None
        for t in ("observation", "pose", "tag_ids", "tag_poses", "tracking_mode", "fps", "latency_ms", "connected"):
            px = CountProxy(nt.port)
            c = ntcore.NetworkTableInstance.create()
            c.startClient4("dash-" + t)
            c.setServer("127.0.0.1", px.port)
            wait_for(c.isConnected, 10, what="per-topic client")
            sub = c.getTopic(f"/orion/n0/{t}").genericSubscribe(
                ntcore.PubSubOptions(sendAll=True, keepDuplicates=True, pollStorage=4000))
            time.sleep(SETTLE)
            sub.readQueue()
            _, d0 = px.counts()
            time.sleep(seconds)
            _, d1 = px.counts()
            n = len(sub.readQueue())
            del sub   # GenericSubscriber has no close(); destroying the instance releases it
            ntcore.NetworkTableInstance.destroy(c)
            px.close()
            per[t] = {"Bps": (d1 - d0) / seconds, "valuesPerS": n / seconds}
            print(f"(c) topic /orion/n0/{t:14s} {mbps(per[t]['Bps']):6.3f} Mbit/s, {n / seconds:5.1f} values/s, "
                  f"{(d1 - d0) / max(1, n):.0f} B/value", flush=True)
        out["ntPerTopic8tags"] = per
    finally:
        if dash is not None:
            ntcore.NetworkTableInstance.destroy(dash)
        d.stop()
        p_cam.close()
        p_dash.close()
        nt.close()
    out["nt"] = rows


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--binary", required=True)
    ap.add_argument("--parts", default="a,b,c")
    ap.add_argument("--seconds", type=float, default=5.0)
    ap.add_argument("--json")
    args = ap.parse_args()
    out = {}
    parts = args.parts.split(",")
    if "a" in parts:
        part_a(os.path.abspath(args.binary), args.seconds, out)
    if "b" in parts or "d" in parts:
        part_b(os.path.abspath(args.binary), args.seconds, out)
    if "c" in parts:
        part_c(os.path.abspath(args.binary), args.seconds, out)
    if args.json:
        with open(args.json, "w") as f:
            json.dump(out, f, indent=1)


if __name__ == "__main__":
    main()
