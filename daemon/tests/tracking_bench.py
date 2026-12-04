#!/usr/bin/env python3
"""Tracking on vs off: detect time and end-to-end latency per synthetic scene (one camera).

    .deps/py/venv/bin/python daemon/tests/tracking_bench.py --binary build/daemon-host/daemon/oriond \
        [--scenes field,clutter,sweep] [--size 1600x1200] [--seconds 8] [--tracking '{"scanBands": 8}']

Prints one row per scene and setting: latency medians from GET /status (rolling medians),
detector time p50/p99 per tracking mode, tracked fraction and pixel fraction.
"""
from __future__ import annotations

import argparse
import json
import os
import shutil
import sys
import tempfile
import time

sys.path.insert(0, os.path.dirname(os.path.abspath(__file__)))
from hlib import Daemon  # noqa: E402

R2C = {"x": 0.3, "y": 0.0, "z": 0.5, "rollDeg": 0, "pitchDeg": -10, "yawDeg": 0}


def measure(d, seconds):
    time.sleep(seconds)
    c = d.cam_status("cam0")
    t = c["tracking"]
    return {"fps": c["fps"], "detectMs": c["latencyMs"]["detect"], "totalMs": c["latencyMs"]["total"],
            "p99Ms": c["latencyP99Ms"], "tracked": t["trackedFraction"], "pixelFraction": t["meanPixelFraction"],
            "detectUs": t["detectUs"], "lastFallbackReason": t["lastFallbackReason"], "available": t["available"]}


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--binary", required=True)
    ap.add_argument("--scenes", default="field,clutter")
    ap.add_argument("--size", default="1600x1200")
    ap.add_argument("--seconds", type=float, default=8.0)
    ap.add_argument("--tracking", default="{}", help="extra tracking config (JSON) for the 'on' runs")
    args = ap.parse_args()
    w, h = (int(x) for x in args.size.split("x"))
    work = tempfile.mkdtemp(prefix="orion-trkbench-")
    rows = []
    try:
        for scene in args.scenes.split(","):
            data = os.path.join(work, scene)
            os.makedirs(data)
            d = Daemon(os.path.abspath(args.binary), data)
            d.start()
            try:
                d.add_synthetic("cam0", "bench", scene=scene, w=w, h=h, r2c=R2C)
                d.calibrate_from_truth("cam0")
                d.wait_streaming("cam0", 90)
                for label, cfg in (("off", {"enabled": False}), ("on", {"enabled": True, **json.loads(args.tracking)})):
                    r = d.put("/cameras/cam0/config", {"tracking": cfg})
                    assert r.status_code == 200, r.text
                    m = measure(d, args.seconds)
                    rows.append((scene, label, m))
                    du = m["detectUs"]
                    fmt = lambda k: f"{du[k]['p50']:.0f}/{du[k]['p99']:.0f} (n {du[k]['n']})" if du[k] else "-"  # noqa: E731
                    print(f"{scene:8s} {w}x{h} tracking {label:3s}: fps {m['fps']:.1f}, detect med {m['detectMs']:.2f} ms, "
                          f"total med {m['totalMs']:.2f} ms p99 {m['p99Ms']:.2f} ms; tracked {m['tracked']}, pixel "
                          f"fraction {m['pixelFraction']}; detect µs p50/p99 full {fmt('full')}, tracked "
                          f"{fmt('tracked')}, fallback {fmt('fallbackFull')}; last fallback {m['lastFallbackReason']}",
                          flush=True)
            finally:
                d.stop()
    finally:
        shutil.rmtree(work, ignore_errors=True)
    print(json.dumps([{"scene": s, "tracking": l, **m} for s, l, m in rows]))


if __name__ == "__main__":
    main()
