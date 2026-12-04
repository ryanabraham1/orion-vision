#!/usr/bin/env python3
"""Tests for tools/hyperion-sync against a synthetic recording with known ground truth.

A variable-frame-rate MJPEG MKV (µs timestamps, like hyperiond's) is written where frame k is a flat gray image of level
20 + 3k, with jittered capture times, a burst of dropped frames and three unsynced frames at the
start. The sidecars are written exactly like hyperiond writes them, plus a .wpilog (written with
robotpy's wpiutil) containing the NT frame_index entries. Checks: the offset, the log cross-check,
sample-and-hold correctness of every frame of the constant-frame-rate export, zip input, errors.

    .deps/py/venv/bin/python tools/tests/test_hyperion_sync.py
"""
from __future__ import annotations

import importlib.machinery
import importlib.util
import json
import os
import random
import shutil
import subprocess
import sys
import tempfile
import zipfile

HERE = os.path.dirname(os.path.abspath(__file__))
TOOL = os.path.join(HERE, "..", "hyperion-sync")
loader = importlib.machinery.SourceFileLoader("hyperion_sync", TOOL)
spec = importlib.util.spec_from_loader("hyperion_sync", loader)
hs = importlib.util.module_from_spec(spec)
loader.exec_module(hs)

FAILS = []


def check(cond, msg):
    print(("ok   " if cond else "FAIL ") + msg)
    if not cond:
        FAILS.append(msg)


def ffmpeg():
    import imageio_ffmpeg
    return imageio_ffmpeg.get_ffmpeg_exe()


def _ebml_size(n):
    return bytes([0x01]) + n.to_bytes(7, "big")


def _el(eid, payload):
    return eid.to_bytes((eid.bit_length() + 7) // 8, "big") + _ebml_size(len(payload)) + payload


def _uint(eid, v):
    return _el(eid, v.to_bytes(max(1, (v.bit_length() + 7) // 8), "big"))


def write_mkv(path, jpegs, pts_us, w, h):
    """Minimal Matroska writer (1 µs TimestampScale, one cluster per frame, like hyperiond)."""
    head = _el(0x1A45DFA3, _uint(0x4286, 1) + _uint(0x42F7, 1) + _uint(0x42F2, 4) + _uint(0x42F3, 8)
               + _el(0x4282, b"matroska") + _uint(0x4287, 4) + _uint(0x4285, 2))
    info = _el(0x1549A966, _uint(0x2AD7B1, 1000) + _el(0x4D80, b"test") + _el(0x5741, b"test"))
    track = _el(0xAE, _uint(0xD7, 1) + _uint(0x73C5, 1) + _uint(0x83, 1) + _el(0x86, b"V_MJPEG")
                + _el(0xE0, _uint(0xB0, w) + _uint(0xBA, h)))
    body = info + _el(0x1654AE6B, track)
    for j, t in zip(jpegs, pts_us):
        body += _el(0x1F43B675, _uint(0xE7, t) + _el(0xA3, bytes([0x81, 0, 0, 0x80]) + j))
    with open(path, "wb") as f:
        f.write(head + bytes.fromhex("18538067") + bytes([0x01, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF, 0xFF]) + body)


def build_recording(d, n=70, seed=1):
    import cv2
    import numpy as np
    rng = random.Random(seed)
    W, H = 64, 48
    M0 = 5_000_123_457                     # CLOCK_MONOTONIC µs of t = 0
    OFF = 1_796_000_000_000_437            # robot time - monotonic
    times = []
    t = 0
    for k in range(n):
        times.append(t)
        t += 16_667 + rng.randint(-900, 900)
        if k == 30:
            t += 83_000                    # five frames' worth of drops
    rows = []
    for k, tk in enumerate(times):
        mono = M0 + tk
        synced = 0 if k < 3 else 1
        server = mono + OFF + (0 if synced else 25_000)   # unsynced stamps are wrong on purpose
        rows.append((k, mono, server, synced, 2000, 3, 0))
    jpegs = [cv2.imencode(".jpg", np.full((H, W), 20 + 3 * k, np.uint8), [cv2.IMWRITE_JPEG_QUALITY, 95])[1].tobytes()
             for k in range(n)]
    write_mkv(os.path.join(d, "front.mkv"), jpegs, times, W, H)
    with open(os.path.join(d, "front.frames.csv"), "w") as f:
        f.write("frame_index,capture_mono_us,capture_server_us,synced,exposure_us,num_tags,file_offset\n")
        for r in rows:
            f.write(",".join(map(str, r)) + "\n")
    meta = {"camera": "cam0", "nickname": "front", "video": "front.mkv", "index": "front.frames.csv", "width": W,
            "height": H, "complete": True, "frames": n, "startMonoUs": rows[0][1], "startServerUs": rows[0][2],
            "startSynced": False}
    with open(os.path.join(d, "front.json"), "w") as f:
        json.dump(meta, f)
    return rows, OFF


def write_wpilog(path, rows, skip_first=10):
    from wpiutil import DataLogWriter
    from wpiutil.log import IntegerLogEntry, StringLogEntry
    log = DataLogWriter(path, "hyperion-sync test")
    e = IntegerLogEntry(log, "NT:/hyperion/front/recording/frame_index")
    other = IntegerLogEntry(log, "NT:/hyperion/back/recording/frame_index")
    s = StringLogEntry(log, "NT:/hyperion/front/recording/file")
    s.append("20261203-120000/front.mkv", rows[0][2])
    for r in rows[skip_first:]:        # the log started late: frame 0 is not in it
        e.append(r[0], r[2])
        other.append(r[0], r[2] + 999)
    log.flush()
    log.stop()


def decode_levels(path):
    p = subprocess.run([ffmpeg(), "-v", "error", "-i", path, "-vf", "scale=8:6", "-fps_mode", "passthrough", "-f", "rawvideo", "-pix_fmt", "gray", "-"],
                       capture_output=True, check=True)
    n = len(p.stdout) // 48
    return [sum(p.stdout[i * 48:(i + 1) * 48]) / 48 for i in range(n)]


def main():
    work = tempfile.mkdtemp(prefix="hyperion-sync-test-")
    try:
        rec = os.path.join(work, "20261203-120000")
        os.makedirs(rec)
        rows, OFF = build_recording(rec)
        start_mono = rows[0][1]
        want_offset = (start_mono + OFF) / 1e6     # log time of video time 0
        tracks, _ = hs.load_recording(rec)
        info = hs.summarize(tracks[0])
        check(abs(info["offset_s"] - want_offset) < 1e-6, f"offset {info['offset_s']:.6f} == {want_offset:.6f}")
        check(info["offset_spread_us"] == 0, "unsynced frames are ignored (no spread)")
        check(abs(info["synced_fraction"] - 67 / 70) < 1e-4, "synced fraction")
        check(info["max_gap_ms"] > 100, "drop burst visible as a gap")

        log = os.path.join(work, "robot.wpilog")
        write_wpilog(log, rows)
        info = hs.summarize(tracks[0], log)
        check(info["log_frames_matched"] == 60, f"frame_index values matched: {info['log_frames_matched']}")
        check(info["log_vs_csv_us"] == 0, f"log and CSV agree ({info['log_vs_csv_us']} µs)")
        check(info["log_entries"] == ["NT:/hyperion/front/recording/frame_index"], "only this camera's entry used")
        r = subprocess.run([sys.executable, TOOL, "info", rec, "--log", log], capture_output=True, text=True)
        check(r.returncode == 0 and f"log time {want_offset:.6f} s" in r.stdout, "CLI info output")

        # ---- constant-frame-rate export, every frame checked (sample-and-hold, no future frames)
        for fps in (50.0, 30.0, 120.0):
            out = os.path.join(work, f"cfr{int(fps)}.mkv")
            r = subprocess.run([sys.executable, TOOL, "export", rec, "--fps", str(fps), "-o", out],
                               capture_output=True, text=True)
            check(r.returncode == 0, f"export @ {fps}: {r.stderr.strip() or r.stdout.strip()}")
            first_log = (rows[0][1] - start_mono) / 1e6 + want_offset
            last_log = (rows[-1][1] - start_mono) / 1e6 + want_offset
            import math
            start = math.ceil(first_log * fps - 1e-6) / fps
            n_out = int(math.floor((last_log - start) * fps + 1e-4)) + 1
            levels = decode_levels(out)
            check(len(levels) == n_out, f"@{fps}: {len(levels)} output frames, expected {n_out}")
            log_t = [(rw[1] - start_mono) / 1e6 + want_offset for rw in rows]
            src = decode_levels(os.path.join(rec, "front.mkv"))   # level of each source frame after the codecs
            bad = []
            for j, lv in enumerate(levels):
                tj = start + j / fps
                k_exp = max(k for k in range(len(rows)) if log_t[k] <= tj + 1e-7)
                k_got = min(range(len(src)), key=lambda k: abs(src[k] - lv))
                if k_got != k_exp:
                    bad.append((j, k_got, k_exp))
            check(not bad, f"@{fps}: every output frame shows the newest camera frame at or before its log time "
                           f"({len(levels) - len(bad)}/{len(levels)}){' e.g. ' + str(bad[:3]) if bad else ''}")
        # explicit range
        out = os.path.join(work, "range.mp4")
        a = want_offset + 0.2
        r = subprocess.run([sys.executable, TOOL, "export", rec, "--fps", "50", "--start", f"{a:.6f}", "--end",
                            f"{a + 0.4:.6f}", "-o", out], capture_output=True, text=True)
        check(r.returncode == 0 and len(decode_levels(out)) == 21, f"--start/--end mp4 export: {r.stderr.strip()[:200]}")
        # zip input (as downloaded from the dashboard)
        z = os.path.join(work, "rec.zip")
        with zipfile.ZipFile(z, "w") as zf:
            for n in os.listdir(rec):
                if n != "frames" and n != "list.ffconcat":
                    zf.write(os.path.join(rec, n), "20261203-120000/" + n)
        r = subprocess.run([sys.executable, TOOL, "info", z, "--json"], capture_output=True, text=True)
        check(r.returncode == 0 and abs(json.loads(r.stdout)[0]["offset_s"] - want_offset) < 1e-6, "zip input")
        # unsynced recording: refuses to invent an offset
        csvp = os.path.join(rec, "front.frames.csv")
        txt = open(csvp).read().split("\n")
        with open(csvp, "w") as f:
            f.write("\n".join([txt[0]] + [",".join(x.split(",")[:3] + ["0"] + x.split(",")[4:]) for x in txt[1:] if x]) + "\n")
        r = subprocess.run([sys.executable, TOOL, "info", rec], capture_output=True, text=True)
        check(r.returncode == 1 and "no frame was TIME_SYNCED" in r.stdout, "unsynced recording -> exit 1 with a warning")
        r = subprocess.run([sys.executable, TOOL, "export", rec, "-o", os.path.join(work, "x.mkv")], capture_output=True,
                           text=True)
        check(r.returncode != 0 and "cannot place" in (r.stderr + r.stdout), "unsynced export refused")
        # ...but the robot log still places it (frame_index values carry robot time)
        r = subprocess.run([sys.executable, TOOL, "info", rec, "--log", log, "--json"], capture_output=True, text=True)
        check(r.returncode == 0 and abs(json.loads(r.stdout)[0]["offset_s"] - want_offset) < 1e-6,
              "unsynced CSV + robot log -> offset from the log")
        r = subprocess.run([sys.executable, TOOL, "info", os.path.join(work, "nope")], capture_output=True, text=True)
        check(r.returncode != 0, "missing input -> error")
    finally:
        shutil.rmtree(work, ignore_errors=True)
    print(f"\n{'FAILED: ' + str(len(FAILS)) if FAILS else 'all passed'}")
    return 1 if FAILS else 0


if __name__ == "__main__":
    sys.exit(main())
