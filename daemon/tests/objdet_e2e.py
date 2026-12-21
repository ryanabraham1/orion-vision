#!/usr/bin/env python3
"""oriond object detection, end to end, against the mock NPU runtime.

The real oriond binary, the real orion-npu worker and npu/tests/mock_rknnrt.c in place of
Rockchip's librknnrt.so (there is no NPU on a development machine). Two synthetic cameras (MJPEG
and YUYV), a pyntcore NT4 server as the robot. Checks the models API, the camera configuration,
status, the SSE `objects` event, the `orion.objects.v1` NT packets (decoded per docs/NT_SCHEMA.md,
positions re-solved with the Python reference of docs/OBJECT_DETECTION.md), live tuning, sharing
the NPU cores between cameras, recovery from a crashing runtime, and persistence.

    .deps/py/venv/bin/python daemon/tests/objdet_e2e.py --binary build/<dir>/daemon/oriond \
        --npu-worker build/<dir>/npu/orion-npu --mock-lib build/<dir>/npu/libmockrknnrt.so
"""
from __future__ import annotations

import argparse
import importlib.util
import io
import json
import math
import os
import shutil
import struct
import sys
import tempfile
import threading
import time
import zipfile

HERE = os.path.dirname(os.path.abspath(__file__))
sys.path.insert(0, HERE)
from hlib import Daemon, NtServer, Results, Sse, UdpTimeServer, check, mono_us, wait_for  # noqa: E402

_spec = importlib.util.spec_from_file_location("objref", os.path.join(HERE, "../../docs/testdata/gen_objects_golden.py"))
REF = importlib.util.module_from_spec(_spec)
_spec.loader.exec_module(REF)

R = Results()
METRICS = {}

HDR = struct.Struct("<BBHIqIIHHff7fII")
OBJ = struct.Struct("<HBBIf4f6f4fHH")
assert HDR.size == 72 and OBJ.size == 72

BEARING, POSITION, CLIPPED, GROUND, SIZE, FLOOR = 1, 2, 4, 8, 16, 32

# Two boxes in model-input pixels (640x640; a 1600x1200 frame is scaled by 0.4 and padded by 80 rows
# top and bottom), so in the camera image: ball (250, 300)-(550, 600), cone (1000, 550)-(1160, 710).
MODEL = b"""MOCKRKNN 1
layout yolov8
input 640 640 3
classes 2
delay_ms 8
box 0 100 200 220 320 0.9
box 1 400 300 464 364 0.7
"""
BALL_BOX = (250.0, 300.0, 550.0, 600.0)
CONE_BOX = (1000.0, 550.0, 1160.0, 710.0)
BALL_GEOM = {"widthM": 0.6, "heightM": 0.6, "centerHeightM": None}
R2C = {"x": 0.3, "y": 0.0, "z": 0.9, "rollDeg": 0, "pitchDeg": 20, "yawDeg": 0}


def decode_objects(b: bytes):
    check(len(b) >= 72 and (len(b) - 72) % 72 == 0, f"packet length {len(b)}")
    h = HDR.unpack_from(b, 0)
    hdr = {"version": h[0], "flags": h[1], "n": h[2], "seq": h[3], "captureUs": h[4], "latencyUs": h[5], "inferenceUs": h[6],
           "width": h[7], "height": h[8], "fps": h[9], "focal": h[10], "r2c": list(h[11:18]), "modelHash": h[18],
           "reserved": h[19]}
    check(hdr["version"] == 1 and hdr["reserved"] == 0, f"header {hdr}")
    check(len(b) == 72 + 72 * hdr["n"], f"{hdr['n']} objects in {len(b)} bytes")
    objs = []
    for i in range(hdr["n"]):
        o = OBJ.unpack_from(b, 72 + 72 * i)
        objs.append({"classId": o[0], "flags": o[1], "trackId": o[3], "confidence": o[4], "box": o[5:9],
                     "ncx": o[9], "ncy": o[10], "nx1": o[11], "ny1": o[12], "nx2": o[13], "ny2": o[14],
                     "r": o[15:18], "rangeStd": o[18], "age": o[19]})
        check(o[2] == 0 and o[20] == 0, "reserved object fields are 0")
    return hdr, objs


def drain(sub):
    return [(v.time, v.value) for v in sub.readQueue()]


def collect(sub, seconds):
    drain(sub)
    time.sleep(seconds)
    return drain(sub)


def od_status(d, cam):
    return d.cam_status(cam)["objectDetection"]


def wait_running(d, cam, timeout=30, **want):
    def ok():
        s = od_status(d, cam)
        return s["state"] == "running" and s["fps"] > 1 and all(s[k] == v for k, v in want.items()) and s
    return wait_for(ok, timeout, 0.1, what=f"{cam} object detection running {want or ''}")


def set_od(d, cam, **kv):
    r = d.put(f"/cameras/{cam}/config", {"objectDetection": kv})
    check(r.status_code == 200, r.text)
    return r.json()["config"]["objectDetection"] if "config" in r.json() else r.json()["objectDetection"]


def rknn_container(outputs, platform="rk3588"):
    """A file with the .rknn container structure (header, blob, described tensors) and no real model."""
    norm = [{"tensor_id": 0, "size": [1, 3, 640, 640]}]
    graph = [{"left": "input", "left_tensor_id": 0, "right": "norm_tensor", "right_tensor_id": 0}]
    for i, s in enumerate(outputs):
        norm.append({"tensor_id": i + 1, "size": s})
        graph.append({"left": "output", "left_tensor_id": i, "right": "norm_tensor", "right_tensor_id": i + 1})
    js = json.dumps({"target_platform": [platform], "version": "2.3.2", "norm_tensor": norm, "graph": graph}).encode()
    blob = b"\x5a" * 512
    return b"RKNN" + b"\0" * 4 + struct.pack("<QQ", 6, len(blob)) + b"\0" * 40 + blob + struct.pack("<Q", len(js)) + js


V8_OUTS = [[1, 64, s, s] if k == 0 else [1, 2 if k == 1 else 1, s, s] for s in (80, 40, 20) for k in range(3)]


# ---------------------------------------------------------------------------------------------
def npu_status(d):
    n = d.status()["npu"]
    check(n["available"] is True and n["reason"] is None, n)
    check(n["mock"] is True, "the test runtime is reported as a mock")
    check(n["worker"].endswith("orion-npu") and "mockrknnrt" in n["library"], n)
    check(n["cores"] == 3, n)
    for c in ("cam0", "cam1"):
        s = od_status(d, c)
        check(s["state"] == "off" and s["workers"] == 0 and s["error"] is None, s)
        cfg = d.get(f"/cameras/{c}").json()["config"]["objectDetection"]
        check(cfg == {"enabled": False, "model": "", "confidence": 0.5, "nms": 0.45, "maxDetections": 20, "maxFps": 0,
                      "parallelism": 0, "color": "auto", "classes": [], "solve": "auto"}, cfg)
    return f"worker {n['worker']}"


def models_api(d):
    check(d.get("/models").json() == [], "no models at first")
    post = lambda q, data: d.req("POST", "/models?" + q, data=data, headers={"Content-Type": "application/octet-stream"})  # noqa: E731
    r = post("filename=pieces-640-640-yolov8n.rknn&labels=ball,cone", MODEL)
    check(r.status_code == 201, r.text)
    m = r.json()
    check(m["id"] == "pieces" and m["name"] == "pieces" and m["family"] == "rknn" and m["version"] == "yolov8", m)
    check((m["width"], m["height"]) == (640, 640) and m["labels"] == ["ball", "cone"] and m["usedBy"] == [], m)
    check(m["sizeBytes"] == len(MODEL) and len(m["classes"]) == 2, m)
    check(all(c == {"widthM": None, "heightM": None, "centerHeightM": None} for c in m["classes"]), m["classes"])
    r = post("filename=pieces-640-640-yolov8n.rknn", MODEL)
    check(r.status_code == 409 and r.json()["error"]["code"] == "conflict", r.text)
    # PhotonVision's export name: version, size and labels come from the name, the digits are dropped.
    r = post("filename=Fuel-RKNN-YOLOV11-640x640-fuel_note4821903377194562048.rknn", rknn_container(V8_OUTS))
    check(r.status_code == 201, r.text)
    pv = r.json()
    check(pv["id"] == "Fuel" and pv["version"] == "yolo11" and pv["labels"] == ["fuel", "note"], pv)
    # No convention in the name: the version is read from the model's output tensors.
    r = post("filename=best.rknn", rknn_container([[1, 21, 80, 80], [1, 21, 40, 40], [1, 21, 20, 20]]))
    check(r.status_code == 201 and r.json()["version"] == "yolov5" and r.json()["labels"] == [], r.text)
    # Refusals.
    for q, body, why in (("filename=x.rknn", b"this is not a model" * 20, "not an RKNN"),
                         ("filename=x.onnx", MODEL, ".rknn"),
                         ("filename=x.rknn&version=yolov7", MODEL, "version"),
                         ("filename=x.rknn", rknn_container(V8_OUTS, "rk3566"), "rk3566"),
                         ("filename=x.rknn", rknn_container([[1, 84, 8400]]), "output"),
                         ("filename=x.rknn&width=abc", MODEL, "width"),
                         ("name=x", MODEL, "filename")):
        r = post(q, body)
        check(r.status_code == 400 and r.json()["error"]["code"] == "invalid" and why in r.json()["error"]["message"],
              f"{q}: {r.status_code} {r.text}")
    check(sorted(x["id"] for x in d.get("/models").json()) == ["Fuel", "best", "pieces"], "rejected uploads leave nothing")
    # Edit: sizes for the 3D solve.
    r = d.put("/models/pieces", {"name": "Game pieces", "classes": [BALL_GEOM, {}]})
    check(r.status_code == 200, r.text)
    m = r.json()
    check(m["name"] == "Game pieces" and m["classes"][0] == BALL_GEOM and m["classes"][1]["widthM"] is None, m)
    check(d.put("/models/pieces", {"classes": [BALL_GEOM]}).status_code == 400, "one class entry per label")
    check(d.put("/models/pieces", {"classes": [{"widthM": -1}, {}]}).status_code == 400, "negative size")
    check(d.put("/models/pieces", {"bogus": 1}).status_code == 400, "unknown key")
    check(d.put("/models/nope", {"name": "x"}).status_code == 404, "unknown model")
    r = d.get("/models/pieces/file")
    check(r.status_code == 200 and r.content == MODEL and r.headers["Content-Type"] == "application/octet-stream", "file")
    check(d.get("/models/nope/file").status_code == 404, "unknown file")
    check(d.delete("/models/best").status_code == 204 and d.delete("/models/best").status_code == 404, "delete")
    # Camera configuration validation.
    for bad in ({"model": "nope"}, {"confidence": 2}, {"nms": -0.1}, {"maxDetections": 0}, {"maxDetections": 65},
                {"parallelism": 4}, {"color": "infrared"}, {"solve": "magic"}, {"classes": [-1]}, {"classes": "all"},
                {"enabled": "yes"}):
        r = d.put("/cameras/cam0/config", {"objectDetection": bad})
        check(r.status_code == 400 and "objectDetection" in r.json()["error"]["message"], f"{bad}: {r.status_code} {r.text}")
    return "upload (3 name conventions), edit, download, delete, 4xx"


def enable_and_status(d):
    set_od(d, "cam0", enabled=True, model="pieces")
    s = wait_running(d, "cam0")
    check(s["model"] == "pieces" and s["layout"] == "yolov8" and s["quantized"] is True and s["numClasses"] == 2, s)
    check((s["inputWidth"], s["inputHeight"]) == (640, 640) and s["input"] == "color", s)
    check(s["workers"] == 3 and s["cores"] == [0, 1, 2], f"one camera gets all three NPU cores: {s}")
    check(s["warnings"] == [] and s["error"] is None, s)
    time.sleep(2.5)
    s = od_status(d, "cam0")
    check(s["objects"] == 2, s)
    check(s["inferenceMs"] >= 7 and s["preprocessMs"] > 0 and s["latencyMs"] > s["inferenceMs"], s)
    check(s["counters"]["results"] > 50 and s["counters"]["errors"] == 0 and s["counters"]["restarts"] == 0, s)
    # 8 ms per inference on each of three instances; the camera delivers 60 fps.
    check(s["fps"] > 45, f"object detection at {s['fps']:.1f} fps")
    cam = d.cam_status("cam0")
    check(cam["fps"] > 55, f"the tag pipeline still runs at the camera rate ({cam['fps']:.1f} fps)")
    n = d.status()["npu"]
    check(n["runtime"] and "mock" in n["runtime"] and n["driver"], f"runtime versions known after a load: {n}")
    check(d.get("/models").json()[[m["id"] for m in d.get("/models").json()].index("pieces")]["usedBy"] == ["cam0"], "usedBy")
    r = d.delete("/models/pieces")
    check(r.status_code == 409 and r.json()["error"]["code"] == "in_use", r.text)
    METRICS["objdet_fps_3_instances"] = round(s["fps"], 1)
    METRICS["objdet_preprocess_ms_mjpeg_1600x1200"] = round(s["preprocessMs"], 2)
    METRICS["objdet_postprocess_ms"] = round(s["postprocessMs"], 3)
    METRICS["objdet_latency_ms"] = round(s["latencyMs"], 1)
    return (f"{s['fps']:.0f} results/s on 3 instances, pre {s['preprocessMs']:.2f} ms, post {s['postprocessMs']:.3f} ms, "
            f"tags {cam['fps']:.0f} fps")


def nt_packets(d, nt, sub, truth):
    import cv2  # noqa: PLC0415
    import numpy as np  # noqa: PLC0415
    vals = collect(sub, 3.0)
    check(len(vals) > 100, f"only {len(vals)} packets in 3 s")
    K = np.array(truth["cameraMatrix"], dtype=np.float64).reshape(3, 3)
    dist = np.array(truth["distCoeffs"], dtype=np.float64)

    def undist(x, y):   # continuous box coordinates -> the calibration's pixel-centre convention
        p = cv2.undistortPoints(np.array([[[x - 0.5, y - 0.5]]], dtype=np.float64), K, dist)
        return float(p[0, 0, 0]), float(p[0, 0, 1])

    off = nt.offset_from_mono()
    seqs, tracks, lat = [], {0: set(), 1: set()}, []
    worst_pos = worst_n = 0.0
    for ts, b in vals:
        h, objs = decode_objects(b)
        check(h["flags"] == 3, f"TIME_SYNCED | CALIBRATED, got {h['flags']}")
        check(h["captureUs"] == ts, "NT timestamp = capture time")
        check((h["width"], h["height"]) == (1600, 1200), h)
        check(abs(h["focal"] - (K[0, 0] + K[1, 1]) / 2) < 0.01, f"focal {h['focal']}")
        check(h["modelHash"] == REF.fnv1a32("pieces"), "model hash")
        check(7000 <= h["inferenceUs"] < 60000, f"inference {h['inferenceUs']} us")
        age = mono_us() + off - h["captureUs"]
        check(0 < h["latencyUs"] < 500_000 and -1000 < age < 10_000_000, f"latency {h['latencyUs']}, age {age}")
        lat.append(h["latencyUs"])
        check(abs(h["r2c"][0] - 0.3) < 1e-6 and abs(h["r2c"][2] - 0.9) < 1e-6, h["r2c"])
        Rm = REF.rot_from_quat(h["r2c"][3:7])
        want = REF.rot_rpy(0, 20 * REF.DEG, 0)
        check(all(abs(Rm[i][j] - want[i][j]) < 1e-6 for i in range(3) for j in range(3)), "r2c rotation")
        seqs.append(h["seq"])
        check(h["n"] == 2, f"{h['n']} objects")
        check(objs[0]["confidence"] >= objs[1]["confidence"], "sorted by confidence")
        for o, box, cls, conf in ((objs[0], BALL_BOX, 0, 0.9), (objs[1], CONE_BOX, 1, 0.7)):
            check(o["classId"] == cls and abs(o["confidence"] - conf) < 0.02, o)
            # The mock's box tensor is quantized to 0.1 stride units (up to 3.2 model pixels = 8 image pixels).
            check(all(abs(a - e) <= 9 for a, e in zip(o["box"], box)), f"box {o['box']} vs {box}")
            check(o["trackId"] != 0, "track id")
            tracks[cls].add(o["trackId"])
            x1, y1, x2, y2 = o["box"]
            cx, cy = (x1 + x2) / 2, (y1 + y2) / 2
            exp = {"ncx": undist(cx, cy)[0], "ncy": undist(cx, cy)[1], "nx1": undist(x1, cy)[0], "nx2": undist(x2, cy)[0],
                   "ny1": undist(cx, y1)[1], "ny2": undist(cx, y2)[1]}
            for k, v in exp.items():
                worst_n = max(worst_n, abs(o[k] - v))
            # Re-solve with the reference implementation from what the packet itself carries.
            geom = BALL_GEOM if cls == 0 else {"widthM": None, "heightM": None, "centerHeightM": None}
            q = dict(o, x1=x1, y1=y1, x2=x2, y2=y2)
            ref = REF.solve(q, geom, "auto", h["focal"], h["r2c"][:3], h["r2c"][3:7], h["width"], h["height"])
            check(o["flags"] == ref["flags"], f"flags {o['flags']} vs reference {ref['flags']}")
            check(o["flags"] == (BEARING | POSITION | GROUND | (SIZE if cls == 0 else FLOOR)), f"class {cls} flags {o['flags']}")
            worst_pos = max(worst_pos, max(abs(a - e) for a, e in zip(o["r"], ref["r"])), abs(o["rangeStd"] - ref["rangeStd"]))
        check(abs(objs[1]["r"][2]) < 1e-4, "floor contact: the cone's position is on the floor")
        check(abs(objs[0]["r"][2] - 0.3) < 0.25, "the ball's centre is near its half height")
    check(worst_n < 2e-4, f"normalized coordinates differ from cv2.undistortPoints by {worst_n:.2e}")
    check(worst_pos < 2e-4, f"positions differ from the reference solve by {worst_pos:.2e} m")
    check(all(b > a for a, b in zip(seqs, seqs[1:])), "frame_seq strictly increasing (published in capture order)")
    check(len(tracks[0]) == 1 and len(tracks[1]) == 1 and tracks[0] != tracks[1], f"one stable track per object: {tracks}")
    ages = [decode_objects(b)[1][0]["age"] for _, b in vals]
    check(all(b == a + 1 or b == a == 65535 for a, b in zip(ages, ages[1:])), "age_frames counts results")
    lat.sort()
    METRICS["objdet_nt_latency_p50_ms"] = round(lat[len(lat) // 2] / 1000, 1)
    return (f"{len(vals)} packets, n* within {worst_n:.1e} of OpenCV, positions within {worst_pos:.1e} m of the reference, "
            f"latency p50 {lat[len(lat) // 2] / 1000:.1f} ms")


def nt_classes(nt):
    sub = nt.inst.getStringArrayTopic("/orion/front/object_classes").subscribe([])
    try:
        wait_for(lambda: sub.get() == ["ball", "cone"], 5, what="object_classes")
    finally:
        sub.close()
    return "['ball', 'cone']"


def sse_objects(d, sse):
    evs = [e for e in sse.of("objects") if e["camera"] == "cam0"]
    check(len(evs) > 5, f"{len(evs)} objects events")
    e = evs[-1]
    for k in ("camera", "seq", "captureUs", "captureServerUs", "timeSynced", "width", "height", "inferenceMs", "latencyMs",
              "calibrated", "objects"):
        check(k in e, f"ObjectsResult.{k}")
    check(e["calibrated"] and e["timeSynced"] and (e["width"], e["height"]) == (1600, 1200), e)
    check(len(e["objects"]) == 2, e)
    ball, cone = e["objects"]
    for o in (ball, cone):
        for k in ("classId", "label", "confidence", "trackId", "ageFrames", "box", "clipped", "yawDeg", "elevationDeg", "robot",
                  "distanceM", "rangeStdM", "method", "field"):
            check(k in o, f"object.{k}")
        check(o["clipped"] is False and len(o["box"]) == 4 and len(o["robot"]) == 3 and o["distanceM"] > 0, o)
    check(ball["label"] == "ball" and ball["method"] == "fused", ball)
    check(cone["label"] == "cone" and cone["method"] == "floor", cone)
    check(ball["yawDeg"] > 0 and cone["yawDeg"] < 0, "ball left of the optical axis, cone right of it")
    with sse.lock:
        ts = [t for t, n, ev in sse.events if n == "objects" and ev["camera"] == "cam0"]
    rate = (len(ts) - 1) / (ts[-1] - ts[0])
    check(rate < 11.5, f"objects events at {rate:.1f} Hz (sseFrameHz 10)")
    return f"{len(evs)} events at {rate:.1f} Hz"


def live_tuning(d, sub):
    def packets(seconds=1.0):
        time.sleep(0.4)   # let results computed with the old settings drain
        return [decode_objects(b) for _, b in collect(sub, seconds)]
    before = od_status(d, "cam0")["counters"]["restarts"]
    set_od(d, "cam0", confidence=0.8)
    p = packets()
    check(p and all(h["n"] == 1 and o[0]["classId"] == 0 for h, o in p), "confidence 0.8 keeps only the ball")
    set_od(d, "cam0", confidence=0.5, classes=[1])
    p = packets()
    check(p and all(h["n"] == 1 and o[0]["classId"] == 1 for h, o in p), "classes [1] keeps only the cone")
    set_od(d, "cam0", classes=[], maxDetections=1)
    p = packets()
    check(p and all(h["n"] == 1 and o[0]["classId"] == 0 for h, o in p), "maxDetections 1 keeps the best")
    set_od(d, "cam0", maxDetections=20, solve="off")
    p = packets()
    check(p and all(o[0]["flags"] == BEARING and math.isnan(o[0]["r"][0]) and not math.isnan(o[0]["ncx"]) for h, o in p),
          "solve off: bearing only, position NaN")
    set_od(d, "cam0", solve="size")
    p = packets()
    check(p and all(o[0]["flags"] == BEARING | POSITION | SIZE and o[1]["flags"] == BEARING for h, o in p),
          "solve size: the ball by size, the cone (no geometry) has no position")
    set_od(d, "cam0", solve="auto", maxFps=10)
    p = packets(3.0)
    rate = len(p) / 3.0
    check(8 <= rate <= 10.5, f"maxFps 10 gives {rate:.1f} results/s")
    set_od(d, "cam0", maxFps=0)
    # The model's class sizes are applied live too.
    r = d.put("/models/pieces", {"classes": [BALL_GEOM, {"widthM": 0.2, "heightM": 0.3, "centerHeightM": None}]})
    check(r.status_code == 200, r.text)
    p = packets()
    check(p and all(o[1]["flags"] & SIZE for h, o in p[len(p) // 2:]), "new class geometry is used without a restart")
    d.put("/models/pieces", {"classes": [BALL_GEOM, {}]})
    check(od_status(d, "cam0")["counters"]["restarts"] == before and od_status(d, "cam0")["workers"] == 3,
          "none of this restarted a worker")
    # Gray input on request.
    set_od(d, "cam0", color="gray")
    wait_running(d, "cam0", input="gray")
    p = packets(2.5)
    check(p and all(h["n"] == 2 for h, o in p), "results with gray input")
    set_od(d, "cam0", color="auto")
    wait_running(d, "cam0", input="color")
    return f"confidence, classes, maxDetections, solve, maxFps ({rate:.1f}/s), class sizes, gray input"


def two_cameras(d, nt):
    sub1 = nt.raw_sub("/orion/back/objects", "orion.objects.v1")
    set_od(d, "cam1", enabled=True, model="pieces")
    s1 = wait_running(d, "cam1")
    s0 = wait_running(d, "cam0")
    cores = sorted(s0["cores"] + s1["cores"])
    check(cores == [0, 1, 2], f"the three NPU cores are shared without overlap: cam0 {s0['cores']}, cam1 {s1['cores']}")
    check(len(s0["cores"]) >= 1 and len(s1["cores"]) >= 1, "each camera has at least one core")
    check(s1["input"] == "color", "YUYV camera feeds colour")
    time.sleep(2.0)
    vals = [decode_objects(b) for _, b in collect(sub1, 1.5)]
    check(len(vals) > 20 and all(h["n"] == 2 for h, o in vals), f"cam1: {len(vals)} packets")
    for h, o in vals[-5:]:
        check(all(abs(a - e) <= 9 for a, e in zip(o[0]["box"], BALL_BOX)), f"cam1 ball box {o[0]['box']}")
        check(h["flags"] == 3 and o[0]["flags"] & POSITION, "cam1 calibrated and located")
    s0, s1 = od_status(d, "cam0"), od_status(d, "cam1")
    for c in ("cam0", "cam1"):
        check(d.cam_status(c)["fps"] > 55, f"{c} tag pipeline at {d.cam_status(c)['fps']:.1f} fps with object detection on both")
    METRICS["objdet_preprocess_ms_yuyv_1600x1200"] = round(s1["preprocessMs"], 2)
    # parallelism 1 on cam0 leaves it one instance.
    set_od(d, "cam0", parallelism=1)
    wait_running(d, "cam0", workers=1)
    set_od(d, "cam0", parallelism=0)
    # Turning cam1 off gives cam0 all three cores back.
    set_od(d, "cam1", enabled=False)
    wait_for(lambda: od_status(d, "cam1")["state"] == "off", 10, what="cam1 off")
    s = wait_running(d, "cam0", workers=3)
    check(s["cores"] == [0, 1, 2], s)
    return f"cores {s0['cores']} + {s1['cores']}, cam1 YUYV preprocess {s1['preprocessMs']:.2f} ms"


def field_positions(d, nt, sse):
    """With the robot's pose on NT, oriond also gives field positions (dashboard, AdvantageScope)."""
    # keepDuplicates like orionlib's OrionRobotState: a robot standing still repeats the same value.
    pose_pub = nt.inst.getDoubleArrayTopic("/orion/robot/pose").publish(
        nt.ntcore.PubSubOptions(sendAll=True, keepDuplicates=True))
    poses_sub = nt.raw_sub("/orion/front/object_poses", "struct:Pose3d[]")
    off = nt.offset_from_mono()
    stop = threading.Event()

    def run():
        while not stop.is_set():
            pose_pub.set([2.0, 3.0, math.pi / 2, 0.0, 0.0, 0.0], int(mono_us() + off))
            nt.inst.flush()
            time.sleep(0.01)
    th = threading.Thread(target=run, daemon=True)
    th.start()
    try:
        def have_field():
            evs = [e for e in sse.of("objects") if e["camera"] == "cam0"]
            return evs and len(evs[-1]["objects"]) == 2 and evs[-1]["objects"][0]["field"] and evs[-1]
        e = wait_for(have_field, 10, 0.1, what="field positions in the objects event")
        for o in e["objects"]:
            rx, ry, rz = o["robot"]
            want = (2.0 - ry, 3.0 + rx, rz)   # robot at (2, 3) facing +y
            check(all(abs(a - b) < 1e-3 for a, b in zip(o["field"], want)), f"field {o['field']} vs {want}")
        vals = wait_for(lambda: drain(poses_sub), 5, 0.1, what="object_poses")
        b = vals[-1][1]
        check(len(b) == 2 * 56, f"object_poses: {len(b)} bytes for 2 objects")
        p0 = struct.unpack_from("<7d", b, 0)
        check(abs(p0[3] - 1) < 1e-9 and p0[4:7] == (0, 0, 0), "identity rotation")
        check(abs(p0[0] - e["objects"][0]["field"][0]) < 0.05 and abs(p0[1] - e["objects"][0]["field"][1]) < 0.05, p0)
    finally:
        stop.set()
        th.join()
        _KEEP.append(pose_pub)
    return "field = robot pose at capture ∘ robot-relative position; object_poses Pose3d[]"


_KEEP = []


def crash_recovery(d, sub):
    r = d.req("POST", "/models?filename=crashy.rknn&version=yolov8&labels=thing",
              data=MODEL.replace(b"delay_ms 8", b"delay_ms 5\ncrash_at 40"))
    check(r.status_code == 201, r.text)
    set_od(d, "cam0", model="crashy")
    wait_for(lambda: od_status(d, "cam0")["model"] == "crashy" and od_status(d, "cam0")["counters"]["restarts"] >= 4, 40, 0.2,
             what="worker processes restarted after crashing")
    s = od_status(d, "cam0")
    drain(sub)
    time.sleep(1.5)
    vals = [decode_objects(b) for _, b in drain(sub)]
    check(len(vals) > 10 and all(h["n"] == 2 for h, o in vals), f"results keep coming between crashes ({len(vals)} in 1.5 s)")
    check(all(h["modelHash"] == REF.fnv1a32("crashy") for h, o in vals), "model hash follows the model")
    check(d.alive() and d.cam_status("cam0")["fps"] > 50, "oriond and the tag pipeline are unaffected")
    check("restarting it" in d.log_text(), "the restart is logged")
    # A file that is a valid container but that the runtime cannot load: a clear error, no crash loop.
    set_od(d, "cam0", model="Fuel")
    wait_for(lambda: od_status(d, "cam0")["state"] == "error", 20, 0.2, what="state error for an unloadable model")
    e = od_status(d, "cam0")
    check("could not be loaded" in e["error"] and e["workers"] == 0, e)
    set_od(d, "cam0", model="pieces")
    wait_running(d, "cam0", model="pieces", workers=3)
    check(d.delete("/models/crashy").status_code == 204, "an unused model can be deleted")
    return f"{s['counters']['restarts']} restarts, results continued; unloadable model -> state error"


def model_replaced_live(d, sub):
    """Uploading a new file over the model in use reloads the workers with it."""
    moved = MODEL.replace(b"box 1 400 300 464 364 0.7\n", b"")
    r = d.req("POST", "/models?filename=pieces.rknn&version=yolov8&labels=ball,cone&replace=1", data=moved)
    check(r.status_code == 201 and r.json()["classes"][0] == BALL_GEOM, f"replace keeps the class sizes: {r.text}")

    def one_object():
        v = drain(sub)
        return v and decode_objects(v[-1][1])[0]["n"] == 1
    wait_for(one_object, 20, 0.2, what="results from the replaced model")
    r = d.req("POST", "/models?filename=pieces.rknn&version=yolov8&labels=ball,cone&replace=1", data=MODEL)
    check(r.status_code == 201, r.text)
    wait_for(lambda: (v := drain(sub)) and decode_objects(v[-1][1])[0]["n"] == 2, 20, 0.2, what="original model back")
    # Fewer labels than the model has classes: a warning, not an error.
    r = d.put("/models/pieces", {"labels": ["ball"]})
    check(r.status_code == 200, r.text)
    wait_for(lambda: od_status(d, "cam0")["warnings"], 10, 0.2, what="label count warning")
    w = od_status(d, "cam0")["warnings"]
    check(any("2 classes" in x and "1 label" in x for x in w), w)
    r = d.put("/models/pieces", {"labels": ["ball", "cone"], "classes": [BALL_GEOM, {}]})
    check(r.status_code == 200, r.text)
    wait_for(lambda: not od_status(d, "cam0")["warnings"], 10, 0.2, what="warning cleared")
    return "replace reloads, sizes kept by label, label-count warning"


def export_import(d):
    r = d.get("/system/export")
    check(r.status_code == 200, r.status_code)
    zf = zipfile.ZipFile(io.BytesIO(r.content))
    names = zf.namelist()
    check("models/pieces.rknn" in names and "models/pieces.json" in names, names)
    check(zf.read("models/pieces.rknn") == MODEL, "exported model bytes")
    cfg = json.loads(zf.read("config.json"))
    check(cfg["cameras"]["cam0"]["objectDetection"]["model"] == "pieces", "exported camera config")
    exported = r.content
    set_od(d, "cam0", enabled=False)
    check(d.delete("/models/pieces").status_code == 409, "a model a camera has selected is in use, enabled or not")
    set_od(d, "cam0", model="")
    set_od(d, "cam1", model="")
    check(d.delete("/models/pieces").status_code == 204, "delete once no camera selects it")
    check(d.delete("/models/Fuel").status_code == 204, "delete Fuel")
    check(d.get("/models").json() == [], "no models left")
    r = d.post("/system/import", data=exported, headers={"Content-Type": "application/zip"})
    check(r.status_code == 200, r.text)
    ids = sorted(m["id"] for m in d.get("/models").json())
    check(ids == ["Fuel", "pieces"], f"import restored the models: {ids}")
    m = [m for m in d.get("/models").json() if m["id"] == "pieces"][0]
    check(m["classes"][0] == BALL_GEOM and m["labels"] == ["ball", "cone"] and m["usedBy"] == ["cam0", "cam1"], m)
    d.wait_streaming("cam0", 30)
    wait_running(d, "cam0", model="pieces")
    return f"{len([n for n in names if n.startswith('models/')])} model files round-tripped"


def persistence(d, nt, sub):
    rc = d.stop()
    check(rc == 0, f"SIGTERM exit code {rc} with object detection running")
    check(not _orphans(), f"worker processes left behind: {_orphans()}")
    d.start()
    cfg = d.get("/cameras/cam0").json()["config"]["objectDetection"]
    check(cfg["enabled"] is True and cfg["model"] == "pieces", cfg)
    d.wait_streaming("cam0", 60)
    wait_running(d, "cam0", model="pieces", timeout=40)
    wait_for(lambda: drain(sub), 20, 0.2, what="NT objects after the restart")
    return "exit 0, no orphan workers, detection resumes from the saved configuration"


def _orphans():
    out = []
    for pid in os.listdir("/proc"):
        if not pid.isdigit():
            continue
        try:
            with open(f"/proc/{pid}/cmdline", "rb") as f:
                cmd = f.read().split(b"\0")
        except OSError:
            continue
        if cmd and cmd[0].decode(errors="replace") == _WORKER:
            out.append(int(pid))
    return out


_WORKER = ""


def killed_daemon_leaves_no_workers(d):
    check(len(_orphans()) == 3, f"three worker processes while running: {_orphans()}")
    d.kill9()
    wait_for(lambda: not _orphans(), 5, 0.1, what="workers gone after oriond was killed with SIGKILL")
    d.start()
    return "SIGKILL of oriond takes its three workers with it"


def no_runtime(binary, work, worker):
    """Without the runtime library the feature says why and everything else works."""
    d = Daemon(binary, os.path.join(work, "data-nort"), env={"ORION_NPU_WORKER": worker, "ORION_RKNN_LIB": ""})
    os.makedirs(d.data_dir)
    env = d.env
    env.pop("ORION_RKNN_LIB", None)
    try:
        d.start()
        n = d.status()["npu"]
        if n["available"]:
            return "skipped: this machine has a real RKNN runtime"
        check("librknnrt.so" in n["reason"] and n["library"] is None and n["mock"] is False, n)
        r = d.req("POST", "/models?filename=m.rknn&version=yolov8", data=MODEL)
        check(r.status_code == 400, "test models are refused without the test runtime")
        r = d.req("POST", "/models?filename=real-640-640-yolov8n.rknn", data=rknn_container(V8_OUTS))
        check(r.status_code == 201, r.text)
        d.add_synthetic("cam0", "front", w=640, h=480, fps=30, objectDetection={"enabled": True, "model": "real"})
        d.wait_streaming("cam0", 40)
        s = od_status(d, "cam0")
        check(s["state"] == "unavailable" and "librknnrt.so" in s["error"] and s["workers"] == 0, s)
        wait_for(lambda: d.cam_status("cam0")["fps"] > 25, 10, 0.2, what="the camera running normally")
        return n["reason"]
    finally:
        if d.alive():
            d.stop()


# ---------------------------------------------------------------------------------------------
def main():
    global _WORKER
    ap = argparse.ArgumentParser()
    ap.add_argument("--binary", required=True)
    ap.add_argument("--npu-worker", required=True)
    ap.add_argument("--mock-lib", required=True)
    ap.add_argument("--keep", action="store_true")
    args = ap.parse_args()
    binary = os.path.abspath(args.binary)
    worker, lib = os.path.abspath(args.npu_worker), os.path.abspath(args.mock_lib)
    _WORKER = worker
    work = tempfile.mkdtemp(prefix="orion-objdet-e2e-")
    data = os.path.join(work, "data")
    os.makedirs(data)

    nt = NtServer()
    udp = UdpTimeServer(nt.server_now)
    d = Daemon(binary, data, env={"ORION_TIMESYNC_PORT": str(udp.port), "ORION_NPU_WORKER": worker, "ORION_RKNN_LIB": lib})
    sse = None
    try:
        d.start()
        sse = Sse(d.base + "/events")
        r = d.put("/settings", {"ntServer": f"127.0.0.1:{nt.port}", "teamNumber": 9999})
        check(r.status_code == 200, r.text)
        d.add_synthetic("cam0", "front", fmt="MJPG", r2c=R2C)
        d.add_synthetic("cam1", "back", fmt="YUYV", query="?seed=2", r2c=dict(R2C, yawDeg=180))
        truth = {c: d.calibrate_from_truth(c) for c in ("cam0", "cam1")}
        for c in ("cam0", "cam1"):
            d.wait_streaming(c, 60)
        wait_for(lambda: d.status()["nt"]["connected"] and d.status()["nt"]["timeSynced"], 20, what="NT connected + time sync")
        sub = nt.raw_sub("/orion/front/objects", "orion.objects.v1")

        R.run("Status.npu and defaults (object detection off)", npu_status, d)
        R.run("Models API: upload (PhotonVision names), edit, download, delete, validation", models_api, d)
        R.run("Enable on an MJPEG camera: status, three instances, tag pipeline unaffected", enable_and_status, d)
        R.run("NT orion.objects.v1: decode, boxes, tracks, n* vs OpenCV, positions vs the reference solve", nt_packets, d, nt,
              sub, truth["cam0"])
        R.run("NT object_classes", nt_classes, nt)
        R.run("SSE objects event", sse_objects, d, sse)
        R.run("Live tuning without restarting workers", live_tuning, d, sub)
        R.run("Two cameras share the NPU cores (MJPEG + YUYV)", two_cameras, d, nt)
        R.run("Field positions from /orion/robot/pose; object_poses", field_positions, d, nt, sse)
        R.run("Crashing runtime: workers restart, results continue; unloadable model -> error", crash_recovery, d, sub)
        R.run("Replacing / relabelling the model in use", model_replaced_live, d, sub)
        R.run("Export / import carries the models", export_import, d)
        sse.close()
        R.run("SIGKILL of oriond leaves no worker processes", killed_daemon_leaves_no_workers, d)
        R.run("Persistence across a restart; clean exit", persistence, d, nt, sub)
        R.run("No runtime library: state unavailable with the reason", no_runtime, binary, work, worker)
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


if __name__ == "__main__":
    sys.exit(main())
