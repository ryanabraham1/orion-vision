#!/usr/bin/env python3
"""Reference implementation of the object 3D solve and the `orion.objects.v1` packet.

Written from docs/OBJECT_DETECTION.md ("3D position") and docs/NT_SCHEMA.md only, independently of
the C++ and Java code. It writes objects_v1_golden.json next to itself; oriond's unit tests,
robotlib's tests and the Java tests all decode the packets in that file and must reproduce the
expected values. Re-run it only when the specification changes:

    python3 docs/testdata/gen_objects_golden.py
"""
import json
import math
import os
import struct

DEG = math.pi / 180.0
MIN_DEPRESSION = 2.0 * DEG
MAX_RANGE = 20.0
CENTER_NOISE_PX = 1.5
CENTER_NOISE_FRAC = 0.03
MOUNT_SIGMA = 0.5 * DEG
SIZE_NOISE_PX = 2.0
SIZE_NOISE_FRAC = 0.06
CLIP_MARGIN_PX = 1.0

F_BEARING, F_POSITION, F_CLIPPED, F_GROUND, F_SIZE, F_FLOOR = 1, 2, 4, 8, 16, 32


def f32(x):
    return struct.unpack("<f", struct.pack("<f", x))[0]


def rot_rpy(roll, pitch, yaw):
    cr, sr, cp, sp, cy, sy = math.cos(roll), math.sin(roll), math.cos(pitch), math.sin(pitch), math.cos(yaw), math.sin(yaw)
    # R = Rz(yaw) * Ry(pitch) * Rx(roll)   (WPILib Rotation3d)
    return [
        [cy * cp, cy * sp * sr - sy * cr, cy * sp * cr + sy * sr],
        [sy * cp, sy * sp * sr + cy * cr, sy * sp * cr - cy * sr],
        [-sp, cp * sr, cp * cr],
    ]


def quat_from_rot(R):
    tr = R[0][0] + R[1][1] + R[2][2]
    if tr > 0:
        s = math.sqrt(tr + 1.0) * 2
        return [0.25 * s, (R[2][1] - R[1][2]) / s, (R[0][2] - R[2][0]) / s, (R[1][0] - R[0][1]) / s]
    if R[0][0] > R[1][1] and R[0][0] > R[2][2]:
        s = math.sqrt(1.0 + R[0][0] - R[1][1] - R[2][2]) * 2
        return [(R[2][1] - R[1][2]) / s, 0.25 * s, (R[0][1] + R[1][0]) / s, (R[0][2] + R[2][0]) / s]
    if R[1][1] > R[2][2]:
        s = math.sqrt(1.0 + R[1][1] - R[0][0] - R[2][2]) * 2
        return [(R[0][2] - R[2][0]) / s, (R[0][1] + R[1][0]) / s, 0.25 * s, (R[1][2] + R[2][1]) / s]
    s = math.sqrt(1.0 + R[2][2] - R[0][0] - R[1][1]) * 2
    return [(R[1][0] - R[0][1]) / s, (R[0][2] + R[2][0]) / s, (R[1][2] + R[2][1]) / s, 0.25 * s]


def rot_from_quat(q):
    w, x, y, z = q
    n = math.sqrt(w * w + x * x + y * y + z * z)
    w, x, y, z = w / n, x / n, y / n, z / n
    return [
        [1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
        [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
        [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)],
    ]


def mul(R, v):
    return [sum(R[i][j] * v[j] for j in range(3)) for i in range(3)]


def norm(v):
    return math.sqrt(sum(c * c for c in v))


def angle(a, b):
    c = sum(x * y for x, y in zip(a, b)) / (norm(a) * norm(b))
    return math.acos(max(-1.0, min(1.0, c)))


def plane(p, u, h, sig_phi):
    """Intersect the ray p + s*u (u unit) with z = h. Returns (range, sigma) or None."""
    if abs(u[2]) < math.sin(MIN_DEPRESSION):
        return None
    s = (h - p[2]) / u[2]
    if not (s > 0) or s > MAX_RANGE:
        return None
    return s, s * math.sqrt(max(0.0, 1 - u[2] * u[2])) / abs(u[2]) * sig_phi


def solve(obj, geom, mode, focal, r2c_t, r2c_q, img_w, img_h):
    """obj: dict with x1,y1,x2,y2 and ncx..ny2. geom: dict widthM/heightM/centerHeightM (None = unknown).
    Returns dict(flags, yaw, elevation, r=[x,y,z]|None, rangeStd|None)."""
    out = {"flags": 0, "yaw": None, "elevation": None, "r": None, "rangeStd": None}
    clip_x = obj["x1"] <= CLIP_MARGIN_PX or obj["x2"] >= img_w - CLIP_MARGIN_PX
    clip_y = obj["y1"] <= CLIP_MARGIN_PX or obj["y2"] >= img_h - CLIP_MARGIN_PX
    if clip_x or clip_y:
        out["flags"] |= F_CLIPPED
    if not focal > 0:
        return out
    out["flags"] |= F_BEARING
    ncx, ncy, nx1, ny1, nx2, ny2 = (obj[k] for k in ("ncx", "ncy", "nx1", "ny1", "nx2", "ny2"))
    out["yaw"] = math.atan2(-ncx, 1.0)
    out["elevation"] = math.atan2(-ncy, math.sqrt(1 + ncx * ncx))
    if mode == "off":
        return out
    R = rot_from_quat(r2c_q)
    p = list(r2c_t)
    c = mul(R, [1, -ncx, -ncy])
    n = norm(c)
    u = [v / n for v in c]
    th_w = angle([1, -nx1, -ncy], [1, -nx2, -ncy])
    th_h = angle([1, -ncx, -ny1], [1, -ncx, -ny2])
    sig_phi = math.sqrt(max(CENTER_NOISE_PX / focal, CENTER_NOISE_FRAC * th_h) ** 2 + MOUNT_SIGMA ** 2)

    W, H, hc = geom.get("widthM"), geom.get("heightM"), geom.get("centerHeightM")
    h = hc if hc is not None else (H / 2 if H is not None else None)
    no_geom = W is None and H is None and hc is None

    def floor_contact():
        b = mul(R, [1, -ncx, -ny2])
        nb = norm(b)
        ub = [v / nb for v in b]
        g = plane(p, ub, 0.0, sig_phi)
        if g is None:
            return
        out["r"] = [p[i] + g[0] * ub[i] for i in range(3)]
        out["rangeStd"] = g[1]
        out["flags"] |= F_POSITION | F_GROUND | F_FLOOR

    ground = None
    if mode in ("auto", "ground"):
        if no_geom or (mode == "ground" and h is None):
            floor_contact()
            return out
        if h is not None:
            ground = plane(p, u, h, sig_phi)
    size = None
    if mode in ("auto", "size"):
        ranges, sig = [], 0.0
        if W is not None and not clip_x and th_w > 0:
            ranges.append(W / (2 * math.tan(th_w / 2)))
            sig = max(sig, max(SIZE_NOISE_PX / (focal * th_w), SIZE_NOISE_FRAC))
        if H is not None and not clip_y and th_h > 0:
            ranges.append(H / (2 * math.tan(th_h / 2)))
            sig = max(sig, max(SIZE_NOISE_PX / (focal * th_h), SIZE_NOISE_FRAC))
        if ranges:
            r_s = sum(ranges) / len(ranges)
            if 0 < r_s <= MAX_RANGE:
                size = (r_s, r_s * sig)
    if ground and size:
        wg, ws = 1 / ground[1] ** 2, 1 / size[1] ** 2
        rng = (ground[0] * wg + size[0] * ws) / (wg + ws)
        std = math.sqrt(1 / (wg + ws))
        out["flags"] |= F_GROUND | F_SIZE
    elif ground:
        rng, std = ground
        out["flags"] |= F_GROUND
    elif size:
        rng, std = size
        out["flags"] |= F_SIZE
    else:
        return out
    out["r"] = [p[i] + rng * u[i] for i in range(3)]
    out["rangeStd"] = std
    out["flags"] |= F_POSITION
    return out


def fnv1a32(s):
    h = 0x811C9DC5
    for b in s.encode():
        h = ((h ^ b) * 0x01000193) & 0xFFFFFFFF
    return h


def encode(hdr, objs):
    nan = float("nan")
    b = struct.pack(
        "<BBHIqIIHHff7fII",
        1, hdr["flags"], len(objs), hdr["frameSeq"], hdr["captureTimeUs"], hdr["latencyUs"], hdr["inferenceUs"],
        hdr["imageWidth"], hdr["imageHeight"], hdr["fps"], hdr["focalPx"], *hdr["r2c"], hdr["modelHash"], 0)
    assert len(b) == 72
    for o in objs:
        n = [o[k] if o["flags"] & F_BEARING else nan for k in ("ncx", "ncy", "nx1", "ny1", "nx2", "ny2")]
        r = o["r"] if o["flags"] & F_POSITION else [nan] * 3
        std = o["rangeStd"] if o["flags"] & F_POSITION else nan
        e = struct.pack("<HBBIf4f6f3ffHH", o["classId"], o["flags"], 0, o["trackId"], o["confidence"],
                        o["x1"], o["y1"], o["x2"], o["y2"], *n, *r, std, o["ageFrames"], 0)
        assert len(e) == 72
        b += e
    return b


def project(pt_robot, size_wh, r2c_t, R):
    """Synthetic box of an object centred at pt_robot (robot frame) with apparent size (W, H)."""
    d = [pt_robot[i] - r2c_t[i] for i in range(3)]
    Rt = [[R[j][i] for j in range(3)] for i in range(3)]
    x, y, z = mul(Rt, d)
    W, H = size_wh
    return {"ncx": -y / x, "ncy": -z / x, "nx1": -(y + W / 2) / x, "nx2": -(y - W / 2) / x,
            "ny1": -(z + H / 2) / x, "ny2": -(z - H / 2) / x}


def main():
    img_w, img_h, focal = 1600, 1304, 1150.0
    cx, cy = 800.0, 652.0
    cases = []

    def add_case(name, mount, calibrated, mode, items):
        t = mount[:3]
        R = rot_rpy(mount[3] * DEG, mount[4] * DEG, mount[5] * DEG)
        q = quat_from_rot(R)
        r2c32 = [f32(v) for v in t + q]
        hdr = {"flags": 1 | (2 if calibrated else 0), "frameSeq": 1000 + len(cases),
               "captureTimeUs": 123456789012 + 16667 * len(cases), "latencyUs": 31250, "inferenceUs": 18400,
               "imageWidth": img_w, "imageHeight": img_h, "fps": f32(58.5), "focalPx": f32(focal) if calibrated else 0.0,
               "r2c": r2c32, "modelHash": fnv1a32("fuelV1-yolo11n")}
        objs, expect = [], []
        for i, it in enumerate(items):
            n = project(it["at"], it["apparent"], t, R)
            # A pinhole camera without distortion: pixels follow from the normalized coordinates.
            o = {"classId": it.get("classId", 0), "trackId": 7 + i, "confidence": f32(0.9 - 0.1 * i), "ageFrames": 12 + i}
            o["x1"], o["x2"] = f32(cx + focal * n["nx1"]), f32(cx + focal * n["nx2"])
            o["y1"], o["y2"] = f32(cy + focal * n["ny1"]), f32(cy + focal * n["ny2"])
            if "clip" in it:   # the box as the detector would report it at the image border
                o.update({k: f32(v) for k, v in it["clip"].items()})
            for k in n:
                o[k] = f32(n[k])
            geom = it["geometry"]
            # What oriond publishes: solved from the exact inputs.
            s = solve({**o, **n}, geom, mode, focal if calibrated else 0.0, t, q, img_w, img_h)
            o["flags"], o["r"], o["rangeStd"] = s["flags"], s["r"], s["rangeStd"]
            objs.append(o)
            # What a library must get when it re-solves from the packet (float32 inputs).
            e = solve(o, geom, mode, hdr["focalPx"], r2c32[:3], r2c32[3:], img_w, img_h)
            dist = None if e["r"] is None else norm([e["r"][j] - r2c32[j] for j in range(3)])
            expect.append({"classId": o["classId"], "trackId": o["trackId"], "confidence": o["confidence"],
                           "ageFrames": o["ageFrames"], "box": [o["x1"], o["y1"], o["x2"], o["y2"]],
                           "geometry": geom, "flags": e["flags"], "yawRad": e["yaw"], "elevationRad": e["elevation"],
                           "robot": e["r"], "rangeStdM": e["rangeStd"], "distanceM": dist})
        cases.append({"name": name, "solve": mode, "header": hdr, "packetHex": encode(hdr, objs).hex(),
                      "objects": expect})

    ball = {"widthM": 0.15, "heightM": 0.15, "centerHeightM": None}
    mount = [0.30, 0.10, 0.50, 0.0, 20.0, 10.0]   # x y z, roll pitch(down) yaw in degrees
    add_case("fused_ball_on_floor", mount, True, "auto", [
        {"at": [2.0, 0.3, 0.075], "apparent": [0.15, 0.15], "geometry": ball},
        {"at": [3.5, -0.8, 0.075], "apparent": [0.15, 0.15], "geometry": ball},
        {"at": [1.2, 0.6, 0.075], "apparent": [0.15, 0.15], "geometry": ball},
    ])
    add_case("ground_only", mount, True, "ground", [
        {"at": [2.4, -0.2, 0.075], "apparent": [0.15, 0.15], "geometry": ball},
        {"at": [1.6, 0.4, 0.10], "apparent": [0.30, 0.20], "geometry": {"widthM": None, "heightM": None, "centerHeightM": 0.10}},
    ])
    add_case("size_only_level_camera", [0.2, 0.0, 0.30, 0.0, 0.0, 0.0], True, "auto", [
        # camera level with the object: the ray is parallel to the floor, only the size solve works
        {"at": [3.0, 0.5, 0.30], "apparent": [0.36, 0.36], "geometry": {"widthM": 0.36, "heightM": 0.36, "centerHeightM": 0.30}},
        {"at": [2.0, -0.4, 0.32], "apparent": [0.25, 0.10], "geometry": {"widthM": 0.25, "heightM": None, "centerHeightM": None}},
    ])
    add_case("floor_contact_no_geometry", mount, True, "auto", [
        {"at": [1.8, 0.0, 0.10], "apparent": [0.30, 0.20], "geometry": {"widthM": None, "heightM": None, "centerHeightM": None}},
    ])
    add_case("clipped_left_edge", mount, True, "auto", [
        {"at": [1.0, 1.02, 0.075], "apparent": [0.15, 0.15], "geometry": ball, "clip": {"x1": 0.0}},
    ])
    add_case("object_in_the_air_size_mode", mount, True, "size", [
        {"at": [2.5, 0.2, 0.9], "apparent": [0.15, 0.15], "geometry": ball},
    ])
    add_case("not_calibrated", mount, False, "auto", [
        {"at": [2.0, 0.3, 0.075], "apparent": [0.15, 0.15], "geometry": ball},
    ])
    add_case("solve_off", mount, True, "off", [
        {"at": [2.0, 0.3, 0.075], "apparent": [0.15, 0.15], "geometry": ball},
    ])
    add_case("no_objects", mount, True, "auto", [])

    out = {
        "_comment": "Generated by gen_objects_golden.py from the specification. Do not edit by hand.",
        "constants": {"minDepressionDeg": 2.0, "maxRangeM": MAX_RANGE, "centerNoisePx": CENTER_NOISE_PX,
                      "centerNoiseFrac": CENTER_NOISE_FRAC, "mountSigmaDeg": 0.5, "sizeNoisePx": SIZE_NOISE_PX,
                      "sizeNoiseFrac": SIZE_NOISE_FRAC, "clipMarginPx": CLIP_MARGIN_PX},
        "fieldTransform": {"robotPose": [4.0, 2.5, 30.0], "robot": [2.0, 0.3, 0.075],
                           "field": [4.0 + math.cos(30 * DEG) * 2.0 - math.sin(30 * DEG) * 0.3,
                                     2.5 + math.sin(30 * DEG) * 2.0 + math.cos(30 * DEG) * 0.3, 0.075]},
        "cases": cases,
    }
    path = os.path.join(os.path.dirname(os.path.abspath(__file__)), "objects_v1_golden.json")
    with open(path, "w") as f:
        json.dump(out, f, indent=1)
        f.write("\n")
    for c in cases:
        print(c["name"], [(o["flags"], None if o["robot"] is None else [round(v, 3) for v in o["robot"]],
                           None if o["rangeStdM"] is None else round(o["rangeStdM"], 3)) for o in c["objects"]])


if __name__ == "__main__":
    main()
