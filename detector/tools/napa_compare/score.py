#!/usr/bin/env python3
"""Score runner outputs (Orion or NAPA) against the synthetic ground truth. No dependencies.

    score.py --frames DIR --count N --run NAME:DETS:TIMES [--run ...] [--json out.json] [--buckets all,size/08-12px,...]

Matching follows orion-eval (tools/synth/eval.cpp): a detection belongs to the first tag36h11 GT tag whose
quad contains its centre (intersection of the diagonals); another id there is a wrong id, a second
detection is a duplicate (false positive), no GT tag is a false positive. Corner error per matched tag
uses the best of the 4 cyclic corner orders (both directions): the detectors report corners in
different orders, and the order is a convention, not an accuracy property. The share of tags whose
reported order already equals the ground truth's is printed as "order ok".
"""
import argparse
import json
import math
import os
import sys
from collections import defaultdict

SCEN_ORDER = ["all"]


def size_bucket(s):
    for lim, name in ((12, "08-12px"), (20, "12-20px"), (40, "20-40px"), (100, "40-100px"), (250, "100-250px")):
        if s < lim:
            return "size/" + name
    return "size/250+px"


def tilt_bucket(t):
    for lim, name in ((30, "00-30"), (50, "30-50"), (65, "50-65")):
        if t < lim:
            return "tilt/" + name
    return "tilt/65-80"


def read_gt(path):
    with open(path) as f:
        head = f.readline().split()
        scen, lens = head[0], head[1]
        tags = []
        for line in f:
            v = line.split()
            if len(v) < 14:
                continue
            c = [float(x) for x in v[6:14]]
            tags.append({"family": int(v[0]), "id": int(v[1]), "side": float(v[2]), "tilt": float(v[3]),
                         "corners": [(c[0], c[1]), (c[2], c[3]), (c[4], c[5]), (c[6], c[7])]})
    return scen, lens, tags


def inside(q, x, y):
    ins = False
    j = 3
    for i in range(4):
        if (q[i][1] > y) != (q[j][1] > y):
            xi = q[j][0] + (y - q[j][1]) * (q[i][0] - q[j][0]) / (q[i][1] - q[j][1])
            if x < xi:
                ins = not ins
        j = i
    return ins


def centre(c):
    (x0, y0), (x1, y1), (x2, y2), (x3, y3) = c
    # intersection of diagonals 0-2 and 1-3
    d = (x0 - x2) * (y1 - y3) - (y0 - y2) * (x1 - x3)
    if abs(d) < 1e-12:
        return sum(p[0] for p in c) / 4, sum(p[1] for p in c) / 4
    a = x0 * y2 - y0 * x2
    b = x1 * y3 - y1 * x3
    return (a * (x1 - x3) - (x0 - x2) * b) / d, (a * (y1 - y3) - (y0 - y2) * b) / d


def corner_errors(det, gt):
    best, best_k = None, None
    for rev in (False, True):
        d = det[::-1] if rev else det
        for r in range(4):
            e = [math.hypot(d[(k + r) % 4][0] - gt[k][0], d[(k + r) % 4][1] - gt[k][1]) for k in range(4)]
            s = sum(x * x for x in e)
            if best is None or s < best[0]:
                best, best_k = (s, e), (rev, r)
    return best[1], best_k == (False, 0)


def read_dets(path):
    by = defaultdict(list)
    with open(path) as f:
        for line in f:
            v = line.split()
            if len(v) < 12:
                continue
            c = [float(x) for x in v[4:12]]
            by[int(v[0])].append({"id": int(v[1]), "corners": [(c[0], c[1]), (c[2], c[3]), (c[4], c[5]), (c[6], c[7])]})
    return by


def read_times(path):
    with open(path) as f:
        return [float(line.split()[2]) for line in f if line.strip()]


def pct(v, p):
    if not v:
        return 0.0
    v = sorted(v)
    k = min(len(v) - 1, max(0, math.ceil(p * len(v)) - 1))
    return v[k]


def score(frames_dir, count, dets):
    b = defaultdict(lambda: {"gt": 0, "found": 0, "fp": 0, "wrong": 0, "err": [], "order_ok": 0})
    per_tag = {}   # (frame, gt index) -> 4 corner errors
    for i in range(count):
        scen, lens, gts = read_gt(os.path.join(frames_dir, "%05d.txt" % i))
        match = [-1] * len(gts)
        errs = [None] * len(gts)
        fp = wrong = 0
        order_ok = [False] * len(gts)
        for di, d in enumerate(dets.get(i, [])):
            cx, cy = centre(d["corners"])
            hit = next((g for g, t in enumerate(gts) if t["family"] == 0 and inside(t["corners"], cx, cy)), -1)
            if hit < 0:
                fp += 1
            elif gts[hit]["id"] != d["id"]:
                wrong += 1
            elif match[hit] >= 0:
                fp += 1
            else:
                match[hit] = di
                errs[hit], order_ok[hit] = corner_errors(d["corners"], gts[hit]["corners"])
        for key in ("all", "scenario/" + scen, "lens/" + lens):
            b[key]["fp"] += fp
            b[key]["wrong"] += wrong
        for g, t in enumerate(gts):
            for key in ("all", "scenario/" + scen, "lens/" + lens, size_bucket(t["side"]), tilt_bucket(t["tilt"])):
                s = b[key]
                s["gt"] += 1
                if match[g] >= 0:
                    s["found"] += 1
                    s["err"].extend(errs[g])
                    s["order_ok"] += order_ok[g]
            if match[g] >= 0:
                per_tag[(i, g)] = errs[g]
    out = {}
    for k, s in b.items():
        e = s["err"]
        out[k] = {"gt": s["gt"], "found": s["found"], "recall": 100.0 * s["found"] / s["gt"] if s["gt"] else None,
                  "fp": s["fp"], "wrong_id": s["wrong"],
                  "corner_rmse_px": math.sqrt(sum(x * x for x in e) / len(e)) if e else None,
                  "corner_p50_px": pct(e, 0.5) if e else None, "order_ok": s["order_ok"]}
    return out, per_tag


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--frames", required=True)
    ap.add_argument("--count", type=int, required=True)
    ap.add_argument("--run", action="append", required=True, help="NAME:DETS:TIMES")
    ap.add_argument("--json")
    ap.add_argument("--common-with", help="also report corner RMSE on the tags this run AND the named run both found")
    ap.add_argument("--buckets", default="all,size/08-12px,size/12-20px,size/20-40px,tilt/65-80,scenario/low_contrast,"
                                          "scenario/motion,scenario/defocus,scenario/noise")
    a = ap.parse_args()
    res = {}
    for r in a.run:
        name, dpath, tpath = r.split(":")
        t = read_times(tpath)
        res[name] = {"timing_ms": {"p50": pct(t, .5) / 1e3, "p95": pct(t, .95) / 1e3, "p99": pct(t, .99) / 1e3,
                                   "mean": sum(t) / len(t) / 1e3, "samples": len(t)},
                     }
        res[name]["buckets"], res[name]["_tags"] = score(a.frames, a.count, read_dets(dpath))
    if a.common_with:
        ref = res[a.common_with]["_tags"]
        for n, r in res.items():
            keys = [k for k in r["_tags"] if k in ref]
            e = [x for k in keys for x in r["_tags"][k]]
            r["common_rmse_px"] = math.sqrt(sum(x * x for x in e) / len(e)) if e else None
            r["common_tags"] = len(keys)
    w = max(len(n) for n in res)
    cw = a.common_with
    print(f"{'detector/config':<{w}} | p50 ms | p95 ms | p99 ms | mean ms | recall % | FP | wrong id | corner RMSE px | order ok"
          + (f" | RMSE on tags also found by {cw}" if cw else ""))
    for n, r in res.items():
        t, al = r["timing_ms"], r["buckets"]["all"]
        print(f"{n:<{w}} | {t['p50']:6.3f} | {t['p95']:6.3f} | {t['p99']:6.3f} | {t['mean']:7.3f} | "
              f"{al['recall']:7.2f}% | {al['fp']:2d} | {al['wrong_id']:8d} | {al['corner_rmse_px'] or 0:14.3f} | "
              f"{al['order_ok']}/{al['found']}"
              + (f" | {r['common_rmse_px']:.3f} ({r['common_tags']} tags)" if cw and r.get("common_rmse_px") else ""))
    names = list(res)
    print("\nrecall % per bucket (found/gt)")
    print(f"{'bucket':<22} " + " ".join(f"{n:>{max(16, len(n))}}" for n in names))
    for bk in a.buckets.split(","):
        cells = []
        for n in names:
            s = res[n]["buckets"].get(bk)
            txt = "%.1f (%d/%d)" % (s["recall"], s["found"], s["gt"]) if s and s["gt"] else "-"
            cells.append(txt.rjust(max(16, len(n))))
        print(f"{bk:<22} " + " ".join(cells))
    if a.json:
        for r in res.values():
            r.pop("_tags", None)
        with open(a.json, "w") as f:
            json.dump(res, f, indent=1)


if __name__ == "__main__":
    sys.exit(main())
