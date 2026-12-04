"""Bandwidth budget / preview governor scenarios (run from faults.py, group "bandwidth.").

One daemon, two synthetic 1280x720 @ 60 fps cameras (cam0 'field' scene, cam1 'clutter' - a busy
background whose previews are ~5x larger), NT to a pyntcore server playing the robot (publishes
/orion/robot/fms_attached), fault knob network.treatLoopbackAsRadio so the test's loopback
clients are budgeted like radio clients. Preview bytes are counted at the client socket over 5 s
windows after a 2 s settle; vision is checked from NT observations and GET /status.
"""
from __future__ import annotations

import os
import socket
import threading
import time

import requests

from hlib import Daemon, NotTestable, NtServer, check, wait_for  # noqa: F401

R2C = {"x": 0.3, "y": 0.0, "z": 0.5, "rollDeg": 0, "pitchDeg": -10, "yawDeg": 0}
SETTLE, WINDOW = 2.0, 5.0


class Reader:
    """Reads an HTTP stream in a thread and records (time, bytes) at the socket. `rate_bps`:
    optional read rate limit (slow client)."""

    def __init__(self, url, rate_bps=None):
        self.url = url
        self.rate = rate_bps
        self.log = []
        self.status = None
        self.body = b""
        self.stop_flag = False
        self.lock = threading.Lock()
        self.th = threading.Thread(target=self._run, daemon=True)
        self.th.start()
        wait_for(lambda: self.status is not None, 10, what="stream response")

    def _run(self):
        if self.rate:
            return self._run_slow()
        try:
            r = requests.get(self.url, stream=True, timeout=10)
        except requests.RequestException as e:
            self.status = -1
            self.body = str(e).encode()
            return
        self.status = r.status_code
        if r.status_code != 200:
            self.body = r.content
            return
        try:
            for chunk in r.raw.stream(65536, decode_content=False):
                with self.lock:
                    self.log.append((time.monotonic(), len(chunk)))
                if self.stop_flag:
                    break
        except Exception:  # noqa: BLE001
            pass
        r.close()

    def _run_slow(self):
        # Raw socket with a small receive buffer, reading `rate` bytes/s in 50 ms slices.
        host, rest = self.url.split("//", 1)[1].split("/", 1)
        h, p = host.split(":")
        s = socket.socket()
        s.setsockopt(socket.SOL_SOCKET, socket.SO_RCVBUF, 16384)
        s.connect((h, int(p)))
        s.sendall(f"GET /{rest} HTTP/1.1\r\nHost: {host}\r\n\r\n".encode())
        head = s.recv(4096)
        self.status = int(head.split(b" ")[1]) if head.startswith(b"HTTP/") else -1
        per = max(512, int(self.rate * 0.05))
        while not self.stop_flag:
            try:
                b = s.recv(per)
            except OSError:
                break
            if not b:
                break
            with self.lock:
                self.log.append((time.monotonic(), len(b)))
            time.sleep(0.05)
        s.close()

    def bytes_between(self, t0, t1):
        with self.lock:
            return sum(n for t, n in self.log if t0 <= t < t1)

    def close(self):
        self.stop_flag = True


def window(readers, seconds=WINDOW, settle=SETTLE):
    """Socket bit/s per reader over `seconds` after `settle`."""
    time.sleep(settle)
    t0 = time.monotonic()
    time.sleep(seconds)
    t1 = time.monotonic()
    return [r.bytes_between(t0, t1) * 8 / (t1 - t0) for r in readers]


class BwRig:
    def __init__(self, binary, work):
        self.nt = NtServer()
        data = os.path.join(work, "bw")
        os.makedirs(data, exist_ok=True)
        self.d = Daemon(binary, data, fault=True).start()
        d = self.d
        check(d.put("/settings", {"ntServer": f"127.0.0.1:{self.nt.port}", "teamNumber": 9999}).status_code == 200,
              "settings")
        d.add_synthetic("cam0", "bwf", scene="field", w=1280, h=720, fps=60, r2c=R2C)
        d.add_synthetic("cam1", "bwc", scene="clutter", w=1280, h=720, fps=60, r2c=R2C)
        for c in ("cam0", "cam1"):
            d.wait_streaming(c, 40, fps=55)
            d.calibrate_from_truth(c)
        wait_for(lambda: len(self.nt.connections()) >= 1, 15, what="oriond NT connected")
        d.fault(network={"treatLoopbackAsRadio": True})
        self.fms_pub = self.nt.publisher("/orion/robot/fms_attached", "boolean")
        self.obs = self.nt.raw_sub("/orion/bwf/observation")
        self.readers = []
        time.sleep(1.0)
        self.base_vision = self.vision(3.0)

    def net(self):
        return self.d.status()["network"]

    def settings(self, **net):
        r = self.d.put("/settings", {"network": net})
        check(r.status_code == 200, r.text)

    def preview(self, cam, query="overlay=0", rate_bps=None):
        r = Reader(f"{self.d.base}/cameras/{cam}/stream.mjpg?{query}", rate_bps)
        self.readers.append(r)
        return r

    def close_previews(self):
        for r in self.readers:
            r.close()
        self.readers.clear()
        wait_for(lambda: not self.net()["streams"], 10, 0.2, what="previews closed")

    def reset(self):
        """Clean start for a scenario (a failed one may have left previews / settings behind)."""
        self.close_previews()
        self.d.fault(network={"treatLoopbackAsRadio": True, "fmsAttached": None})
        self.settings(fieldMode="on", competitionBudgetMbps=4.0, homeBudgetMbps=None, sseFrameHz=10,
                      ntConvenienceHz=None)
        time.sleep(0.5)

    def vision(self, seconds):
        """NT observations / s of cam0, and both cameras' fps / latency medians from /status."""
        self.obs.readQueue()
        time.sleep(seconds)
        n = len(self.obs.readQueue())
        cams = {c["id"]: c for c in self.d.status()["cameras"]}
        return {"obsPerS": n / seconds, "fps": {k: c["fps"] for k, c in cams.items()},
                "latencyMs": {k: c["latencyMs"]["total"] for k, c in cams.items()}}

    def vision_ok(self, what):
        v = self.vision(2.0)
        b = self.base_vision
        check(v["obsPerS"] >= 0.95 * b["obsPerS"], f"{what}: NT observations {v['obsPerS']:.1f}/s vs "
                                                   f"{b['obsPerS']:.1f}/s before")
        for c in ("cam0", "cam1"):
            check(v["fps"][c] >= b["fps"][c] - 2, f"{what}: {c} fps {v['fps'][c]} vs {b['fps'][c]}")
            check(v["latencyMs"][c] <= b["latencyMs"][c] + 3, f"{what}: {c} latency {v['latencyMs'][c]} ms vs "
                                                              f"{b['latencyMs'][c]} ms")
        return v

    def close(self):
        for r in self.readers:
            r.close()
        rc = self.d.stop()
        self.nt.close()
        return rc


def mb(x):
    return x / 1e6


# ---- scenarios -----------------------------------------------------------------------------------
def bw_unlimited_baseline(rig):
    """Home mode (no FMS, no home budget): nothing is limited; the clutter preview alone is far
    over the competition budget, which is what the next scenarios have to fix."""
    rig.settings(fieldMode="auto")
    n = rig.net()
    check(n["budgetMbps"] is None and not n["fieldMode"]["active"], f"home mode unlimited: {n['fieldMode']}")
    check(n["fieldMode"]["reason"] == "no_fms_topic", f"reason {n['fieldMode']['reason']}")
    r = rig.preview("cam1")
    (bps,) = window([r])
    s = rig.net()["streams"][0]
    check(s["effective"] == s["requested"], f"unlimited: effective {s['effective']} == requested {s['requested']}")
    rig.close_previews()
    check(bps > 4e6, f"clutter preview {mb(bps):.2f} Mbit/s unlimited (expected > 4 to make the budget tests meaningful)")
    return f"clutter preview (high preset, 640x360 @ 30 q70) unlimited: {mb(bps):.2f} Mbit/s"


def bw_previews_under_budget(rig):
    rig.settings(fieldMode="on", competitionBudgetMbps=4.0)
    n = rig.net()
    check(n["fieldMode"]["active"] and n["fieldMode"]["reason"] == "forced_on" and n["budgetMbps"] == 4.0,
          f"forced field mode: {n['fieldMode']} budget {n['budgetMbps']}")
    out = []
    for count in (1, 2, 8):
        for i in range(count):
            rig.preview("cam1" if i % 2 == 0 else "cam0")
        rates = window(rig.readers)
        total = sum(rates)
        streams = rig.net()["streams"]
        check(total <= 4.0e6, f"{count} previews: {mb(total):.2f} Mbit/s at the socket > 4.0 budget")
        check(total >= 0.35 * 4.0e6, f"{count} previews: only {mb(total):.2f} Mbit/s used of 4.0 (too conservative)")
        check(all(r.status == 200 for r in rig.readers), "all previews admitted")
        # fairness: streams of the same camera get similar rates
        for cam in ("cam0", "cam1"):
            rs = [x for x, r in zip(rates, rig.readers) if f"/{cam}/" in r.url]
            if len(rs) >= 2:
                check(max(rs) <= 1.5 * min(rs) + 20e3, f"{count} previews, {cam}: unfair {[round(mb(x), 2) for x in rs]}")
        lim = rig.net()
        check(count == 1 or lim["limited"], f"{count} previews: limited flag")
        if lim["limited"]:
            check(lim["limitedReason"] and "budget 4 Mbit/s" in lim["limitedReason"], f"reason {lim['limitedReason']}")
        v = rig.vision_ok(f"{count} previews under budget")
        eff = sorted({(s["effective"]["fps"], s["effective"]["scale"], s["effective"]["quality"]) for s in streams})
        out.append(f"{count}: {mb(total):.2f} Mbit/s ({', '.join(f'{mb(x):.2f}' for x in rates)}), effective {eff}, "
                   f"obs {v['obsPerS']:.0f}/s")
        rig.close_previews()
    return "; ".join(out)


def bw_live_budget_change(rig):
    rig.settings(fieldMode="on", competitionBudgetMbps=4.0)
    rs = [rig.preview("cam1"), rig.preview("cam0")]
    a = sum(window(rs))
    rig.settings(competitionBudgetMbps=1.0)
    b = sum(window(rs, settle=2.0))
    check(b <= 1.0e6, f"budget 4 -> 1: {mb(b):.2f} Mbit/s after 2 s")
    check(rig.net()["budgetMbps"] == 1.0, "status budget 1.0")
    rig.settings(competitionBudgetMbps=8.0)
    c = sum(window(rs, settle=4.0))
    check(c <= 8.0e6, f"budget 1 -> 8: {mb(c):.2f} Mbit/s")
    check(c > 1.5 * a or c > 4.5e6, f"budget 1 -> 8: recovered to only {mb(c):.2f} Mbit/s (was {mb(a):.2f} at 4)")
    # no oscillation at steady state: effective levels stable over 4 s
    levels = []
    for _ in range(8):
        levels.append(tuple((s["effective"]["fps"], s["effective"]["scale"], s["effective"]["quality"])
                            for s in rig.net()["streams"]))
        time.sleep(0.5)
    changes = sum(1 for x, y in zip(levels, levels[1:]) if x != y)
    check(changes <= 1, f"levels changed {changes} times in 4 s at steady state: {levels}")
    rig.close_previews()
    rig.settings(competitionBudgetMbps=4.0)
    return f"4 Mbit/s: {mb(a):.2f}, -> 1: {mb(b):.2f}, -> 8: {mb(c):.2f} Mbit/s; {changes} level changes in 4 s steady"


def bw_fms_switching(rig):
    rig.settings(fieldMode="auto", competitionBudgetMbps=4.0, homeBudgetMbps=None)
    d = rig.d
    d.fault(network={"fmsAttached": None})
    out = []

    def fm():
        return rig.net()["fieldMode"]

    rig.fms_pub.setBoolean(False)
    wait_for(lambda: fm()["reason"] == "fms_not_attached", 5, 0.1, what="fms_not_attached")
    r = rig.preview("cam1")
    free = sum(window([r]))
    check(rig.net()["budgetMbps"] is None and free > 4e6, f"not attached: unlimited ({mb(free):.2f} Mbit/s)")
    # robot reports FMS attached -> competition budget within ~2 s
    rig.fms_pub.setBoolean(True)
    wait_for(lambda: fm()["active"] and fm()["reason"] == "fms_attached", 5, 0.1, what="fms_attached")
    on = sum(window([r], settle=2.0))
    check(on <= 4.0e6, f"FMS attached: {mb(on):.2f} Mbit/s > 4.0")
    out.append(f"NT false: {mb(free):.2f}, NT true: {mb(on):.2f}")
    # and back
    rig.fms_pub.setBoolean(False)
    wait_for(lambda: not fm()["active"], 5, 0.1, what="field mode off again")
    back = sum(window([r], settle=3.0))
    check(back > 4e6, f"FMS detached: back to {mb(back):.2f} Mbit/s (expected unlimited)")
    out.append(f"NT false again: {mb(back):.2f}")
    # fieldMode off ignores an attached FMS; on forces it
    rig.fms_pub.setBoolean(True)
    rig.settings(fieldMode="off")
    wait_for(lambda: fm()["fmsAttached"] is True, 3, 0.05, what="fmsAttached true reaches oriond")
    f = fm()
    check(not f["active"] and f["reason"] == "forced_off" and f["fmsAttached"] is True, f"forced off: {f}")
    rig.settings(fieldMode="auto")
    wait_for(lambda: fm()["active"], 3, 0.1, what="auto + attached")
    # fault override wins over NT (both ways)
    d.fault(network={"fmsAttached": False})
    time.sleep(0.2)
    f = fm()
    check(not f["active"] and f["fmsAttached"] is False, f"override false over NT true: {f}")
    rig.fms_pub.setBoolean(False)
    time.sleep(0.3)   # NT value false has arrived; the override must still win
    d.fault(network={"fmsAttached": True})
    f = fm()
    check(f["active"] and f["reason"] == "fms_attached", f"override true over NT false: {f}")
    ovr = sum(window([r], settle=2.0))
    check(ovr <= 4.0e6, f"override attached: {mb(ovr):.2f} Mbit/s")
    d.fault(network={"fmsAttached": None})
    wait_for(lambda: not fm()["active"], 3, 0.1, what="override cleared -> NT value (false)")
    # robot gone: NT down -> fmsAttached null -> no_fms_topic (home budget)
    rig.close_previews()
    rig.fms_pub.setBoolean(False)
    out.append(f"override attached: {mb(ovr):.2f}")
    return "Mbit/s " + "; ".join(out) + "; forced_off / auto / override both ways OK"


def bw_override(rig):
    rig.settings(fieldMode="on", competitionBudgetMbps=4.0)
    # Upward overrides are clamped to the camera's stream settings while a budget is in force.
    up = rig.preview("cam0", "overlay=0&fps=60&scale=1&quality=95")
    time.sleep(1.0)
    s = rig.net()["streams"][0]
    check(s["requested"] == {"fps": 30, "scale": 2, "quality": 70}, f"budgeted upward override clamped: {s['requested']}")
    rig.close_previews()
    # Downward overrides are honoured (and never raised).
    dn = rig.preview("cam0", "overlay=0&fps=5&scale=4&quality=40")
    rates = window([dn])
    s = rig.net()["streams"][0]
    check(s["requested"] == {"fps": 5, "scale": 4, "quality": 40}, f"downward override: {s['requested']}")
    check(s["effective"]["fps"] <= 5 and s["effective"]["scale"] >= 4 and s["effective"]["quality"] <= 40,
          f"downward override effective {s['effective']}")
    with dn.lock:
        frames = sum(1 for _ in dn.log)
    rig.close_previews()
    # Unlimited: upward overrides allowed.
    rig.settings(fieldMode="off")
    up = rig.preview("cam0", "overlay=0&fps=60&scale=1&quality=95")
    (bps,) = window([up])
    s = rig.net()["streams"][0]
    check(s["requested"] == {"fps": 60, "scale": 1, "quality": 95} and s["effective"] == s["requested"],
          f"unlimited upward override: {s}")
    rig.close_previews()
    rig.settings(fieldMode="on")
    return (f"budgeted 60/1/95 -> 30/2/70; 5/4/40 honoured ({mb(rates[0]):.2f} Mbit/s); unlimited 60/1/95 "
            f"{mb(bps):.1f} Mbit/s")


def bw_floor_503(rig):
    rig.settings(fieldMode="on", competitionBudgetMbps=0.5)
    refused = None
    for i in range(30):
        r = rig.preview("cam1")
        if r.status == 503:
            refused = r
            break
        check(r.status == 200, f"preview {i}: status {r.status} {r.body[:200]!r}")
        time.sleep(0.3)
    check(refused is not None, "no 503 within 30 previews at a 0.5 Mbit/s budget")
    import json as _j  # noqa: PLC0415
    e = _j.loads(refused.body)
    e = e.get("error", {})
    check(e.get("code") == "bandwidth" and "budget" in e.get("message", ""), f"503 body {e}")
    open_ = [r for r in rig.readers if r.status == 200]
    rates = window(open_, settle=2.0)
    total = sum(rates)
    n = rig.net()
    check(total <= 0.5e6 * 1.05, f"{len(open_)} previews at the floor: {mb(total):.3f} Mbit/s > 0.5")
    check(all(x > 0 for x in rates), "every admitted preview still gets frames")
    fl = {(s["effective"]["fps"], s["effective"]["scale"], s["effective"]["quality"]) for s in n["streams"]}
    check(n["limited"] and "at the floor" in (n["limitedReason"] or "") and "refused (503 bandwidth)" in
          (n["limitedReason"] or ""), f"limitedReason {n['limitedReason']}")
    rig.close_previews()
    rig.settings(competitionBudgetMbps=4.0)
    return (f"{len(open_)} clutter previews admitted at 0.5 Mbit/s ({mb(total):.3f} Mbit/s, levels {sorted(fl)}), "
            f"then 503: {e['message'][:90]}…")


def bw_slow_client(rig):
    rig.settings(fieldMode="on", competitionBudgetMbps=4.0)
    slow = rig.preview("cam1", rate_bps=20_000)    # 160 kbit/s reader
    fast = rig.preview("cam1")
    t0 = time.monotonic()
    rates = window([slow, fast], settle=3.0)
    lat = time.monotonic()
    rig.d.status()
    status_ms = (time.monotonic() - lat) * 1000
    check(status_ms < 500, f"status took {status_ms:.0f} ms with a slow client")
    check(rates[1] > 0.5e6, f"normal preview next to a slow one got only {mb(rates[1]):.2f} Mbit/s")
    check(sum(rates) <= 4.0e6, f"total {mb(sum(rates)):.2f} Mbit/s")
    u = rig.net()["usage"]
    check(u["previewMbps"] <= 4.0, f"counted preview {u['previewMbps']} Mbit/s")
    rig.vision_ok("slow client")
    rig.close_previews()
    del t0
    return (f"slow reader {mb(rates[0]):.3f} Mbit/s, normal {mb(rates[1]):.2f} Mbit/s, status {status_ms:.0f} ms, "
            "vision unaffected")


def bw_counters(rig):
    """Per-category counters: loopback vs radio accounting, NT bytes counted."""
    rig.d.fault(network={"treatLoopbackAsRadio": False})
    rig.settings(fieldMode="on", competitionBudgetMbps=4.0)
    r = rig.preview("cam1")
    (bps,) = window([r])
    n = rig.net()
    s = n["streams"][0]
    check(s["loopback"] and s["effective"] == s["requested"], f"loopback preview not budgeted: {s}")
    check(bps > 4e6, f"loopback preview {mb(bps):.2f} Mbit/s (not limited)")
    check(n["usage"]["loopbackMbps"] > 4 and n["usage"]["previewMbps"] < 0.1, f"usage {n['usage']}")
    check(n["usage"]["ntMbps"] > 0.05 and n["usage"]["totalBytes"]["nt"] > 0, f"NT counted: {n['usage']}")
    rig.close_previews()
    rig.d.fault(network={"treatLoopbackAsRadio": True})
    return (f"loopback preview {mb(bps):.2f} Mbit/s unbudgeted (loopbackMbps {n['usage']['loopbackMbps']}), "
            f"ntMbps {n['usage']['ntMbps']}")


SCENARIOS = [
    ("bandwidth.unlimited: home mode, nothing limited", bw_unlimited_baseline),
    ("bandwidth.previews: 1 / 2 / 8 previews under a 4 Mbit/s budget at the socket, fair, vision unaffected",
     bw_previews_under_budget),
    ("bandwidth.live-budget: 4 -> 1 -> 8 Mbit/s live, recovery, no oscillation", bw_live_budget_change),
    ("bandwidth.fms: FMS attached / detached via NT, fieldMode on/off/auto, fault override both ways", bw_fms_switching),
    ("bandwidth.override: per-request overrides (down honoured, up clamped while budgeted)", bw_override),
    ("bandwidth.floor: 503 'bandwidth' when the floor cannot be met", bw_floor_503),
    ("bandwidth.slow-client: slow preview reader", bw_slow_client),
    ("bandwidth.counters: loopback vs radio, NT bytes", bw_counters),
]
