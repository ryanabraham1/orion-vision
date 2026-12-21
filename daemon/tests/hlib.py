"""Shared helpers for the oriond end-to-end and fault-injection suites.

Everything here drives the real binary: a Daemon process, a pyntcore NT4 server playing the
robot, a UDP time responder implementing docs/NT_SCHEMA.md "Preferred time sync", a TCP proxy
for network faults, and an observation-packet decoder written from the spec.
"""
from __future__ import annotations

import json
import math
import os
import random
import signal
import socket
import struct
import subprocess
import sys
import tempfile
import threading
import time
from dataclasses import dataclass, field

import requests

ROOT = os.path.abspath(os.path.join(os.path.dirname(__file__), "..", ".."))


def mono_us() -> int:
    """CLOCK_MONOTONIC in µs: the daemon's internal time base."""
    return time.clock_gettime_ns(time.CLOCK_MONOTONIC) // 1000


def free_port(kind=socket.SOCK_STREAM) -> int:
    s = socket.socket(socket.AF_INET, kind)
    s.bind(("127.0.0.1", 0))
    p = s.getsockname()[1]
    s.close()
    return p


def wait_for(fn, timeout=10.0, interval=0.05, what="condition"):
    end = time.time() + timeout
    last = None
    while time.time() < end:
        try:
            last = fn()
            if last:
                return last
        except Exception as e:  # noqa: BLE001 - polling
            last = e
        time.sleep(interval)
    raise TimeoutError(f"timed out waiting for {what} (last={last!r})")


# ---------------------------------------------------------------------------------------------
class Daemon:
    def __init__(self, binary, data_dir=None, port=None, fault=False, env=None, log_level="info", extra=()):
        self.binary = binary
        self.data_dir = data_dir or tempfile.mkdtemp(prefix="orion-e2e-")
        self.port = port or free_port()
        self.fault_injection = fault
        self.env = dict(os.environ, **(env or {}))
        self.log_level = log_level
        self.extra = list(extra)
        self.proc = None
        self.log_path = os.path.join(self.data_dir, "..", os.path.basename(self.data_dir) + ".log")
        self.base = f"http://127.0.0.1:{self.port}/api/v1"
        self.s = requests.Session()

    def start(self, wait=True):
        args = [self.binary, "--data-dir", self.data_dir, "--http-port", str(self.port), "--log-level", self.log_level,
                "--bind", "127.0.0.1"] + self.extra
        if self.fault_injection:
            args.append("--enable-fault-injection")
        self._log = open(self.log_path, "ab")
        self.proc = subprocess.Popen(args, stdout=self._log, stderr=subprocess.STDOUT, env=self.env)
        if wait:
            wait_for(lambda: self.alive() and self.get("/status").status_code == 200, 15, what="daemon up")
        return self

    def alive(self):
        return self.proc is not None and self.proc.poll() is None

    def stop(self, timeout=15):
        if not self.proc:
            return None
        if self.alive():
            self.proc.send_signal(signal.SIGTERM)
            try:
                self.proc.wait(timeout)
            except subprocess.TimeoutExpired:
                self.proc.kill()
                self.proc.wait()
                raise AssertionError("daemon did not stop within %ss of SIGTERM" % timeout)
        rc = self.proc.returncode
        self.proc = None
        self._log.close()
        return rc

    def kill9(self):
        if self.alive():
            self.proc.send_signal(signal.SIGKILL)
            self.proc.wait()
        self.proc = None
        self._log.close()

    def log_text(self):
        with open(self.log_path, "rb") as f:
            return f.read().decode(errors="replace")

    # HTTP helpers --------------------------------------------------------------------------------
    def req(self, method, path, **kw):
        kw.setdefault("timeout", 10)
        return self.s.request(method, self.base + path, **kw)

    def get(self, path, **kw):
        return self.req("GET", path, **kw)

    def put(self, path, body=None, **kw):
        return self.req("PUT", path, json=body, **kw) if body is not None else self.req("PUT", path, **kw)

    def post(self, path, body=None, **kw):
        return self.req("POST", path, json=body, **kw) if body is not None else self.req("POST", path, **kw)

    def delete(self, path, **kw):
        return self.req("DELETE", path, **kw)

    def status(self):
        r = self.get("/status")
        r.raise_for_status()
        return r.json()

    def cam_status(self, cam):
        for c in self.status()["cameras"]:
            if c["id"] == cam:
                return c
        return None

    def fault(self, **knobs):
        r = self.post("/debug/fault", knobs)
        assert r.status_code == 200, r.text
        return r.json()

    def add_synthetic(self, cam, nick, scene="field", fmt="MJPG", w=1600, h=1200, fps=60, query="", r2c=None, **cfg):
        body = {"nickname": nick, "enabled": True, "source": f"synthetic:{scene}{query}",
                "mode": {"width": w, "height": h, "fps": fps, "format": fmt}}
        if r2c:
            body["robotToCamera"] = r2c
        body.update(cfg)
        r = self.put(f"/cameras/{cam}/config", body)
        assert r.status_code == 200, r.text
        return r.json()

    def truth(self, cam):
        p = os.path.join(self.data_dir, "synthetic", cam + ".json")
        wait_for(lambda: os.path.exists(p), 30, what="synthetic truth " + cam)
        with open(p) as f:
            return json.load(f)

    def calibrate_from_truth(self, cam):
        t = self.truth(cam)
        r = self.put(f"/cameras/{cam}/calibrations", {"width": t["width"], "height": t["height"],
                                                       "cameraMatrix": t["cameraMatrix"], "distCoeffs": t["distCoeffs"],
                                                       "rmsErrorPx": 0.0})
        assert r.status_code == 200, r.text
        return t

    def wait_streaming(self, cam, timeout=40, fps=None):
        def ok():
            c = self.cam_status(cam)
            return c and c["streaming"] and (fps is None or c["fps"] >= fps)
        return wait_for(ok, timeout, 0.2, what=f"{cam} streaming")


# ---------------------------------------------------------------------------------------------
class Sse:
    """Minimal SSE reader on a background thread."""

    def __init__(self, url):
        self.url = url
        self.events = []
        self.lock = threading.Lock()
        self.stop_flag = False
        self.th = threading.Thread(target=self._run, daemon=True)
        self.th.start()

    def _run(self):
        try:
            with requests.get(self.url, stream=True, timeout=(5, 30)) as r:
                self.status = r.status_code
                buf = b""
                for chunk in r.iter_content(chunk_size=None):
                    if self.stop_flag:
                        break
                    buf += chunk
                    while b"\n\n" in buf:
                        ev, buf = buf.split(b"\n\n", 1)
                        name, data = None, None
                        for line in ev.decode().split("\n"):
                            if line.startswith("event: "):
                                name = line[7:]
                            elif line.startswith("data: "):
                                data = line[6:]
                            elif line.startswith(":"):
                                name = name or "comment"
                        if name:
                            with self.lock:
                                self.events.append((time.time(), name, json.loads(data) if data else None))
        except Exception as e:  # noqa: BLE001
            self.error = e

    def of(self, name):
        with self.lock:
            return [e[2] for e in self.events if e[1] == name]

    def close(self):
        self.stop_flag = True


# ---------------------------------------------------------------------------------------------
class UdpTimeServer:
    """Python twin of robotlib OrionTimeServer (docs/NT_SCHEMA.md "Preferred time sync")."""

    def __init__(self, clock_us, port=0, epoch=None, host="127.0.0.1"):
        self.clock_us = clock_us
        self.epoch = epoch if epoch is not None else random.getrandbits(32)
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.sock.bind((host, port))
        self.sock.settimeout(0.1)
        self.port = self.sock.getsockname()[1]
        self.pings = 0
        self.drop = False           # black hole
        self.delay_s = 0.0          # extra reply delay
        self.malformed = False      # reply with garbage
        self.stop_flag = False
        self.th = threading.Thread(target=self._run, daemon=True)
        self.th.start()

    def _run(self):
        while not self.stop_flag:
            try:
                data, addr = self.sock.recvfrom(64)
            except socket.timeout:
                continue
            except OSError:
                break
            now = self.clock_us()
            if len(data) != 16 or data[:4] != b"ORTS" or data[4] != 1 or data[5] != 1:
                continue
            self.pings += 1
            if self.drop:
                continue
            client_t = struct.unpack_from("<q", data, 8)[0]
            if self.malformed:
                out = b"ORTS" + bytes([1, 2, 0, 0]) + os.urandom(24)
            else:
                out = b"ORTS" + bytes([1, 2, 0, 0]) + struct.pack("<qqII", client_t, now, self.epoch, 0)
            if self.delay_s:
                threading.Timer(self.delay_s, lambda o=out, a=addr: self._send(o, a)).start()
            else:
                self._send(out, addr)

    def _send(self, out, addr):
        try:
            self.sock.sendto(out, addr)
        except OSError:
            pass

    def close(self):
        self.stop_flag = True
        self.th.join()
        self.sock.close()


# ---------------------------------------------------------------------------------------------
class NtServer:
    """pyntcore NT4 server playing the roboRIO. server_now() is its time base (µs)."""

    def __init__(self, port=None, host="127.0.0.1"):
        import ntcore  # noqa: PLC0415
        self.ntcore = ntcore
        self.host = host
        self.port = port or free_port()
        self.inst = ntcore.NetworkTableInstance.create()
        self.persist = tempfile.mktemp(prefix="nt-persist-", suffix=".json")
        self.inst.startServer(self.persist, host, 0, self.port)
        self._subs = {}

    def server_now(self):
        return self.ntcore._now()

    def offset_from_mono(self, n=200):
        """server_time - CLOCK_MONOTONIC (µs), measured with tight bracketing."""
        best = None
        for _ in range(n):
            a = mono_us()
            s = self.server_now()
            b = mono_us()
            if best is None or b - a < best[0]:
                best = (b - a, s - (a + b) / 2)
        return best[1]

    def connections(self):
        return self.inst.getConnections()

    def raw_sub(self, topic, typestr="orion.obs.v1"):
        t = self.inst.getRawTopic(topic)
        sub = t.subscribe(typestr, b"", self.ntcore.PubSubOptions(sendAll=True, keepDuplicates=True, pollStorage=2000))
        self._subs[f"{topic}#{len(self._subs)}"] = sub
        return sub

    def generic_sub(self, topic, typestr):
        opts = self.ntcore.PubSubOptions(sendAll=True, keepDuplicates=True, pollStorage=2000)
        typed = {"int": lambda: self.inst.getIntegerTopic(topic).subscribe(0, opts),
                 "string[]": lambda: self.inst.getStringArrayTopic(topic).subscribe([], opts),
                 "int[]": lambda: self.inst.getIntegerArrayTopic(topic).subscribe([], opts),
                 "double": lambda: self.inst.getDoubleTopic(topic).subscribe(0.0, opts),
                 "boolean": lambda: self.inst.getBooleanTopic(topic).subscribe(False, opts),
                 "string": lambda: self.inst.getStringTopic(topic).subscribe("", opts)}
        if typestr in typed:
            sub = typed[typestr]()
            self._subs[f"{topic}#{len(self._subs)}"] = sub
            return sub
        t = self.inst.getTopic(topic)
        sub = t.genericSubscribe(typestr, opts)
        self._subs[f"{topic}#{len(self._subs)}"] = sub
        return sub

    def publisher(self, topic, typestr, **opts):
        t = self.inst.getTopic(topic)
        return t.genericPublish(typestr, self.ntcore.PubSubOptions(**opts))

    def close(self):
        # Close every handle before destroying the instance: ntcore reuses handle values for the
        # next instance, and a stale Python subscriber released later would silently unsubscribe
        # the new instance's subscriber that got the same handle.
        for sub in self._subs.values():
            sub.close()
        self._subs.clear()
        self.inst.stopServer()
        self.ntcore.NetworkTableInstance.destroy(self.inst)
        try:
            os.unlink(self.persist)
        except OSError:
            pass


# ---------------------------------------------------------------------------------------------
class TcpProxy:
    """TCP proxy between the daemon and the NT server for network faults: latency (per
    direction, with jitter / bursts), black hole (accept bytes, deliver nothing), cut, and
    injection of raw bytes towards the client."""

    def __init__(self, target_port, listen_port=None):
        self.target_port = target_port
        self.ls = socket.socket()
        self.ls.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
        self.ls.bind(("127.0.0.1", listen_port or 0))
        self.ls.listen(8)
        self.ls.settimeout(0.2)
        self.port = self.ls.getsockname()[1]
        self.delay_up = 0.0      # client -> server (s)
        self.delay_down = 0.0    # server -> client
        self.jitter = 0.0
        self.burst = False       # hold data and release it in bursts every 300 ms
        self.blackhole = False
        self.stop_flag = False
        self.conns = []
        self.th = threading.Thread(target=self._accept, daemon=True)
        self.th.start()

    def _accept(self):
        while not self.stop_flag:
            try:
                c, _ = self.ls.accept()
            except socket.timeout:
                continue
            except OSError:
                break
            try:
                s = socket.create_connection(("127.0.0.1", self.target_port), timeout=2)
            except OSError:
                c.close()
                continue
            for sock in (c, s):
                sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
            self.conns.append((c, s))
            threading.Thread(target=self._pump, args=(c, s, "up"), daemon=True).start()
            threading.Thread(target=self._pump, args=(s, c, "down"), daemon=True).start()

    def _pump(self, src, dst, direction):
        import queue  # noqa: PLC0415
        q = queue.Queue()

        def sender():
            while True:
                item = q.get()
                if item is None:
                    return
                due, data = item
                while True:
                    now = time.time()
                    if self.burst:
                        due = max(due, math.ceil(now / 0.3) * 0.3)
                    if now >= due:
                        break
                    time.sleep(min(0.01, due - now))
                if self.blackhole:
                    continue
                try:
                    dst.sendall(data)
                except OSError:
                    return

        th = threading.Thread(target=sender, daemon=True)
        th.start()
        src.settimeout(0.2)
        while not self.stop_flag:
            try:
                data = src.recv(65536)
            except socket.timeout:
                continue
            except OSError:
                break
            if not data:
                break
            d = self.delay_up if direction == "up" else self.delay_down
            d += random.uniform(0, self.jitter)
            q.put((time.time() + d, data))
        q.put(None)
        for s in (src, dst):
            try:
                s.shutdown(socket.SHUT_RDWR)
            except OSError:
                pass

    def inject_down(self, data: bytes):
        for c, _ in list(self.conns):
            try:
                c.sendall(data)
            except OSError:
                pass

    def cut(self):
        for c, s in list(self.conns):
            for x in (c, s):
                try:
                    x.shutdown(socket.SHUT_RDWR)
                    x.close()
                except OSError:
                    pass
        self.conns.clear()

    def close(self):
        self.stop_flag = True
        self.cut()
        self.ls.close()


# ---------------------------------------------------------------------------------------------
@dataclass
class Obs:
    version: int
    flags: int
    frame_seq: int
    capture_time_us: int
    latency_us: int
    exposure_us: int
    width: int
    height: int
    fps: float
    pose: tuple            # x y z qw qx qy qz
    reproj: float
    ambiguity: float
    avg_dist: float
    area_frac: float
    std: tuple
    alt: tuple
    tags_used: int
    tags: list = field(default_factory=list)

    @property
    def synced(self):
        return bool(self.flags & 1)

    @property
    def pose_valid(self):
        return bool(self.flags & 2)

    @property
    def multi_tag(self):
        return bool(self.flags & 4)

    @property
    def calibrated(self):
        return bool(self.flags & 16)

    def yaw(self):
        w, x, y, z = self.pose[3:]
        return math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))


def decode_obs(b: bytes) -> Obs:
    """Decoder written from docs/NT_SCHEMA.md (rejects wrong sizes / versions)."""
    if len(b) < 140:
        raise ValueError("short packet")
    version, flags, ntags, seq, t, lat, exp, w, h, fps, r1, r2 = struct.unpack_from("<BBHIqIIHHfII", b, 0)
    if version != 1:
        raise ValueError("unknown version")
    if len(b) != 40 + 100 + 112 * ntags:
        raise ValueError("size mismatch")
    pose = struct.unpack_from("<7d", b, 40)
    f = struct.unpack_from("<4f3f3f", b, 96)
    used, res = struct.unpack_from("<HH", b, 136)
    tags = []
    for i in range(ntags):
        o = 140 + 112 * i
        tid, ham, tflags, margin = struct.unpack_from("<hBBf", b, o)
        corners = struct.unpack_from("<8f", b, o + 8)
        rest = struct.unpack_from("<2f3f4ff3f4ff", b, o + 40)
        tags.append({"id": tid, "hamming": ham, "flags": tflags, "margin": margin, "corners": corners,
                     "area": rest[0], "ambiguity": rest[1], "t": rest[2:5], "q": rest[5:9], "err": rest[9],
                     "alt_t": rest[10:13], "alt_q": rest[13:17], "alt_err": rest[17]})
    return Obs(version, flags, seq, t, lat, exp, w, h, fps, pose, f[0], f[1], f[2], f[3], f[4:7], f[7:10], used, tags)


def finite_obs(o: Obs) -> bool:
    vals = list(o.pose) + [o.reproj, o.ambiguity, o.avg_dist, o.area_frac] + list(o.std)
    for t in o.tags:
        vals += list(t["corners"]) + [t["area"], t["margin"]]
    return all(math.isfinite(v) for v in vals)


# ---------------------------------------------------------------------------------------------
class Results:
    """Collects pass / fail / not-testable lines for the final report."""

    def __init__(self):
        self.rows = []

    def add(self, name, status, detail=""):
        self.rows.append((name, status, detail))
        mark = {"pass": "PASS", "fail": "FAIL", "n/t": "N/T "}[status]
        print(f"[{mark}] {name}" + (f" — {detail}" if detail else ""), flush=True)

    def run(self, name, fn, *a, **kw):
        t0 = time.time()
        try:
            detail = fn(*a, **kw)
            self.add(name, "pass", (detail or "") + f" ({time.time() - t0:.1f}s)")
            return True
        except NotTestable as e:
            self.add(name, "n/t", str(e))
        except Exception as e:  # noqa: BLE001
            import traceback  # noqa: PLC0415
            traceback.print_exc()
            self.add(name, "fail", f"{type(e).__name__}: {e}")
        return False

    def summary(self):
        n = {s: sum(1 for r in self.rows if r[1] == s) for s in ("pass", "fail", "n/t")}
        print(f"\n== {n['pass']} passed, {n['fail']} failed, {n['n/t']} not testable ==")
        return n["fail"] == 0


class NotTestable(Exception):
    pass


def check(cond, msg="check failed"):
    if not cond:
        raise AssertionError(msg)


def quantile(vals, q):
    v = sorted(vals)
    if not v:
        return float("nan")
    return v[min(len(v) - 1, int(q * (len(v) - 1) + 0.5))]


if __name__ == "__main__":
    print("helper module; run e2e.py or faults.py", file=sys.stderr)
