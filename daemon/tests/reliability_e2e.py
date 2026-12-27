#!/usr/bin/env python3
"""Field reliability, end to end with the real daemon: two coprocessors on one robot, robot code's
frame-rate limit and pause, a camera that goes away, the robot's field layout, UVC defaults and
quirks, log download, focus, software update and address API."""
import argparse
import io
import json
import os
import shutil
import stat
import sys
import tarfile
import tempfile
import threading
import time
import zipfile

from hlib import Daemon, NtServer, wait_for

HDR = {"X-Orion-Request": "1"}
MODE = dict(fmt="GREY", w=640, h=480, fps=30)


def warnings(d):
    return d.status()["warnings"]


def script(path, body):
    with open(path, "w") as f:
        f.write("#!/bin/bash\n" + body)
    os.chmod(path, 0o755)
    return path


def two_devices(binary):
    nt = NtServer()
    env = lambda i: {"ORION_DEVICE_ID": i}  # noqa: E731
    a = Daemon(binary, env=env("aaaa"))
    b = Daemon(binary, env=env("bbbb"))
    try:
        for d in (a, b):
            d.start()
            r = d.put("/settings", {"teamNumber": 1234, "ntServer": f"127.0.0.1:{nt.port}"})
            assert r.status_code == 200, r.text
            d.add_synthetic("cam0", "front", **MODE)
        for d in (a, b):
            d.wait_streaming("cam0")
        # Same camera name on both: each says so, and publishes it for the driver station.
        for d, me, other in ((a, "aaaa", "bbbb"), (b, "bbbb", "aaaa")):
            w = wait_for(lambda: [x for x in warnings(d) if "'front'" in x], 15, what="conflict warning")
            assert len(w) == 1, w
            st = d.status()
            assert st["device"]["id"] == me and [o["id"] for o in st["otherDevices"]] == [other], st
            assert st["otherDevices"][0]["cameras"] == ["front"]
        pub = nt.generic_sub("/orion/devices/aaaa/warnings", "string[]")
        wait_for(lambda: any("'front'" in x for x in pub.get()), 10, what="published warning")
        proto = nt.generic_sub("/orion/devices/aaaa/protocol", "int")
        cams = nt.generic_sub("/orion/devices/aaaa/cameras", "string[]")
        wait_for(lambda: proto.get() == 1 and cams.get() == ["front"], 5, what="device topics")
        r = b.put("/cameras/cam0/config", {"nickname": "robot"})
        assert r.status_code == 400 and "robot" in r.text, r.text
        assert b.put("/cameras/cam0/config", {"nickname": "rear"}).status_code == 200
        wait_for(lambda: not any("'front'" in x for x in warnings(a)), 15, what="conflict gone")

        # A camera that is switched off, renamed or lost says connected=false.
        conn = nt.generic_sub("/orion/front/connected", "boolean")
        wait_for(lambda: conn.get(), 10, what="connected=true")
        assert a.put("/cameras/cam0/config", {"enabled": False}).status_code == 200
        wait_for(lambda: conn.get() is False, 5, what="connected=false after disable")
        assert a.put("/cameras/cam0/config", {"enabled": True}).status_code == 200
        wait_for(lambda: conn.get(), 20, what="connected=true again")

        # Robot code limits the frame rate, then pauses the camera.
        limit = nt.inst.getDoubleTopic("/orion/front/fps_limit").publish()
        enabled = nt.inst.getBooleanTopic("/orion/front/enabled").publish()
        raw = nt.raw_sub("/orion/front/observation")
        limit.set(5.0)
        wait_for(lambda: a.cam_status("cam0")["fpsLimit"] == 5, 10, what="limit in status")
        raw.readQueue()
        time.sleep(3)
        n = len(raw.readQueue())
        assert 10 <= n <= 18, f"{n} packets in 3 s at 5 fps"
        enabled.set(False)
        wait_for(lambda: a.cam_status("cam0")["pausedByRobot"], 10, what="paused in status")
        time.sleep(0.5)
        raw.readQueue()
        time.sleep(1.5)
        assert len(raw.readQueue()) == 0
        assert not [w for w in warnings(a) if "front" in w], warnings(a)   # paused is not a fault
        enabled.set(True)
        limit.set(0.0)
        wait_for(lambda: a.cam_status("cam0")["fps"] > 20, 15, what="full rate again")

        # The robot's field layout: the same one is fine, a moved tag is not.
        with open(os.path.join(os.path.dirname(__file__), "../resources/fields/2026-rebuilt-welded.json")) as f:
            lay = json.load(f)
        arr = [lay["field"]["length"], lay["field"]["width"]]
        for t in lay["tags"]:
            p, q = t["pose"]["translation"], t["pose"]["rotation"]["quaternion"]
            arr += [t["ID"], p["x"], p["y"], p["z"], q["W"], q["X"], q["Y"], q["Z"]]
        fl = nt.inst.getDoubleArrayTopic("/orion/robot/field_layout").publish()
        fl.set(arr)
        time.sleep(2.5)
        assert not [w for w in warnings(a) if "layout" in w], warnings(a)
        arr[3] += 0.3
        fl.set(arr)
        w = wait_for(lambda: [x for x in warnings(a) if "layout" in x], 10, what="layout warning")
        assert "300 mm" in w[0], w

        # The other device dies: it is forgotten.
        b.kill9()
        wait_for(lambda: a.status()["otherDevices"] == [], 15, what="dead device forgotten")
        for p in (limit, enabled, fl):
            p.close()
    finally:
        a.stop()
        if b.proc:
            b.stop()
        nt.close()
    print("ok: two devices, robot control, layout check")


def uvc(binary):
    d = Daemon(binary, fault=True)
    try:
        d.start()
        d.fault(camera="cam0", uvcControls=True, identity={"usbId": "0c45:6366", "name": "Arducam OV9281 USB Camera"})
        d.add_synthetic("cam0", "front", **MODE)
        d.wait_streaming("cam0")
        writes = lambda: d.get("/debug/fault").json()["cameras"]["cam0"]["controlWrites"]  # noqa: E731
        wait_for(lambda: "exposure_dynamic_framerate=0" in writes(), 10, what="defaults")
        w = writes()
        assert "focus_automatic_continuous=0" in w and "focus_absolute=0" in w, w
        assert w.index("focus_automatic_continuous=0") < w.index("focus_absolute=0"), w
        ctl = {c["id"]: c for c in d.get("/cameras/cam0").json()["controls"]}
        assert ctl["exposure_time_absolute"]["max"] == 7500, ctl["exposure_time_absolute"]
        # Manual exposure on this sensor only holds after automatic was on and off again: done by the daemon.
        assert d.put("/cameras/cam0/controls", {"auto_exposure": 1, "exposure_time_absolute": 2000}).status_code == 200
        assert writes()[-1] == "exposure_time_absolute=2000", writes()
        mode = lambda fps: {"mode": {"width": 640, "height": 480, "fps": fps, "format": "GREY"}}  # noqa: E731
        exposure = lambda n: [x for x in writes()[n:] if "exposure" in x and "dynamic" not in x]  # noqa: E731
        n = len(writes())
        assert d.put("/cameras/cam0/config", mode(15)).status_code == 200
        manual = ["auto_exposure=1", "exposure_time_absolute=2000"]
        wait_for(lambda: "auto_exposure=3" in exposure(n) and exposure(n)[-2:] == manual, 15, what="exposure kick")
        assert exposure(n)[:3] == manual + ["auto_exposure=3"], exposure(n)
        # Automatic: the saved exposure time is kept but not written (the driver would refuse it).
        n = len(writes())
        assert d.put("/cameras/cam0/controls", {"auto_exposure": 3}).status_code == 200
        assert d.put("/cameras/cam0/config", mode(30)).status_code == 200
        time.sleep(6)
        d.wait_streaming("cam0")
        assert set(exposure(n)) == {"auto_exposure=3"}, exposure(n)
        # Manual again: the saved value comes back by itself.
        n = len(writes())
        assert d.put("/cameras/cam0/controls", {"auto_exposure": 1}).status_code == 200
        assert exposure(n)[-2:] == manual, exposure(n)
        # The user's choice wins over the default.
        assert d.put("/cameras/cam0/controls", {"exposure_dynamic_framerate": 1}).status_code == 200
        n = len(writes())
        assert d.put("/cameras/cam0/config", mode(15)).status_code == 200
        time.sleep(1)
        d.wait_streaming("cam0")
        time.sleep(1)
        assert "exposure_dynamic_framerate=0" not in writes()[n:], writes()[n:]
    finally:
        d.stop()
    print("ok: camera defaults and quirks")


def http_api(binary):
    tmp = tempfile.mkdtemp(prefix="orion-rel-")
    calls = os.path.join(tmp, "calls")
    set_ip = script(os.path.join(tmp, "orion-set-ip"), f'''echo "$@" >> {calls}
case "$*" in
  current) cat {tmp}/mode ;;
  *"--host 200"*) echo "host must be 6..19" >&2; exit 2 ;;
esac
''')
    with open(tmp + "/mode", "w") as f:
        f.write("dhcp\n")
    runner = script(os.path.join(tmp, "runner"), f'cp "$2" {tmp}/state-at-start; echo "$1" > {tmp}/release; '
                    'sed -i \'s/"installing"/"succeeded"/\' "$2"\n')
    d = Daemon(binary, env={"ORION_UPDATE_RUNNER": runner, "ORION_SET_IP": set_ip})
    try:
        d.start()
        assert d.get("/cameras/cam0/focus").status_code == 404
        d.add_synthetic("cam0", "front", **MODE)
        d.wait_streaming("cam0")
        f = [d.get("/cameras/cam0/focus").json() for _ in range(3)]
        assert all(x["sharpness"] > 0 for x in f) and f[0]["seq"] < f[1]["seq"] < f[2]["seq"], f

        z = d.get("/system/logs.zip")
        assert z.status_code == 200, z.text
        zf = zipfile.ZipFile(io.BytesIO(z.content))
        logs = [n for n in zf.namelist() if n.endswith("oriond.log")]
        assert logs, zf.namelist()
        assert "oriond" in zf.read(logs[0]).decode()

        # Address
        assert d.get("/system/address").json()["mode"] == "dhcp"
        assert d.put("/settings", {"teamNumber": 1234}).status_code == 200
        body = {"mode": "static", "host": 12}
        assert d.put("/system/address", body).status_code in (400, 403)   # no header
        assert d.put("/system/address", {"mode": "static", "host": 200}, headers=HDR).status_code == 400
        assert d.put("/system/address", {"mode": "x"}, headers=HDR).status_code == 400
        r = d.put("/system/address", body, headers=HDR)
        assert r.status_code == 202, r.text
        wait_for(lambda: "1234 --host 12\n" in open(calls).read(), 5, what="orion-set-ip call")
        with open(tmp + "/mode", "w") as fh:
            fh.write("1234 12\n")
        a = d.get("/system/address").json()
        assert (a["mode"], a["team"], a["host"]) == ("static", 1234, 12), a

        # Update
        def archive(files, version="v9.9.9"):
            buf = io.BytesIO()
            with tarfile.open(fileobj=buf, mode="w:gz") as t:
                for name, (data, mode) in files.items():
                    ti = tarfile.TarInfo(f"orion-vision-{version}-linux-x/{name}")
                    ti.size, ti.mode = len(data), mode
                    t.addfile(ti, io.BytesIO(data))
            return buf.getvalue()

        with open(shutil.which("true"), "rb") as fh:
            exe = fh.read()
        good = {"install.sh": (b"#!/bin/bash\n", 0o755), "VERSION": (b"v9.9.9\n", 0o644), "bin/oriond": (exe, 0o755)}
        post = lambda data, h=HDR: d.post("/system/update", data=data, headers=dict(h, **{"Content-Type": "application/gzip"}))  # noqa: E731
        assert d.get("/system/update").json()["state"] == "idle"
        assert post(archive(good), {}).status_code in (400, 403)
        assert post(b"PK\x03\x04 not a tarball").status_code == 400
        assert post(b"\x1f\x8b broken").status_code == 400
        assert post(archive({k: v for k, v in good.items() if k != "VERSION"})).status_code == 400
        other = bytearray(exe)
        other[18:20] = (183 if exe[18] == 62 else 62).to_bytes(2, "little")
        r = post(archive(dict(good, **{"bin/oriond": (bytes(other), 0o755)})))
        assert r.status_code == 400 and "processor" in r.text, r.text
        assert d.get("/system/update").json()["state"] == "idle"
        assert not os.path.exists(tmp + "/release")
        r = post(archive(good))
        assert r.status_code == 202, r.text
        st = json.load(open(tmp + "/state-at-start"))
        assert st["state"] == "installing" and st["to"] == "v9.9.9", st
        assert os.path.exists(open(tmp + "/release").read().strip() + "/bin/oriond")
        u = d.get("/system/update").json()
        assert u["state"] == "succeeded" and u["to"] == "v9.9.9", u
        # A rolled-back update stays visible until it is dismissed.
        p = d.data_dir + "/updates/state.json"
        json.dump(dict(st, state="rolled_back", message="it did not start"), open(p, "w"))
        wait_for(lambda: any("v9.9.9" in w for w in warnings(d)), 10, what="update warning")
        assert d.delete("/system/update", headers=HDR).status_code in (200, 204)
        wait_for(lambda: not any("v9.9.9" in w for w in warnings(d)), 10, what="dismissed")
        # Files changed by hand, with values of the wrong type: ignored, and oriond keeps running.
        json.dump({"state": 5, "to": ["v9"], "message": {}}, open(p, "w"))
        rec = d.data_dir + "/recordings/2026-01-01_00-00-00"
        os.makedirs(rec)
        json.dump({"video": 1, "index": None, "label": [], "match": 2, "camera": {}, "frames": "many", "width": 640,
                   "complete": "yes", "startWallMs": "now"}, open(rec + "/cam0.json", "w"))
        r = d.get("/recordings")
        assert r.status_code == 200, r.text
        f = [x for x in r.json() if x["id"] == "2026-01-01_00-00-00"][0]["files"][0]
        assert (f["video"], f["frames"], f["width"], f["complete"]) == ("", 0, 640, False), f
        time.sleep(2.5)   # the warnings are read every second or so
        assert d.get("/system/update").json()["state"] == "idle" and d.proc.poll() is None
    finally:
        d.stop()
        shutil.rmtree(tmp)
    print("ok: focus, logs, address, update")


def nt_strings(binary):
    """Text from the network that is not valid UTF-8, and robot state that a new server does not have."""
    nt = NtServer()
    port = nt.port
    d = Daemon(binary, env={"ORION_DEVICE_ID": "aaaa"})
    try:
        d.start()
        assert d.put("/settings", {"ntServer": f"127.0.0.1:{port}"}).status_code == 200
        d.add_synthetic("cam0", "front", **MODE)
        d.wait_streaming("cam0")
        wait_for(lambda: d.status()["nt"]["connected"], 10, what="NT connected")

        # Another device's name is cut at 64 bytes, here in the middle of a character.
        name = nt.inst.getStringTopic("/orion/devices/bbbb/name").publish()
        beat = nt.inst.getIntegerTopic("/orion/devices/bbbb/heartbeat").publish()
        match = nt.inst.getStringTopic("/orion/robot/match").publish()
        name.set("x" + "\u00e9" * 40)
        n = iter(range(10**6))

        def seen():
            beat.set(next(n))
            return d.alive() and d.status()["otherDevices"]
        o = wait_for(seen, 10, what="other device in the status")
        assert o[0]["name"].startswith("x\u00e9"), o
        assert d.get("/system/logs.zip").status_code == 200
        r = d.put("/settings", {"ntServer": "r\u00f6bot"})
        assert r.status_code == 400 and r.json()["error"]["code"] == "invalid", (r.status_code, r.text)

        # The roboRIO restarts with other code: "enabled" of the old one must not stay.
        enabled = nt.inst.getBooleanTopic("/orion/robot/enabled").publish()
        enabled.set(True)
        busy = lambda: d.post("/system/update", data=b"junk", headers=HDR).status_code == 409  # noqa: E731
        wait_for(busy, 5, what="update refused while enabled")
        for p in (name, beat, match, enabled):
            p.close()
        nt.close()
        nt = None
        wait_for(lambda: not d.status()["nt"]["connected"], 10, what="NT disconnected")
        nt = NtServer(port)
        wait_for(lambda: d.status()["nt"]["connected"], 20, what="NT connected again")
        wait_for(lambda: not busy(), 5, what="robot state of the old server forgotten")
    finally:
        d.stop()
        if nt:
            nt.close()
    print("ok: text that is not UTF-8, robot state after a new NT server")


def early_stop(binary):
    """SIGTERM while the daemon is still starting."""
    d = Daemon(binary)
    try:
        for _ in range(5):
            d.start(wait=False)
            n = d.log_text().count("signal SIGTERM")
            wait_for(lambda: d.log_text().count("; data dir ") == n + 1, 15, 0.001, what="daemon starting")
            assert d.stop() == 0
    finally:
        if d.proc:
            d.kill9()
    print("ok: stopped while starting")


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--binary", required=True)
    ap.add_argument("--only", default="")
    a = ap.parse_args()
    errors = []

    def run(fn):
        try:
            fn(a.binary)
        except BaseException as e:  # noqa: BLE001
            import traceback
            traceback.print_exc()
            errors.append(f"{fn.__name__}: {e!r}")

    ts = [threading.Thread(target=run, args=(f,)) for f in (two_devices, uvc, http_api, nt_strings, early_stop) if a.only in f.__name__]
    for t in ts:
        t.start()
    for t in ts:
        t.join()
    if errors:
        sys.exit("FAILED\n" + "\n".join(errors))
    print("all passed")


if __name__ == "__main__":
    main()
