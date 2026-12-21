#!/usr/bin/env python3
"""install.sh, orion-update (update, health check, rollback) and orion-set-ip, in a temporary root
directory with a stand-in systemctl. The stand-in oriond is a small HTTP server; --binary also runs one
update with the real program."""
import argparse
import concurrent.futures
import json
import os
import shutil
import socket
import subprocess
import sys
import tempfile

HERE = os.path.dirname(os.path.abspath(__file__))
PKG = os.path.dirname(HERE)
SET_IP = PKG + "/image/files/usr/local/sbin/orion-set-ip"

SYSTEMCTL = r'''#!/bin/bash
# start/stop/enable run the oriond of the test root in the background, restarted like Restart=always
echo "$*" >> "$ORION_ROOT/systemctl.log"
P="$ORION_ROOT/run.pid"
stop() { [ -f "$P" ] && { pkill -KILL -P "$(cat "$P")"; kill -KILL "$(cat "$P")"; rm -f "$P"; }; pkill -KILL -f "^[^ ]* $ORION_ROOT/opt/orion/bin/oriond"; pkill -KILL -f "^$ORION_ROOT/opt/orion/bin/oriond"; true; }
case "$1" in
  stop) stop ;;
  start|enable) stop
    setsid bash -c 'while :; do "$ORION_ROOT/opt/orion/bin/oriond" --data-dir "$ORION_ROOT/var/lib/orion" --http-port "$ORION_HTTP_PORT" --bind 127.0.0.1 & echo $! > "$ORION_ROOT/main.pid"; wait; sleep 0.2; done' > "$ORION_ROOT/oriond.log" 2>&1 &
    echo $! > "$P" ;;
  show) cat "$ORION_ROOT/main.pid" ;;
esac
exit 0
'''

ORIOND = r'''#!/usr/bin/env python3
import http.server, json, os, sys, threading, time
V, KIND = "@V@", "@KIND@"
# Like oriond: sorted keys, so the other coprocessor's version comes before this one's.
STATUS = {"cameras": [{"id": "cam0", "name": "a \"version\": \"9.9.9\" }]"}],
          "otherDevices": [{"id": "b", "name": "b", "version": "0.0.1"}],
          "system": {"version": "0.0.2"}, "version": V, "warnings": [{"version": "0.0.3"}]}
if "--version" in sys.argv:
    if KIND == "broken": sys.exit(1)
    print("oriond", V, "(test)"); sys.exit(0)
if KIND == "nostart": sys.exit(1)
if KIND == "crash": threading.Timer(1.2, lambda: os._exit(1)).start()
class H(http.server.BaseHTTPRequestHandler):
    def do_GET(self):
        self.send_response(200); self.end_headers()
        self.wfile.write(json.dumps(STATUS).encode())
class S(http.server.HTTPServer): allow_reuse_address = True
S(("127.0.0.1", int(sys.argv[sys.argv.index("--http-port") + 1])), H).serve_forever()
'''


def check(ok, what):
    if not ok:
        raise AssertionError(what)


class Root:
    def __init__(self):
        self.r = tempfile.mkdtemp(prefix="orion-pkg-")
        with socket.socket() as s:
            s.bind(("127.0.0.1", 0))
            port = s.getsockname()[1]
        os.makedirs(self.r + "/fakebin")
        self.write("fakebin/systemctl", SYSTEMCTL, 0o755)
        self.env = dict(os.environ, ORION_ROOT=self.r, ORION_HTTP_PORT=str(port), ORION_UPDATE_WAIT_S="6",
                        ORION_UPDATE_STABLE_S="3", PATH=self.r + "/fakebin:" + os.environ["PATH"],
                        ORION_FETCH_RKNN_RUNTIME="0")
        self.state = self.r + "/state.json"

    def write(self, rel, text, mode=0o644):
        p = os.path.join(self.r, rel)
        os.makedirs(os.path.dirname(p), exist_ok=True)
        with open(p, "w") as f:
            f.write(text)
        os.chmod(p, mode)
        return p

    def read(self, rel):
        with open(os.path.join(self.r, rel)) as f:
            return f.read()

    def release(self, version, kind="ok", binary=None):
        d = f"rel-{version}"
        if binary:
            os.makedirs(f"{self.r}/{d}/bin")
            shutil.copy(binary, f"{self.r}/{d}/bin/oriond")
        else:
            self.write(d + "/bin/oriond", ORIOND.replace("@V@", version).replace("@KIND@", kind), 0o755)
        self.write(d + "/VERSION", version + "\n")
        self.write(d + "/share/note.txt", version)
        self.write(d + "/orion.service", f"# {version}\n")
        for f in (PKG + "/install.sh", PKG + "/orion-update", PKG + "/fetch-rknn-runtime.sh", SET_IP):
            shutil.copy(f, f"{self.r}/{d}/")
        return f"{self.r}/{d}"

    def run(self, *cmd, **env):
        # ffmpeg is "installed" here: a test must never reach for apt.
        self.write("fakebin/ffmpeg", "#!/bin/sh\n", 0o755)
        p = subprocess.run(cmd, env=dict(self.env, **env), stdout=subprocess.PIPE, stderr=subprocess.STDOUT, text=True, timeout=90)
        return p.returncode, p.stdout

    def update(self, rel):
        rc, out = self.run("bash", PKG + "/orion-update", "install", rel, self.state)
        return rc, json.load(open(self.state)), out

    def close(self):
        self.run("systemctl", "stop", "orion")
        shutil.rmtree(self.r)


def with_v1(fn):
    def go():
        t = Root()
        try:
            rc, out = t.run("bash", t.release("v1.0") + "/install.sh")
            check(rc == 0, out)
            t.write("var/lib/orion/config.json", "{}")
            fn(t)
        finally:
            t.close()
    go.__name__ = fn.__name__
    return go


@with_v1
def update_ok(t):
    check(t.read("opt/orion/share/orion-update"), "orion-update installed")
    check(not os.path.exists(t.r + "/usr/local/sbin/orion-set-ip"), "orion-set-ip only on the image")
    t.write("usr/local/sbin/orion-set-ip", "old", 0o755)
    rc, st, out = t.update(t.release("v1.1"))
    check(rc == 0 and st["state"] == "succeeded" and st["from"] == "v1.0" and st["to"] == "v1.1", (st, out))
    check(t.read("opt/orion/share/note.txt") == "v1.1" and t.read("etc/systemd/system/orion.service") == "# v1.1\n", "files")
    check("netplan" in t.read("usr/local/sbin/orion-set-ip"), "orion-set-ip refreshed")
    check(not [f for f in os.listdir(t.r + "/opt/orion/bin") if f.endswith(".new")], "no leftovers")
    # By hand, back to the version before.
    rc, out = t.run("bash", PKG + "/orion-update", "rollback", t.state)
    check(rc == 0 and "v1.0" in t.read("opt/orion/bin/oriond"), out)
    check(t.read("etc/systemd/system/orion.service") == "# v1.0\n", "old service file")
    rc, out = t.run("bash", PKG + "/orion-update", "rollback", t.state)
    check(rc == 1 and json.load(open(t.state))["state"] == "failed" and "v1.0" in t.read("opt/orion/bin/oriond"), out)


def rolled_back(kind, why):
    @with_v1
    def go(t):
        rc, st, out = t.update(t.release("v1.1", kind))
        check(rc == 1 and st["state"] == "rolled_back" and why in st["message"], (st, out))
        check("v1.0" in t.read("opt/orion/bin/oriond") and t.read("etc/systemd/system/orion.service") == "# v1.0\n", out)
        check(t.read("var/lib/orion/config.json") == "{}", "settings kept")
    go.__name__ = "rolled_back_" + kind
    return go


@with_v1
def install_fails(t):
    rel = t.release("v1.1")
    with open(rel + "/install.sh", "a") as f:
        f.write("\n")
    s = open(rel + "/install.sh").read().replace("systemctl daemon-reload", 'echo "say \\"disk full\\""; exit 7')
    open(rel + "/install.sh", "w").write(s)
    rc, st, out = t.update(rel)
    check(rc == 1 and st["state"] == "rolled_back" and "disk full" in st["message"], (st, out))
    check("v1.0" in t.read("opt/orion/bin/oriond"), "old version back")


@with_v1
def does_not_run(t):
    n = t.read("systemctl.log")
    rc, st, out = t.update(t.release("v1.1", "broken"))
    check(rc == 1 and st["state"] == "failed" and "nothing was changed" in st["message"], (st, out))
    check(t.read("systemctl.log") == n, "service not touched")
    rc, out = t.run("bash", t.r + "/rel-v1.1/install.sh")
    check(rc == 1 and t.read("systemctl.log") == n, "install.sh refuses before stopping the service")


def real_binary(binary):
    @with_v1
    def go(t):
        rc, out = t.run(binary, "--version")
        version = out.split()[1]
        rc, st, out = t.update(t.release("v9", binary=binary))
        check(rc == 0 and st["state"] == "succeeded" and st["to"] == version, (st, out))
    go.__name__ = "real_oriond"
    return go


def set_ip():
    d = tempfile.mkdtemp(prefix="orion-ip-")
    f = d + "/50-orion.yaml"

    def run(*a):
        p = subprocess.run(["bash", SET_IP, *a], env=dict(os.environ, ORION_NETPLAN_FILE=f), capture_output=True, text=True)
        return p.returncode, p.stdout, p.stderr

    def current(text):
        with open(f, "w") as h:
            h.write(text)
        return run("current")[1].strip()
    try:
        check(run("current")[1] == "custom\n", "no file")
        for team, host, addr, gw in (("1234", "", "10.12.34.11", "10.12.34.4"), ("254", "12", "10.2.54.12", "10.2.54.4"),
                                     ("9", "06", "10.0.9.6", "10.0.9.4"), ("10208", "19", "10.102.8.19", "10.102.8.4")):
            rc, out, err = run(team, *(["--host", host] if host else []), "--dry-run")
            check(rc == 0 and f"addresses: [ {addr}/24 ]" in out and f"via: {gw}\n" in out, out + err)
            check(current(out) == f"{team} {addr.split('.')[3]}", current(out))
            check(current(out.replace(gw + "\n", gw[:-1] + "1\n")) == f"{team} {addr.split('.')[3]}", "written before the gateway fix")
        check(current(run("dhcp", "--dry-run")[1]) == "dhcp", "dhcp")
        check(current("network:\n  version: 2\n") == "custom", "custom")
        for bad in (["1234", "--host", "5"], ["1234", "--host", "20"], ["1234", "--host", "x"], ["0"], ["25600"], ["12a"], []):
            check(run(*bad, "--dry-run")[0] == 2, bad)
        check("orion-set-ip current" in run("--help")[1] and "--match" in run("--help")[1], "help text")
    finally:
        shutil.rmtree(d)


def main():
    ap = argparse.ArgumentParser()
    ap.add_argument("--binary", help="also run an update with this oriond")
    a = ap.parse_args()
    tests = [set_ip, update_ok, rolled_back("nostart", "did not start"), rolled_back("crash", "keep running"),
             install_fails, does_not_run]
    if a.binary:
        tests.append(real_binary(os.path.abspath(a.binary)))
    failed = 0
    with concurrent.futures.ThreadPoolExecutor(4) as ex:
        for t, f in [(t, ex.submit(t)) for t in tests]:
            try:
                f.result()
                print("ok  ", t.__name__)
            except Exception as e:  # noqa: BLE001
                failed += 1
                print("FAIL", t.__name__, e)
    sys.exit(1 if failed else 0)


if __name__ == "__main__":
    main()
