#!/usr/bin/env python3
"""Drives orion-npu over its real protocol (socket pair on fd 3, memfd on fd 4), the way oriond does.

    worker_test.py --worker build/npu-host/orion-npu --lib build/npu-host/libmockrknnrt.so
    worker_test.py --worker ... --lib /path/librknnrt.so --real-model model.rknn [--runner "qemu-aarch64 -L sysroot"]

With the mock runtime it checks the whole protocol (hello, load, run, output tensors, error paths,
a crash, the copy fallback). With --real-model it only checks how far a real runtime gets: on a
machine without an NPU the expected result is a clean "NPU device unavailable"-style LOAD error,
which still proves that the library loads and every symbol and struct we use is accepted.
"""
import argparse
import mmap
import os
import shlex
import socket
import struct
import subprocess
import sys
import tempfile

MAGIC, VERSION = 0x55504E4F, 1
SHM_BYTES, INPUT_OFFSET = 48 << 20, 0
OP_HELLO, OP_LOAD, OP_RUN, OP_QUIT = 1, 2, 3, 4
MAX_OUT, MAX_DIMS = 16, 8
TENSOR = struct.Struct("<I8IIIiiiifIIi64s")
REQUEST = struct.Struct("<IIIIII2I1024s")
REPLY_HEAD = struct.Struct("<IIIIiiII")
REPLY_BYTES = 32 + TENSOR.size * (1 + MAX_OUT) + 64 + 64 + 256 + 256
assert TENSOR.size == 4 + 4 * MAX_DIMS + 40 + 64 and REQUEST.size == 32 + 1024


def cstr(b):
    return b.split(b"\0", 1)[0].decode(errors="replace")


def parse_tensor(raw):
    f = TENSOR.unpack(raw)
    return {"dims": list(f[1:1 + f[0]]), "n_elems": f[9], "size": f[10], "fmt": f[11], "type": f[12], "qnt": f[13],
            "zp": f[14], "scale": f[15], "offset": f[16], "bytes": f[17], "out_type": f[18], "name": cstr(f[19])}


def parse_reply(raw):
    assert len(raw) == REPLY_BYTES, f"reply is {len(raw)} bytes, expected {REPLY_BYTES}"
    magic, version, op, seq, status, code, infer_us, n_out = REPLY_HEAD.unpack_from(raw, 0)
    assert magic == MAGIC and version == VERSION
    off = REPLY_HEAD.size
    tensors = [parse_tensor(raw[off + i * TENSOR.size: off + (i + 1) * TENSOR.size]) for i in range(1 + MAX_OUT)]
    off += TENSOR.size * (1 + MAX_OUT)
    return {"op": op, "seq": seq, "status": status, "code": code, "infer_us": infer_us, "n_outputs": n_out,
            "input": tensors[0], "outputs": tensors[1:1 + n_out], "api": cstr(raw[off:off + 64]),
            "drv": cstr(raw[off + 64:off + 128]), "library": cstr(raw[off + 128:off + 384]),
            "error": cstr(raw[off + 384:off + 640])}


class Worker:
    def __init__(self, worker, lib, runner=(), env=None):
        self.sock, child = socket.socketpair(socket.AF_UNIX, socket.SOCK_SEQPACKET)
        self.memfd = os.memfd_create("orion-npu-test")
        os.ftruncate(self.memfd, SHM_BYTES)
        self.shm = mmap.mmap(self.memfd, SHM_BYTES)
        child_fd, memfd = child.fileno(), self.memfd

        def setup():
            os.dup2(child_fd, 100)
            os.dup2(memfd, 101)
            os.dup2(100, 3)
            os.dup2(101, 4)
            os.close(100)
            os.close(101)

        self.proc = subprocess.Popen([*runner, worker, "--lib", lib], preexec_fn=setup, pass_fds=(3, 4), close_fds=True,
                                     stdin=subprocess.DEVNULL, env=env)
        child.close()
        self.sock.settimeout(20)
        self.seq = 0
        self.hello = parse_reply(self.sock.recv(REPLY_BYTES + 16))

    def call(self, op, path="", core_mask=0, input_bytes=0):
        self.seq += 1
        self.sock.send(REQUEST.pack(MAGIC, VERSION, op, self.seq, core_mask, input_bytes, 0, 0, path.encode()))
        r = parse_reply(self.sock.recv(REPLY_BYTES + 16))
        assert r["seq"] == self.seq and r["op"] == op
        return r

    def close(self):
        try:
            self.sock.send(REQUEST.pack(MAGIC, VERSION, OP_QUIT, 0, 0, 0, 0, 0, b""))
        except OSError:
            pass
        self.sock.close()
        try:
            return self.proc.wait(timeout=10)
        except subprocess.TimeoutExpired:
            self.proc.kill()
            return self.proc.wait()


def write_model(d, name, text):
    p = os.path.join(d, name)
    with open(p, "w") as f:
        f.write("MOCKRKNN 1\n" + text)
    return p


def tensor_i8(w, t):
    return memoryview(w.shm)[t["offset"]:t["offset"] + t["bytes"]].cast("b")


def mock_suite(args):
    d = tempfile.mkdtemp(prefix="orion-npu-test-")
    log = os.path.join(d, "mock.log")
    env = dict(os.environ, ORION_MOCK_NPU_LOG=log)
    runner = shlex.split(args.runner)

    # 1. hello + load + run, YOLOv8 layout with score-sum tensors (9 outputs), int8.
    w = Worker(args.worker, args.lib, runner, env)
    assert w.hello["op"] == OP_HELLO and w.hello["status"] == 0, w.hello
    assert w.hello["library"] == args.lib
    m = write_model(d, "v8.rknn", "layout yolov8\ninput 640 640 3\nclasses 2\nbox 1 96 160 160 224 0.9\n")
    r = w.call(OP_LOAD, m, core_mask=2)
    assert r["status"] == 0, r
    assert r["n_outputs"] == 9 and r["input"]["dims"] == [1, 640, 640, 3] and r["input"]["size"] == 640 * 640 * 3
    assert [t["dims"] for t in r["outputs"][:3]] == [[1, 64, 80, 80], [1, 2, 80, 80], [1, 1, 80, 80]]
    assert all(t["out_type"] == 2 and t["bytes"] == t["n_elems"] for t in r["outputs"])
    assert "mock" in r["api"] and "mock" in r["drv"]
    assert f"core_mask pid={w.proc.pid} mask=2" in open(log).read() or runner
    w.shm[0:640 * 640 * 3] = bytes(640 * 640 * 3)
    run = w.call(OP_RUN, input_bytes=640 * 640 * 3)
    assert run["status"] == 0, run
    # The box centre (128, 192) is in stride-8 cell (row 24, col 16); class 1 scores 0.9 there.
    score = tensor_i8(w, r["outputs"][1])
    cell = (1 * 80 + 24) * 80 + 16
    t = r["outputs"][1]
    assert abs((score[cell] - t["zp"]) * t["scale"] - 0.9) < 0.01, score[cell]
    assert sum(1 for v in score if v != t["zp"]) == 1
    # wrong input size is refused without killing the worker
    bad = w.call(OP_RUN, input_bytes=100)
    assert bad["status"] == 5 and "bytes" in bad["error"], bad
    # a new LOAD replaces the model: YOLOv5 layout
    m5 = write_model(d, "v5.rknn", "layout yolov5\ninput 320 320 3\nclasses 3\nbox 2 100 100 160 180 0.8\n")
    r5 = w.call(OP_LOAD, m5)
    assert r5["status"] == 0 and r5["n_outputs"] == 3, r5
    assert [t["dims"] for t in r5["outputs"]] == [[1, 24, 40, 40], [1, 24, 20, 20], [1, 24, 10, 10]]
    assert w.call(OP_RUN, input_bytes=320 * 320 * 3)["status"] == 0
    # missing / invalid model files
    e = w.call(OP_LOAD, os.path.join(d, "missing.rknn"))
    assert e["status"] == 2 and "cannot open" in e["error"], e
    junk = os.path.join(d, "junk.rknn")
    open(junk, "w").write("not a model")
    e = w.call(OP_LOAD, junk)
    assert e["status"] == 2 and e["code"] == -6 and "invalid model" in e["error"], e
    assert w.call(OP_RUN, input_bytes=1)["status"] == 5   # nothing loaded any more
    assert w.close() == 0

    # 2. float model with 6 outputs; outputs arrive as float32.
    w = Worker(args.worker, args.lib, runner, env)
    mf = write_model(d, "f.rknn", "layout yolov8\ninput 640 480 3\nclasses 1\nscore_sum 0\nquant 0\nbox 0 300 200 340 240 0.7\n")
    r = w.call(OP_LOAD, mf)
    assert r["status"] == 0 and r["n_outputs"] == 6, r
    assert r["input"]["dims"] == [1, 480, 640, 3]
    assert all(t["out_type"] == 0 and t["bytes"] == 4 * t["n_elems"] for t in r["outputs"])
    assert w.call(OP_RUN, input_bytes=640 * 480 * 3)["status"] == 0
    sc = memoryview(w.shm)[r["outputs"][1]["offset"]:r["outputs"][1]["offset"] + r["outputs"][1]["bytes"]].cast("f")
    assert abs(max(sc) - 0.7) < 1e-6
    assert w.close() == 0

    # 3. "bright" mode: the output depends on the pixels written to the shared memory.
    w = Worker(args.worker, args.lib, runner, env)
    mb = write_model(d, "b.rknn", "layout yolov8\ninput 320 320 3\nclasses 1\nmode bright\n")
    r = w.call(OP_LOAD, mb)
    img = bytearray(320 * 320 * 3)
    for y in range(96, 160):
        for x in range(64, 192):
            img[(y * 320 + x) * 3] = 255
    w.shm[0:len(img)] = bytes(img)
    assert w.call(OP_RUN, input_bytes=len(img))["status"] == 0
    score = tensor_i8(w, r["outputs"][1])
    hits = [i for i, v in enumerate(score) if v != r["outputs"][1]["zp"]]
    assert hits == [16 * 40 + 16], hits   # centre (128, 128) -> stride 8 cell (16, 16) of a 40x40 grid
    w.shm[0:len(img)] = bytes(len(img))
    assert w.call(OP_RUN, input_bytes=len(img))["status"] == 0
    assert all(v == r["outputs"][1]["zp"] for v in tensor_i8(w, r["outputs"][1]))
    assert w.close() == 0

    # 4. a failed inference is reported and the next one works; refused caller buffers fall back to copying.
    w = Worker(args.worker, args.lib, runner, env)
    mx = write_model(d, "x.rknn", "layout yolov8\ninput 320 320 3\nclasses 1\nfail_run_at 2\nreject_prealloc 1\nbox 0 100 100 140 140 0.9\n")
    r = w.call(OP_LOAD, mx)
    n = 320 * 320 * 3
    assert w.call(OP_RUN, input_bytes=n)["status"] == 0
    assert max(tensor_i8(w, r["outputs"][1])) > 0
    f = w.call(OP_RUN, input_bytes=n)
    assert f["status"] == 4 and f["code"] == -1, f
    assert w.call(OP_RUN, input_bytes=n)["status"] == 0
    assert w.close() == 0

    # 5. the runtime crashing kills only the worker: the socket closes.
    w = Worker(args.worker, args.lib, runner, env)
    mc = write_model(d, "c.rknn", "layout yolov8\ninput 320 320 3\nclasses 1\ncrash_at 1\n")
    assert w.call(OP_LOAD, mc)["status"] == 0
    w.sock.send(REQUEST.pack(MAGIC, VERSION, OP_RUN, 99, 0, n, 0, 0, b""))
    assert w.sock.recv(REPLY_BYTES + 16) == b""
    assert w.proc.wait(timeout=10) != 0
    w.sock.close()

    # 6. a library that is missing, or is not an RKNN runtime, is reported in the hello.
    w = Worker(args.worker, os.path.join(d, "nope.so"), runner, env)
    assert w.hello["status"] == 1 and "cannot load" in w.hello["error"], w.hello
    assert w.proc.wait(timeout=10) == 5
    w.sock.close()
    if not runner:
        libc = next((p for p in ("/lib/x86_64-linux-gnu/libm.so.6", "/lib/aarch64-linux-gnu/libm.so.6", "/usr/lib/libm.so.6")
                     if os.path.exists(p)), None)
        if libc:
            w = Worker(args.worker, libc, runner, env)
            assert w.hello["status"] == 1 and "rknn_init" in w.hello["error"], w.hello
            w.proc.wait(timeout=10)
            w.sock.close()

    # 7. the worker exits when oriond's end of the socket goes away.
    w = Worker(args.worker, args.lib, runner, env)
    w.sock.close()
    assert w.proc.wait(timeout=10) == 0
    print("orion-npu worker: all mock-runtime checks passed")


def real_probe(args):
    w = Worker(args.worker, args.lib, shlex.split(args.runner))
    print("hello:", {k: w.hello[k] for k in ("status", "library", "error")})
    if w.hello["status"] != 0:
        return 1
    r = w.call(OP_LOAD, args.real_model, core_mask=1)
    print("load:", {k: r[k] for k in ("status", "code", "error", "api", "drv", "n_outputs")})
    if r["status"] == 0:
        print("input:", r["input"])
        for t in r["outputs"]:
            print("output:", t)
        n = r["input"]["size"]
        w.shm[0:n] = bytes([114]) * n
        run = w.call(OP_RUN, input_bytes=n)
        print("run:", {k: run[k] for k in ("status", "code", "error", "infer_us")})
    print("worker exit code:", w.close())
    return 0


if __name__ == "__main__":
    ap = argparse.ArgumentParser()
    ap.add_argument("--worker", required=True)
    ap.add_argument("--lib", required=True)
    ap.add_argument("--runner", default="", help='prefix command, e.g. "qemu-aarch64 -L /path/sysroot"')
    ap.add_argument("--real-model", help="probe a real runtime with this .rknn file instead of running the mock suite")
    a = ap.parse_args()
    sys.exit(real_probe(a) if a.real_model else mock_suite(a))
