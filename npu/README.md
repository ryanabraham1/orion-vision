# orion-npu

The worker process `oriond` starts to run an object-detection model on the RK3588's NPU. See
`docs/OBJECT_DETECTION.md` for the feature; this is the piece that talks to Rockchip's runtime.

**Why a separate program.** `oriond` is a static musl binary. Rockchip's runtime `librknnrt.so`
is a closed-source glibc shared library, which a static musl program cannot load. `orion-npu` is
a small C program linked against glibc that loads the library with `dlopen`, and `oriond` talks to
it. It also keeps a crash or a hang inside the vendor library out of `oriond`.

**How they talk.** `oriond` starts one worker per model instance (one per NPU core) with two
inherited file descriptors: a `SOCK_SEQPACKET` socket (fd 3) for fixed-size request / reply
messages and a memfd (fd 4) both sides map. The input image is written at offset 0 of the shared
memory; the output tensors are written by the runtime straight into it from 8 MiB on, so an
inference copies nothing through the socket. The messages are in `include/orion/npu_protocol.h`:
`HELLO`, `LOAD` (model path, core mask → input size and the output tensors' shapes, types,
quantization and offsets), `RUN`, `QUIT`.

The worker asks the kernel to kill it when the thread that started it ends
(`PR_SET_PDEATHSIG`), so it cannot outlive `oriond`. `oriond` kills a worker that does not answer
in time and starts a new one.

## Building

Part of the top-level host build (`ORION_BUILD_NPU`, on by default). For the Orange Pi it is
built on its own, for glibc (`scripts/package.sh` does this):

```
. scripts/env.sh
ORION_ZIG_TARGET=aarch64-linux-gnu.2.31 cmake -S npu -B build/npu-arm64 -G Ninja \
  -DCMAKE_TOOLCHAIN_FILE=$PWD/cmake/aarch64-zig.cmake
ORION_ZIG_TARGET=aarch64-linux-gnu.2.31 cmake --build build/npu-arm64
```

## Tests

* `tests/mock_rknnrt.c` → `libmockrknnrt.so`: a stand-in for the runtime with the same C
  interface. It "detects" the boxes a small text model file lists (or the bright region of the
  input), in the YOLOv5 or YOLOv8 output layout, quantized or float, and can be told to fail, crash
  or hang on a given call. Its file format is at the top of the source.
* `tests/worker_test.py` (CTest `npu.worker`): drives the worker over the real protocol against
  the mock: load and run in both layouts (quantized and float), the tensor contents, an input that
  depends on the shared memory, wrong sizes and bad model files, a failed inference, a runtime
  that refuses caller-provided buffers, a crash, a missing or wrong library, and exit when
  `oriond`'s end of the socket closes.
  With `--runner "qemu-aarch64 -L <sysroot>"` it runs the arm64 build; with `--real-model` it
  probes a real `librknnrt.so`.
* `tests/abi_check.c`: static assertions that `src/rknn_abi.h` matches Rockchip's `rknn_api.h`
  (sizes and offsets of every struct used). Built only with
  `-DORION_RKNN_API_HEADER=/path/to/rknn_api.h`; the header is not in this repository.

None of this runs a model on a real NPU: there is none on the development machine.
