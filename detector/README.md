# Orion detector

AprilTag 36h11 detector library for Orion Vision: a fast, allocation-free, multi-threaded
re-implementation of the upstream AprilTag 3 pipeline at **full resolution (decimate 1,
refine_edges on)**, plus a sub-pixel corner refinement stage, with unmodified upstream AprilTag
3.4.5 built alongside as the accuracy oracle ("reference" backend).

* Public API: `include/orion/detector.h` (the contract with the daemon). One `Detector` per
  camera; `detect()` performs no heap allocation after warm-up; per-stage timings and a `capped`
  flag for adversarial input are reported in `last_timings()`.
* Backends: `fast` (default) and `reference`. `ORION_DETECTOR_BACKEND=reference` switches at
  run time.
* SIMD: NEON (aarch64 / Cortex-A76), AVX2 (x86-64 host, runtime-dispatched) and scalar kernels,
  bit-exact with each other (`tests/test_kernels.cpp`). `ORION_DETECTOR_SIMD=scalar` forces
  the scalar kernels.
* No OpenCV, no GPL code. See `THIRD_PARTY.md`.

Design, measurements and the A76 estimate: [`docs/DESIGN.md`](docs/DESIGN.md).
What we took (and did not take) from NAPA, MLTag and PhotonVision:
[`docs/PRIOR_ART.md`](docs/PRIOR_ART.md).

* Experimental `DetectorConfig::pattern_fit` (default off): a second fast path that finds more tags,
  places corners more accurately and takes about a quarter of the time; `docs/DESIGN.md` §11.

## Layout

| Path | What |
|---|---|
| `include/orion/` | public headers |
| `src/detector.cpp`, `src/reference_backend.cpp` | API front end, upstream wrapper |
| `src/fast/` | fast backend: threshold/CCL (`threshold.cpp`), boundary points (`segment.cpp`), quad fit, refine+decode, sub-pixel (`subpixel.cpp`), pattern-fit path (`dark_quads.cpp`, `pattern_fit.cpp`), SIMD kernels, thread pool |
| `third_party/apriltag/` | upstream AprilTag 3.4.5 subset, unmodified (BSD-2) |
| `tools/synth/` | synthetic renderer with exact ground truth (tags, clutter, blur, noise, gamma, JPEG, lens distortion) |
| `tools/eval/` | `orion-dataset`, `orion-eval` (accuracy gate) |
| `tools/bench/` | `orion-bench` (latency per stage, ships in the Pi package) |
| `tests/` | unit tests (`ctest -L unit`) and the robustness suite (`ctest -L robustness`) |

## Build and test

```sh
. scripts/env.sh                       # zig + qemu on PATH (same shell as the commands below)

# host (x86-64, AVX2)
cmake -S detector -B build/detector-host -G Ninja
cmake --build build/detector-host
(cd build/detector-host && ctest -L unit && ctest -L robustness)

# arm64 (Cortex-A76) cross build, tests run under qemu-aarch64
cmake -S detector -B build/detector-arm64 -G Ninja -DCMAKE_TOOLCHAIN_FILE=$PWD/cmake/aarch64-zig.cmake
cmake --build build/detector-arm64
(cd build/detector-arm64 && ctest -L unit)

# sanitizers (robustness iterations scaled down; the logic is identical)
cmake -S detector -B build/detector-asan -G Ninja -DORION_DETECTOR_SANITIZE=ON -DORION_DETECTOR_ROBUST_SCALE=0.1
cmake -S detector -B build/detector-tsan -G Ninja -DORION_DETECTOR_TSAN=ON -DORION_DETECTOR_ROBUST_SCALE=0.1
```

(Point `-Dlibjpeg-turbo_DIR=` at `.deps/host/lib/cmake/libjpeg-turbo` if CMake does not find it;
without it the synthetic JPEG degradation is disabled.)

## Accuracy gate and benchmark

```sh
build/detector-host/tools/orion-dataset --out build/detector-host/dataset   # 2000 frames / 8317 tags, once (regenerated if the renderer version changes)
build/detector-host/tools/orion-eval --dataset build/detector-host/dataset --gate --jobs 4
build/detector-host/tools/orion-bench --scene typical --threads 1     # also: clutter, far, empty; --threads 2
build/detector-host/tools/orion-bench --scene clutter --threads 2 --pin 4,5   # on the Orange Pi 5 (A76 = CPUs 4-7)
```

The gate fails (non-zero exit) if the fast backend is worse than the reference in any bucket
(lens, scenario, tag size, tilt): recall −0.2 % absolute, any extra false positive or wrong id,
or corner RMSE +0.01 px.

## Temporal tracking (`orion/tracking.h`, optional)

`TrackingDetector` runs the exact pipeline only inside windows predicted from the previous
frames, plus one rotating band of the frame, under a hard per-frame work bound; see
`docs/DESIGN.md` §10 for what is and is not lossless.

```sh
# tracking vs per-frame full detection on synthetic motion sequences (ground truth = full frame):
build/detector-host/tools/orion-eval --sequence --seq-count 4 --jobs 6 --gate   # fails on a lost / non-identical tag
build/detector-host/tools/orion-eval --sequence --seq-size 1280x720 --t bands=8,overlap=96
# latency off vs on per tracking mode (p50/p95/p99/max):
build/detector-host/tools/orion-bench --tracking --scene clutter --motion mixed --threads 2 --pin 4,5
```

`ctest -R test_tracking`: window identity vs full frame, never-lose over random sequences (default
and strict policy), fallback triggers, determinism (1 vs 2 threads), zero allocation.

## Robustness suite (`ctest -L robustness`)

| Test | Covers |
|---|---|
| `test_robust_differential` | fast vs reference over 2000 random scenes (rendered identically on every platform): false positives / wrong ids (zero tolerance), per-tag corner error, tag-set divergence; seed printed and frame dumped on failure |
| `test_robust_damaged` | truncated and half-updated frames, JPEG q5-30, banding, saturated / black / white / under-exposed frames, rolling brightness, hot pixels, extreme noise, row glitches, stuck columns |
| `test_robust_adversarial` | 1600x1304 checkerboards, binary noise, thousands of tiny quads, a 1248-tag wall, hatching, 20k random rectangles: time bound, bounded heap, zero allocation on repeat, `capped` reported |
| `test_robust_api` | odd sizes, unaligned pointers, stride > width, guard pages (0 bytes of slack for fast, 64 for reference), size and config changes between frames |
| `test_robust_determinism` | bit-identical results across runs, frame order, 1-8 threads, SIMD vs scalar |
| `test_robust_soak` | 100k mixed frames: zero allocations, no result drift, no latency drift |

Platform independence (`ctest -L unit`): `test_xarch_consistency` hashes the pixels and both
backends' detections on 22 fixed frames and compares them with `tests/xarch_golden.inc`; the same
table must pass on x86-64 and aarch64 and with any compiler (regenerate with
`test_xarch_consistency --print` only for an intended change of results). `test_detmath` checks
the portable maths against libm.

Environment: `ORION_ROBUST_SCALE` (iteration scale), `ORION_ROBUST_TIME_FACTOR` (wall-clock
bound multiplier for sanitizer / qemu builds), `ORION_ROBUST_DUMP` (where failing frames go),
`ORION_SOAK_FRAMES`. Every test also takes `seed [count]` on its command line to reproduce a
failure.
