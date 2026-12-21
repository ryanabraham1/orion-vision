# Orion vs NAPA head-to-head

Runs Orion's detector and [NAPA](https://github.com/zwatx/NAPA) on the same PGM frames, on the same
pinned cores, with the same timing code, and scores both against the synthetic ground truth with the
same matcher. Results and the verdict are in [`docs/FUTURE_STRATEGIES.md`](../../../docs/FUTURE_STRATEGIES.md).

```
. scripts/env.sh
ninja -C build/orion-host orion-pgm-runner orion-bench orion-dataset
detector/tools/napa_compare/run_compare.sh            # fetches + builds NAPA on first use
```

Output: `build/napa/compare.log` (tables), `build/napa/results/*.json|dets|times`.

## Licence

NAPA is GPL-3.0-only. **No NAPA code is in this repository.** `fetch_napa.sh` clones it at a pinned
commit (v0.6.2) into `build/napa/src` and builds it there; the NAPA variant of `runner.cpp`
(`build/napa/napa-pgm-runner`) links it and is therefore GPL as a combined work. It is a local
measurement tool: never installed, packaged or shipped. The Orion variant (`orion-pgm-runner`, a CMake
target) contains no NAPA code.

## Method

- **Frames** (PGM, identical pixels for both): `orion-bench --export` renders the bench scenes at
  1600x1304 (the Orange Pi camera resolution): `typical`, `clutter`, `far`, `noisy` (dark, grainy,
  MJPEG-compressed, tuned to the real cam1 profile: ~1200 clusters/frame and a threshold / segment /
  quad-fit split close to the measured 23 / 36 / 37 %), 100 frames each, seed 42; plus the first 600
  frames of the accuracy dataset (`orion-dataset --seed 1`, 1600x1200/1304, all scenarios and lenses).
- **Timing**: `runner.cpp`, both detectors. All frames in memory, the thread's CPU mask set to the
  chosen cores before the detector exists (its worker threads inherit it), one untimed warm-up pass,
  then 5 timed passes (2 on the dataset); `steady_clock` around the detect call only. 1 thread on CPU
  4, 2 threads on CPUs 4,5 (two physical cores, not SMT siblings).
- **Configs**:
  - `orion-main`: origin/main daemon defaults (decimate 1.0, min_white_black_diff 5).
  - `orion-branch`: this branch as first pushed (decimate 1.5, min_white_black_diff 25).
  - `orion-d1w25`: decimate 1.0 + min_white_black_diff 25 (the defaults after this work).
  - `napa-default`: `NapaDetector()` exactly (min_tag_px 22, max_hamming 3, min_contrast 20,
    min_border_cells 22, sharpening 0.25, split_touching auto, 64 results, no shadow pass), C core
    built with the authors' release flags (`-O3 -fno-wrapv`, as their CMake Release and `setup.py`).
    `napa-default-v3` is the same with `-march=x86-64-v3`, to show NAPA is not held back by the
    baseline x86-64 build while Orion dispatches AVX2 at run time (on the Pi both get NEON).
  - Orion keeps the daemon's max_hamming 1 and min decision margin 30.
- **Scoring** (`score.py`, mirrors `orion-eval`): a detection belongs to the tag36h11 GT tag whose
  quad contains its centre; another id there is a wrong id; a second detection or one on no tag is a
  false positive. Corner error uses the best cyclic corner order (NAPA reports a different order).
  `--common-with` adds corner RMSE on the tags both detectors found, so a detector is not penalised
  for finding harder tags.
