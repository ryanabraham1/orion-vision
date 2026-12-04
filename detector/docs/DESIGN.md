# Detector design

Goal: 50-60 fps at 1600x1200 on two cameras on an Orange Pi 5 (RK3588, Cortex-A76 cores 4-7),
detection ≤ 8 ms typical / ≤ 12 ms clutter on ≤ 2 A76 cores per camera, with **no accuracy loss
versus upstream AprilTag 3 at decimate 1 with refine_edges on**. No pixel is skipped or decimated
on the default path.

Status in one paragraph: the full-resolution path is implemented, passes the accuracy gate in
every bucket and is more accurate than upstream at the corners (RMSE 0.358 vs 0.663 px). On the
host it runs a typical 1600x1200 frame in 2.6 ms on one thread (upstream: 93 ms). ARM numbers are
**estimates** from instruction counts under qemu (no hardware here): typical meets the 8 ms budget
on 2 A76 cores with margin; clutter is estimated at 11.6-17.4 ms on 2 cores against a 12 ms
budget, i.e. probably a miss — see §7 and `PRIOR_ART.md` for what would follow.

## 1. Pipeline (fast backend)

`src/fast/fast_backend.cpp`, per `detect()`; every buffer is persistent (no heap allocation after
warm-up, enforced by `test_alloc` and the 100k-frame soak):

| Phase | Where | Parallel | What |
|---|---|---|---|
| 1 | `threshold.cpp` | strips | 32-row strips: 4x4 tile min/max (SIMD), 3x3 dilation (SIMD), classify each pixel black / white / unknown into bitmasks (SIMD, 64 px per iteration), runs from bitmasks, strip-local union-find on runs |
| 2 | `fast_backend.cpp` | serial | stitch strips (union across the 1-row seams) |
| 3 | `threshold.cpp` | strips | resolve roots, component sizes |
| 4 | `segment.cpp` | strips | boundary points between large (≥ 25 px) black and white components, generated per overlapping run pair (work ∝ runs + points), clustered per strip by (component, component) key |
| 5-6 | `fast_backend.cpp` | serial / strips | merge strip clusters, size filter (≥ 24 points, ≤ 2·perimeter), scatter points into contiguous per-cluster ranges in raster order |
| 7 | `quad_fit.cpp` | clusters | upstream `fit_quad`: polarity check, angle sort (radix), cumulative line-fit moments, error maxima, best 4-partition, area / angle checks |
| 8 | `refine_decode.cpp` | quads | upstream `refine_edges`, homography, `quad_decode` (gray models, sharpening), quick decode |
| 9 | `fast_backend.cpp` | serial | collect in cluster order, upstream overlap dedup |
| 10 | `subpixel.cpp` | detections | sub-pixel corner refinement (§4) |

Strip boundaries are fixed (independent of the thread count) and every reduction runs in a fixed
order, so the output is bit-identical for 1-8 threads and for SIMD vs scalar kernels
(`test_determinism`, `test_robust_determinism`).

## 2. Exactness versus upstream

The reference backend is upstream AprilTag 3.4.5, unmodified. The fast backend reproduces its
maths with the same floating-point types (corners stored as float where upstream stores float,
float key for the angle sort, float/double exactly as upstream in fit_line, refine_edges and
decode), so decision margins and quad geometry mean the same thing. Known, deliberate differences:

1. **Contrast floor** (`contrast_floor_from_margin`, default on). Upstream marks a 4x4 tile
   "unknown" if its 3x3-dilated max−min < `min_white_black_diff` (5). We raise that to the lowest
   contrast a tag can have and still reach `min_decision_margin`:
   `floor = 0.6·margin / (1 + 2·sharpening)` = 12 DN at the defaults. Regions below it cannot
   produce a reportable tag, but with sensor noise they produce most of the segmentation work.
   Effect: typical scene 1.11 M → 0.056 M boundary points, **54.8 → 2.6 ms** (1 thread);
   clutter 37.8 → 10.1 ms. Gate: PASS with it on, in every bucket including `low_contrast`.
   Set it false for upstream thresholding.
2. **Angle-sort tie order.** Upstream adds quadrant offsets of 2^17-2^18 to a float key, so keys
   in three quadrants are quantised to 1/64-1/32 and distinct points tie often; upstream's merge
   sort is unstable and its input order comes from a hash merge. We use a stable radix sort on
   raster-ordered points, so tie groups can be ordered differently, which changes the last bits of
   the cumulative moments and, on rare marginal clusters, a maxima or angle decision. Measured: 4
   gate tags found only by the reference and 5 only by the fast backend (of 9114); on the
   differential suite about 1 in 7000 either way. Reproducing upstream exactly would need
   upstream's point order and its merge sort per cluster (an O(n log n) pass over 0.06-0.22 M
   points per frame); not done.
3. **Polarity dot product** accumulated in double (upstream: float). Same decision except when
   the sum is within float rounding of zero.

## 3. SIMD kernels

`kernels.h`: tile min/max, 3x3 dilation, classify. Scalar, NEON and AVX2 versions, bit-exact
(`test_kernels`, also run under qemu-aarch64). AVX2 is compiled in its own translation unit and
selected at run time; `HYPERION_DETECTOR_SIMD=scalar` forces scalar. Kernels never read outside
the row (`test_robust_api` runs the fast backend with **zero** readable bytes after the last pixel,
guard page; the reference backend gets the contracted 64).

ARM hot-loop disassembly (`llvm-objdump-21 -d` on `build/detector-arm64/libhyperion_detect.a`,
zig/clang `-mcpu=cortex-a76`):

* `classify_neon`: 64 pixels per iteration, 52 instructions (4× `ldp q`, 16 `cmhs/cmhi`, 4 `cmeq`,
  8 `bic`, 8 `and`, 6+2 `addp` for the bitmask, 2 `str d`) — 0.8 instructions / pixel, no spills.
* `tile_minmax_neon`: `ldp q` + `umin/umax` trees + `uminp/umaxp`; no scalar per-pixel work.
* Sub-pixel edge model (`fit_edge` evaluation lambda): fully vectorised over 4 samples (`fmla /
  fmul / fadd .4s`, branch-free exp), libm (`exp/sin/cos`) called per parameter set only, not per
  sample. The 21 + 6 normal-equation accumulators exceed the 32 vector registers, so there are
  stack spills (`stp/str q`); fine at ~3 % of the frame.
* Instruction counting found that clang did not inline the boundary-point emitter
  (`Emitter::cluster/emit`): ~6.7 M instructions per clutter frame of call overhead, removed with
  `always_inline`.

## 4. Sub-pixel corner refinement (`subpixel.cpp`)

Runs on decoded detections only (after dedup), one task per tag.

**Stage 1, outer edges.** For each of the four outer edges, fit
`I(t,u) = lo + (hi−lo)·S((u·cos a − t·sin a − d + k·t²)/s)` (logistic `S`, slope 1.702) to
bilinear samples on an edge-aligned grid (≤ 256 samples, ≤ 32 along the edge), Levenberg-Marquardt
with Huber weights, saturated samples (> 254.5 or < 0.5) censored. `k` (bow) only for edges
≥ 48 px, with a straight-line fallback if the sag exceeds 5 % of the length. The sampling band is
±0.6 border cells, with the cell size taken **per edge end from the quad's homography** (under
strong perspective the far cells are much smaller than side/8), and the band stops short of each
corner by `(band·|cos θ| + 1.5)/sin θ` so it never crosses the adjacent edge at acute corners.
Corners = intersections of adjacent edge curves; homography rebuilt by DLT.

**Corner uncertainty fallback.** Each edge fit's (a, d) covariance (σ²·(JᵀWJ)⁻¹) gives the normal
offset variance at the corner; dividing by sin² of the corner angle gives the corner's 1-σ. A
corner with σ > 0.12 px that lies on a short (< 48 px, straight-fitted) edge keeps its
refine_edges position. On the differential suite this removed every case of a tag > 0.3 px worse
than the reference (7 → 0 of 6816) at no RMSE cost (0.1193 → 0.1189 px). Restricting it to short
edges matters: on large distorted tags the refine_edges corner can be pixels off, and an
unrestricted fallback raised gate RMSE 0.351 → 0.394 px (250+ px bucket 0.18 → 0.70).

**Stage 2, tone-curve shrink.** A blurred edge on a gamma-encoded camera is biased towards black,
so tags read small. That bias is not identifiable from one edge (the tone term is collinear with
the offset), so where the code has a white data cell next to the border followed by a black cell,
a three-edge model `[d1, d2, d3, ln s, lo, hi]` is fitted across quiet zone / border / white cell /
black cell; shrink = (2·d2 − d1 − d3)/4 per side (mean of the other sides where there is no
evidence) and each outer edge is moved towards white by it. Gated off when blur is too large for
the cell (`1.8·s ≥ 0.5·cell`). When added: gate corner p50 0.108 → 0.068 px, RMSE 0.39 → 0.355 px.

Cost: 0.46 ms / frame (typical, 35 quads, 1 thread, host); 3.3 M ARM instructions / frame.

## 5. Accuracy (gate, `hyperion-eval --gate`, 2200 frames, 9114 tags)

Fast (A) vs reference (B), default config (decimate 1, refine_edges, hamming 1, margin 30).
Gate: recall_A ≥ recall_B − 0.2 % (absolute), FP_A ≤ FP_B, wrong-id_A ≤ wrong-id_B,
corner RMSE_A ≤ RMSE_B + 0.01 px (on tags both found). **PASS in every bucket.**

| Bucket | GT | recall A / B % | FP | wrong id | RMSE A / B px | p50 A / B | p95 A / B |
|---|---|---|---|---|---|---|---|
| all | 9114 | 48.43 / 48.42 | 0 / 0 | 0 / 0 | **0.358 / 0.663** | 0.070 / 0.137 | 0.413 / 0.962 |
| lens 55° | 3147 | 51.13 / 51.06 | 0 / 0 | 0 / 0 | 0.439 / 0.489 | 0.064 / 0.123 | 0.402 / 0.629 |
| pinhole 70° | 2901 | 51.57 / 51.57 | 0 / 0 | 0 / 0 | 0.266 / 0.327 | 0.060 / 0.104 | 0.388 / 0.578 |
| wide 100° | 3066 | 42.69 / 42.73 | 0 / 0 | 0 / 0 | 0.337 / 1.031 | 0.091 / 0.233 | 0.447 / 1.930 |
| clean | 838 | 61.34 / 61.34 | 0 / 0 | 0 / 0 | 0.167 / 0.490 | 0.054 / 0.095 | 0.260 / 0.638 |
| clutter | 839 | 62.57 / 62.69 | 0 / 0 | 0 / 0 | 0.213 / 0.453 | 0.050 / 0.096 | 0.264 / 0.681 |
| defocus | 855 | 41.87 / 41.87 | 0 / 0 | 0 / 0 | 0.289 / 0.846 | 0.068 / 0.306 | 0.598 / 1.152 |
| high exposure | 825 | 53.82 / 53.70 | 0 / 0 | 0 / 0 | 0.237 / 0.635 | 0.113 / 0.333 | 0.479 / 0.928 |
| JPEG | 824 | 61.29 / 61.29 | 0 / 0 | 0 / 0 | **0.144 / 0.564** | 0.060 / 0.096 | 0.244 / 0.756 |
| lighting | 807 | 39.65 / 39.65 | 0 / 0 | 0 / 0 | 0.315 / 0.531 | 0.067 / 0.107 | 0.318 / 0.576 |
| low contrast | 829 | 24.73 / 24.73 | 0 / 0 | 0 / 0 | 0.167 / 0.624 | 0.068 / 0.088 | 0.273 / 0.820 |
| low exposure | 844 | 50.59 / 50.59 | 0 / 0 | 0 / 0 | 0.189 / 0.740 | 0.072 / 0.130 | 0.275 / 0.853 |
| motion | 810 | 40.99 / 40.99 | 0 / 0 | 0 / 0 | 0.327 / 0.770 | 0.135 / 0.337 | 0.726 / 1.325 |
| noise | 821 | 62.97 / 62.97 | 0 / 0 | 0 / 0 | 0.156 / 0.466 | 0.075 / 0.110 | 0.282 / 0.904 |
| occlusion | 822 | 32.48 / 32.36 | 0 / 0 | 0 / 0 | 1.167 / 1.225 | 0.073 / 0.126 | 1.773 / 2.009 |
| 8-12 px | 2947 | 4.45 / 4.41 | 0 / 0 | 0 / 0 | 0.266 / 0.275 | 0.189 / 0.201 | 0.523 / 0.531 |
| 12-20 px | 1568 | 49.55 / 49.55 | 0 / 0 | 0 / 0 | 0.275 / 0.299 | 0.114 / 0.138 | 0.392 / 0.461 |
| 20-40 px | 1595 | 69.34 / 69.28 | 0 / 0 | 0 / 0 | 0.435 / 0.467 | 0.062 / 0.104 | 0.497 / 0.624 |
| 40-100 px | 1610 | 77.52 / 77.45 | 0 / 0 | 0 / 0 | 0.431 / 0.511 | 0.053 / 0.130 | 0.423 / 0.813 |
| 100-250 px | 1129 | 82.46 / 82.64 | 0 / 0 | 0 / 0 | 0.228 / 0.754 | 0.064 / 0.186 | 0.331 / 1.550 |
| 250+ px | 265 | 83.40 / 83.40 | 0 / 0 | 0 / 0 | 0.178 / 1.856 | 0.072 / 0.253 | 0.345 / 4.785 |
| tilt 0-30 | 1323 | 70.22 / 70.22 | 0 / 0 | 0 / 0 | 0.239 / 0.559 | 0.062 / 0.123 | 0.330 / 0.884 |
| tilt 30-50 | 2246 | 66.52 / 66.38 | 0 / 0 | 0 / 0 | 0.361 / 0.681 | 0.064 / 0.131 | 0.388 / 0.931 |
| tilt 50-65 | 2196 | 54.14 / 54.23 | 0 / 0 | 0 / 0 | 0.217 / 0.584 | 0.069 / 0.129 | 0.339 / 0.849 |
| tilt 65-80 | 3349 | 23.95 / 23.95 | 0 / 0 | 0 / 0 | 0.572 / 0.829 | 0.102 / 0.184 | 0.699 / 1.278 |

Tag-set differences: 4 tags found only by the reference, 5 only by the fast backend (§2 item 2).
Recall in a bucket can differ by up to 0.18 % absolute (100-250 px: 2 tags) in either direction;
overall recall is equal (48.43 vs 48.42 %). Recall is low in absolute terms because the dataset
deliberately includes tags too small or too oblique to decode (8-12 px, 65-80°).

## 6. Host timing (Ryzen 9 PRO 8945HS, 1600x1200, `hyperion-bench`, pinned)

p50 / p95 ms per stage, 600 frames over 24 distinct frames. **The machine was shared with other
teams' builds and daemons during these runs (load average 12-30)**; the numbers are noisy and
the p95s in particular are inflated. Quieter earlier runs of essentially the same code gave
typical 2.64 / 1.53 ms and clutter 9.12 / 4.74 ms (1T / 2T p50).

| Stage | typical 1T | typical 2T | clutter 1T | clutter 2T |
|---|---|---|---|---|
| threshold + runs + CCL | 0.60 / 0.74 | 0.42 / 0.52 | 1.68 / 1.83 | 0.76 / 0.85 |
| segment + clusters | 0.60 / 0.92 | 0.51 / 0.78 | 3.17 / 3.59 | 1.45 / 1.63 |
| quad fit | 0.60 / 1.13 | 0.40 / 0.73 | 2.88 / 5.02 | 1.32 / 2.38 |
| refine_edges + decode | 0.35 / 1.45 | 0.20 / 0.86 | 1.67 / 4.78 | 0.74 / 2.24 |
| sub-pixel | 0.46 / 0.67 | 0.28 / 0.42 | 0.60 / 0.82 | 0.32 / 0.43 |
| **total** | **2.60 / 4.01** | **1.81 / 2.72** | **10.07 / 14.45** | **4.69 / 6.78** |

Per frame: typical 56 k boundary points, 174 clusters, 35 quads; clutter 218 k, 798, 146.
Upstream (reference backend) 1 thread on the same frames: 93 ms typical, 65 ms clutter p50.
Host targets: 1T typical ≤ 3 ms met; 1T clutter ≤ 5 ms **not met** (9-10 ms); 2T clearly better
(1.7-2.1x).

## 7. A76 estimate (no hardware; derivation)

Method: run the aarch64 build of `hyperion-bench` (zig/clang, `-mcpu=cortex-a76`) under
qemu-aarch64 10.2.1 with `-d in_asm,exec,nochain`, count executed guest instructions per
translation block, attribute them to symbols, and difference a 4-frame and an 8-frame run (same 4
frames loaded from PGM, so start-up and frame loading cancel). Tooling: a small log parser
(not in the repo; qemu here has no plugin support).

| Scene | instructions / frame | threshold | segment | quad fit | refine+decode | sub-pixel |
|---|---|---|---|---|---|---|
| typical | **28.9 M** | 7.8 M | 7.2 M | 7.1 M | 3.4 M | 3.3 M |
| clutter | **90.2 M** | 18.8 M | 29.7 M | 24.0 M | 13.6 M | 3.9 M |

Time = instructions / (IPC · f). Assumptions: f = 2.256 GHz (RK3588 A76 under sustained load;
2.4 GHz peak would be 6 % faster); IPC 1.2-1.8 for this mix of branchy integer code, NEON and
scalar FP on a 4-wide A76 (the host Zen 4 runs the same work at an implied IPC of ~2.5-3 if its
x86 instruction count is similar; the A76 is typically 0.55-0.7x of that). Two threads: the host
measured 1.7x (typical) to 1.9x (clutter) over one thread.

| Scene | 1 A76 core | 2 A76 cores | budget |
|---|---|---|---|
| typical | 7.1-10.7 ms | **4.1-6.2 ms** | ≤ 8 ms: met (estimate) |
| clutter | 22.2-33.3 ms | **11.6-17.4 ms** | ≤ 12 ms: **probably not met** |

What the estimate does not capture: cache misses (a 1.9 MB frame plus ~30 MB of run/label
buffers vs 512 KB L2 / 3 MB L3 — the strip structure keeps the working set per strip in L2),
thermal throttling, and the other camera's detector competing for L3 and DRAM bandwidth. Both make
the real numbers worse, not better. **The first thing to do on hardware is**
`hyperion-bench --scene clutter --threads 2 --pin 4,5` (and `--pin 6,7` concurrently for the
second camera).

## 8. Robustness and bounds

* `capped` flag: boundary points are bounded per strip and per frame (2 M), quads per frame (4096);
  hitting a bound sets `DetectorTimings::capped` and the frame finishes with possibly incomplete
  results. Worst measured adversarial frame (1600x1304 binary noise): 148 ms 1T / 70 ms 2T on the
  host; peak heap growth under adversarial input ~116 MB (allocated once, reused).
* Inputs: any width/height (odd, < 16, 1-pixel), stride ≥ width, any alignment; stride < width
  and non-positive sizes are rejected (0 detections).
* Thread pool: persistent threads, spin-then-sleep; reconfiguration (thread count change in
  `set_config`) recreates the pool. ThreadSanitizer found a stale-generation race on recreation;
  fixed.

See `README.md` for the robustness suite and `PRIOR_ART.md` for NAPA / MLTag / PhotonVision.

## 9. Techniques from prior art (summary; detail and evidence in `PRIOR_ART.md`)

| Technique (source) | In this detector | Speed | Per-bucket effect (gate) |
|---|---|---|---|
| Skip flat regions (NAPA) | exact variant: contrast floor from the decision margin | typical 54.8 → 2.6 ms, clutter 37.8 → 10.1 ms (1T) | none: gate PASS in all buckets, incl. low contrast (24.73 / 24.73 %) |
| Runs + union-find on runs (NAPA, independently) | threshold/CCL stage | threshold+CCL 0.6 ms typical 1T | bit-exact segmentation |
| Full-resolution edge fit, outlier-robust (NAPA) | sub-pixel stage 1 | 0.46 ms typical 1T | RMSE lower in every bucket; largest gains wide 100° (1.03 → 0.34), 250+ px (1.86 → 0.18), JPEG (0.56 → 0.14) |
| Bowed sides (NAPA) | bow term on edges ≥ 48 px | included above | 100-250 px 0.75 → 0.23, 250+ px 1.86 → 0.18 |
| Blur / tone-curve shrink correction (NAPA) | sub-pixel stage 2 | included above | p50 0.108 → 0.068, RMSE 0.39 → 0.355 when introduced |
| Loose decode before refine (NAPA) | implemented, **off** | −0.1 ms typical | cells ≥ 1 px: fails the 12-20 px recall gate; cells ≥ 2 px: identical set |
| Sparse-grid proposal (NAPA) | **not used** | — | — (would lose tags below `min_tag_px`) |
| NPU proposals + crops (MLTag) | ROI API only | — | not evaluated |
