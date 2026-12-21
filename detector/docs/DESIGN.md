# Detector design

Goal: 50-60 fps at 1600x1200 on two cameras on an Orange Pi 5 (RK3588, Cortex-A76 cores 4-7),
detection ≤ 8 ms typical / ≤ 12 ms clutter on ≤ 2 A76 cores per camera, with **no accuracy loss
versus upstream AprilTag 3 at decimate 1 with refine_edges on**. No pixel is skipped or decimated
on the default path.

Status in one paragraph: the full-resolution path is implemented, passes the accuracy gate in
every bucket, finds bit-for-bit the same quads as upstream (§2), gives identical results on x86-64
and aarch64 and with any compiler (§2, `test_xarch_consistency`), and is more accurate than
upstream at the corners (RMSE 0.402 vs 0.666 px). On the host it runs a typical 1600x1200 frame
in 2.9 ms on one thread (upstream: 97 ms). A76 numbers are **estimates** from instruction counts
under qemu (no Orange Pi here): typical 5.1-7.7 ms on 2 A76 cores against an 8 ms budget; clutter
14.6-21.9 ms against 12 ms, i.e. probably a miss — see §7 and `PRIOR_ART.md` for what would
follow. A real Neoverse-V3 (GitHub CI, before the exact tie-order change) ran typical at
306.7 fps 1T / 499 fps 2T and clutter at 170.5 fps 2T.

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

## 2. Exactness versus upstream, and across platforms

The reference backend is upstream AprilTag 3.4.5, unmodified. The fast backend reproduces its
maths with the same floating-point types and **the same order of every accumulation**, so up to
the sub-pixel stage (§4) its quads, decision margins and ids are bit-identical to upstream's. On
the 2000-frame gate dataset, fast with `subpixel` off vs reference: identical detection sets,
margins and corners (0 differences) except one tag that only the contrast floor (item 1) changes.
Points that took work to match exactly:

1. **Contrast floor** (`contrast_floor_from_margin`, default on; the one deliberate difference).
   Upstream marks a 4x4 tile "unknown" if its 3x3-dilated max−min < `min_white_black_diff` (5). We
   raise that to the lowest contrast a tag can have and still reach `min_decision_margin`:
   `floor = 0.6·margin / (1 + 2·sharpening)` = 12 DN at the defaults. Regions below it cannot
   produce a reportable tag, but with sensor noise they produce most of the segmentation work.
   Effect: typical scene 1.11 M → 0.056 M boundary points, **54.8 → 2.6 ms** (1 thread);
   clutter 37.8 → 10.1 ms. Gate: PASS with it on, in every bucket including `low_contrast`.
   Set it false for upstream thresholding.
2. **Angle-sort tie order.** Upstream adds quadrant offsets of 2^17-2^18 to a float key, so keys
   in three quadrants are quantised to 1/64-1/32 and distinct points tie often. The tie order
   changes the last bits of the cumulative line-fit moments, and on marginal clusters that moves
   an error maximum by one point, after which every 4-segment partition can exceed
   `max_line_fit_mse` and the tag is lost (this was the cause of the CI ARM gate failure: e.g.
   dataset frame 526 tag 377, a 250+ px tag, maximum at point 529 vs upstream's 530). We now
   reproduce upstream's order exactly: (a) the cluster's points are put in upstream's insertion
   order (raster order of the *origin* pixel, then its connection direction (1,0), (0,1), (-1,1),
   (1,1); key `(oy<<15|ox)<<2|dir`, a per-row natural merge since rows are already sorted);
   (b) upstream's `ptsort` (sorting networks for ≤ 5 elements, merge sort splitting n/2 | n−n/2,
   right element first on equal keys) is reproduced on top of a stable radix sort: within a run of
   equal keys, upstream's result is the leaf blocks in descending order and, inside one leaf
   block, the network's order, which we compute directly (`quad_fit.cpp`, `sort_by_slope`).
   Cost: quad stage typical 0.56 → 0.80 ms, clutter 2.75 → 3.84 ms (1T host).
3. **Polarity dot product** is summed in float in upstream's point order. A double sum decides
   instead when its magnitude exceeds a bound on the float sum's rounding error (same sign
   guaranteed), which is nearly always.
4. **Image-border connectivity.** Upstream's union-find visits only x in [1, w-2]: column 0 has
   no vertical links (it joins column 1 only), and column w-1 joins nothing except a white pixel
   reached through the upper-right link from x = w-2, which upstream skips when (w-2, y-1) is
   white too. Our run-based CCL splits columns 0 and w-1 into single-pixel runs and applies those
   exact rules (`threshold.cpp`, `union_rows`), so boundary points at the image border match.

**Platform independence.** CI on native ARM64 (gcc 13, Neoverse-V3) failed the gate because
results depended on the compiler and libm, not only on the algorithm:

* gcc defaults to `-ffp-contract=fast` and fuses a·b+c into FMA on aarch64 (and on x86 with
  `-mfma`); clang does not. All detector targets now build with `-ffp-contract=off`
  (`detector/CMakeLists.txt`).
* libm results differ between glibc versions and musl (glibc's `sinf/cosf` are not correctly
  rounded). Every transcendental that feeds a decision or a reported value now goes through
  `src/detmath.h` (portable exp / log / sin / cos / tan / atan2 / acos / hypot / pow, ≤ 1-3 ulp,
  `test_detmath`). The unmodified upstream C sources get the same functions through a
  force-included header (`src/portable_libm/upstream_libm.h`, `-include` for the upstream target
  only), so the reference backend is platform-independent too.
* The synthetic dataset renderer used `std::` distributions (library-specific) and drew random
  numbers inside function-argument lists (unspecified evaluation order: gcc evaluates them in a
  different order on x86 and aarch64). It now uses its own PRNG transforms (`tools/synth/prng.h`)
  with sequenced draws; the dataset stamp carries `synth=2` so old datasets are regenerated.
* `test_xarch_consistency` (label `unit`) renders 22 frames covering every scenario and lens,
  hashes the pixels, the fast detections (2 threads) and the reference detections (all fields,
  bitwise), and compares against a golden table (`tests/xarch_golden.inc`; regenerate with
  `test_xarch_consistency --print`). It passes with the same table on x86-64 gcc 15, x86-64 gcc
  with `-mfma -ffp-contract=fast` requested, and aarch64 zig/clang/musl under qemu, so CI's
  aarch64 job checks it natively.

## 3. SIMD kernels

`kernels.h`: tile min/max, 3x3 dilation, classify. Scalar, NEON and AVX2 versions, bit-exact
(`test_kernels`, also run under qemu-aarch64). AVX2 is compiled in its own translation unit and
selected at run time; `ORION_DETECTOR_SIMD=scalar` forces scalar. Kernels never read outside
the row (`test_robust_api` runs the fast backend with **zero** readable bytes after the last pixel,
guard page; the reference backend gets the contracted 64).

ARM hot-loop disassembly (`llvm-objdump-21 -d` on `build/detector-arm64/liborion_detect.a`,
zig/clang `-mcpu=cortex-a76`):

* `classify_neon`: 64 pixels per iteration, 52 instructions (4× `ldp q`, 16 `cmhs/cmhi`, 4 `cmeq`,
  8 `bic`, 8 `and`, 6+2 `addp` for the bitmask, 2 `str d`) — 0.8 instructions / pixel, no spills.
* `tile_minmax_neon`: `ldp q` + `umin/umax` trees + `uminp/umaxp`; no scalar per-pixel work.
* Sub-pixel edge model (`fit_edge` evaluation lambda): fully vectorised over 4 samples (`fmla /
  fmul / fadd .4s`, branch-free exp), `detmath` (`exp/sin/cos`, §2) called per parameter set only,
  not per sample. The 21 + 6 normal-equation accumulators exceed the 32 vector registers, so there are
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
corner with σ > 0.12 px keeps its refine_edges position unless both of its edges are ≥ 160 px
(originally ≥ 48 px, the bow threshold; on 48-71 px edges poorly constrained fits with σ 0.2-0.6 px
then moved good corners by up to 1.3 px, which failed the differential suite on CI's scenes; 160 px
gives gate RMSE 0.406 → 0.402, 250+ px unchanged). On the differential suite this removed every case of a tag > 0.3 px worse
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

### 4.1 Per-corner covariance (`Detection::corner_cov`)

Every detection from every backend and path (full frame, public ROI API, exact window mode,
tracked) carries a 2x2 covariance per corner ({xx, xy, yy}, px²). Positions, ids, margins and
homographies are unchanged by it (gate numbers and the first three `test_xarch_consistency` hash
columns identical before / after); the covariances are deterministic, identical between window
mode and full frame (part of the identity checks in `tracking.cpp` and `seq_eval`), pinned per
platform by two extra golden columns, and allocation-free.

**Fitted corners** (`corner_cov_fitted` bit set): the corner is the intersection of edge fits
A = F[k−1], B = F[k]. With N the 2x2 matrix whose rows are ∇r_A, ∇r_B at the corner,
`C_fit = N⁻¹ · diag(var_A, var_B) · N⁻ᵀ`, where var is the normal-offset variance of the edge at
the corner from the fit's (a, d, k) covariance (σ²·(JᵀWJ)⁻¹; the bow k is included, unlike the
older `var_r` used by the per-corner fallback decision, which is unchanged) plus, where the stage-2
shrink moved the edge, the shrink estimate's variance from the bar fit (for sides without
evidence, the variance of the mean). The formal covariance is optimistic (median m² 4.5, 57 %
inside the 95 % ellipse; m² = squared Mahalanobis corner error vs ground truth, ideal mean 2,
95 % inside m² ≤ 5.99), and a single scale cannot fix it: the residual error is dominated by
blur- and saturation-dependent bias (defocus, motion, high exposure: 64 % inside at the best
single k). Fitted corners of a tag whose other corners fell back are about twice as far off as
their fit claims, and small tags carry an inward bias (below). Calibration (constants in
`src/common.cpp`, Nelder-Mead on the per-cell log(mean m² / 2)² over three synthetic sets of the
dataset recipe: the 2000-frame gate set at 1600 px, and 2000 frames each at 800x600 and 640x480,
`orion-eval --generate 2000 --gen-size WxH`; cells = set × GT-size bucket × all-fitted / mixed
tag, and set × scenario):

    C = m² · (k² · C_fit + σ0² · I),   σ0 = c1 · blur + c2 · sat + c3 / side + c4 · side
    k = 1.17, c1 = 0.068, c2 = 0.11 px, c3 = 0.29 px², c4 = 0.00005, m = 1.5 if another corner
    of the tag fell back, else 1

blur = rms of the two edges' fitted blur width s (px); sat = clamp((max fitted white level − 230)
/ 25, 0, 1); side = shortest tag side (px). Eigenvalues are clamped to σ ∈ [0.02, 5] px.
(Previous constants, fitted on the gate set overall only: k 1.9, σ0 = 0.01 + 0.06·blur + 0.10·sat,
no size / mixed terms.)

**Fallback corners** (bit clear), isotropic:

* Corners the sub-pixel stage kept at their refine_edges position (fit failed for the whole tag,
  or a corner was rejected): σ from a size table, interpolated linearly in log(side) / log(σ)
  (portable `detmath` log / exp), clamped at the ends: whole-tag fallback 0.15 / 0.74 / 1.31 /
  1.31 / 1.95 px at 10 / 20 / 40 / 100 / 250 px; tags with some fitted corners 0.13 / 0.455 /
  0.86 / 0.86 / 1.25 px (monotone fit per cell). The previous linear model (0.40 + 0.0125·side)
  claimed 0.57 px on small tags whose true per-axis rms is 0.27-0.30 px (m² 0.43-0.54: 3x too
  pessimistic), while large fallback tags are the hard cases (occlusion, defocus, motion; rms
  0.8-1.3 px). The decision margin and edge contrast did not predict fallback error beyond size.
* Plain refine_edges corners (reference backend, sub-pixel off): σ = 0.24 + 0.002·side
  (unchanged); refine_edges off ×1.1.

Consistency per GT-size bucket, before → after (`orion-eval … --no-b --cov-check 1.2,3.5`, 2000
frames per set; mean m², in95 after; cells with < 200 corners not checked):

| size | corners | 1600 px | 800x600 | 640x480 |
|---|---|---|---|---|
| < 20 px | fitted | 2.06 → 2.05 (0.926) | 2.17 → 2.16 (0.922) | 2.25 → 2.16 (0.923) |
| < 20 px | fallback | **0.44** → 2.38 (0.932) | **0.54** → 2.62 (0.920) | **0.43** → 2.09 (0.934) |
| 20-40 px | fitted | 1.72 → 1.85 (0.925) | 2.06 → 2.18 (0.904) | 2.34 → 2.49 (0.883) |
| 20-40 px | fallback | 2.11 → 1.71 (0.959) | 2.58 → 1.97 (0.945) | 3.19 → 2.64 (0.913) |
| 40-100 px | fitted | **1.06** → 1.40 (0.953) | 1.27 → 1.65 (0.941) | 1.39 → 1.85 (0.927) |
| 40-100 px | fallback | 3.09 → 2.90 (0.899) | 1.83 → 1.71 (0.932) | 1.58 → 1.80 (0.934) |
| 100-250 px | fitted | 1.52 → 1.99 (0.927) | 1.90 → 2.53 (0.895) | 1.77 → 2.35 (0.903) |
| 250+ px | fitted | 2.81 → 3.10 (0.862) | – | – |
| all corners | | 1.47 → 1.91 (0.932) | 1.63 → 2.12 (0.919) | 1.71 → 2.15 (0.913) |

Fitted corners in mixed tags (some corners fell back; 100-370 corners per cell, below the
checked size): before m² 2.5-2.7 (< 20 px), 4.1-4.7 (20-40 px), 1.2-2.2 (40-100 px); after
1.45-1.50 / 2.27-2.66 / 0.89-1.41; high-exposure mixed tags 6.7-9.3 → 2.0-2.9. Scaling only k
(×1.77) left 20-40 px at 3.2-3.8: the excess is the bias floor, not the fit variance. Gate scenario buckets after (1600 px, all
corners, mean m² / in95): clean 1.54 / 0.951, defocus 2.28 / 0.871, high exposure 1.58 / 0.931,
motion 2.12 / 0.906, low exposure 2.26 / 0.919, occlusion 3.72 / 0.906 (fitting on size cells
alone gave defocus / motion 4.4-5.5 and high exposure 0.3, hence the joint fit with scenario cells).

**Does the per-corner sd carry information?** Spearman rank correlation between the claimed sd
and |true error|, per cell (after; before the size terms 40-250 px were 0.05-0.10 higher): fitted corners +0.50..+0.55
(< 20 px), +0.42..+0.45 (20-40), +0.27..+0.32 (40-100), +0.18..+0.22 (100-250): the fit's own
covariance does rank corners, most on small tags. Fallback corners: −0.15..−0.18 on < 20 px
(the claimed sd is a function of size only; within the bucket larger tags have smaller errors),
~0..+0.24 elsewhere: no per-corner information, only the per-tag (size) level. On the daemon's
field scene (`daemon/tests/pose_study.cpp`, different renderer, MJPEG round trip) the daemon agent
measured −0.16 (small) / +0.09 (large) for all corners together before this change; that scene is
98.7 % fallback on small tags, so its number is dominated by the fallback population.

**Small-tag inward bias.** Mean radial error towards the tag centre (800x600; 1600 / 640 within
±0.01): refine_edges position (reference backend, or fast with sub-pixel off - identical) +0.055
px (< 20), +0.110 (20-40), +0.136 (40-100), −0.104 (100-250); fast fallback corners (= that
position) +0.077 / +0.113 / +0.288; fast fitted corners +0.061 / +0.042 / +0.010 / −0.033. So it is
upstream refine_edges behaviour, which the sub-pixel fit removes on larger tags but only partly
below 20 px (0.06 px against a scatter of 0.09-0.11 px). Positions are unchanged; σ0's c3 / side
term (0.29 / side: 0.022 px at 13 px, of an sd of ~0.09) together with k covers it: the < 20 px
cells sit at m² 2.1-2.6.

Honest limits: the errors are heavy-tailed, not Gaussian (median m² 0.6-0.7 vs Gaussian 1.39,
in95 0.91-0.93 overall); an occluded corner can be arbitrarily wrong and no local model sees it.
Calibrated on synthetic data only (renderer noise / blur / tone models); the daemon's scene uses a
different renderer and should be re-measured with this model; re-check on real frames.
`ctest` guards it (unit label): `corner_cov_consistency` (first 300 gate-recipe frames),
`corner_cov_consistency_800` / `_640` (400 frames at 800x600 / 640x480): overall mean m² and every
size × fitted / fallback cell with ≥ 150 corners must be in [1.2, 3.5]; `accuracy_gate` runs with
`--cov-check 1.2,3.5` (overall and cells ≥ 200 corners).

## 5. Accuracy (gate, `orion-eval --gate`, 2000 frames, 8317 tags)

The dataset is `orion-dataset`'s default (`--frames 2000`, seed fixed, renderer `synth=2`);
the gate test in ctest uses the same definition. Fast (A) vs reference (B), default config
(decimate 1, refine_edges, hamming 1, margin 30). Gate: recall_A ≥ recall_B − 0.2 % (absolute),
FP_A ≤ FP_B, wrong-id_A ≤ wrong-id_B, corner RMSE_A ≤ RMSE_B + 0.01 px (on tags both found).
**PASS in every bucket, with bit-identical results on x86-64 and aarch64** (full gate run under
qemu-aarch64 before the last sub-pixel change, `test_xarch_consistency` after it).

| Bucket | GT | recall A / B % | FP | wrong id | RMSE A / B px | p50 A / B | p95 A / B |
|---|---|---|---|---|---|---|---|
| all | 8317 | 48.86 / 48.85 | 0 / 0 | 0 / 0 | **0.402 / 0.666** | 0.069 / 0.139 | 0.462 / 0.994 |
| lens 55° | 2839 | 51.85 / 51.81 | 0 / 0 | 0 / 0 | 0.342 / 0.394 | 0.064 / 0.124 | 0.426 / 0.628 |
| pinhole 70° | 2663 | 51.78 / 51.78 | 0 / 0 | 0 / 0 | 0.427 / 0.459 | 0.059 / 0.107 | 0.468 / 0.597 |
| wide 100° | 2815 | 43.09 / 43.09 | 0 / 0 | 0 / 0 | 0.439 / 1.028 | 0.086 / 0.241 | 0.505 / 1.922 |
| clean | 766 | 62.79 / 62.79 | 0 / 0 | 0 / 0 | 0.174 / 0.405 | 0.057 / 0.097 | 0.290 / 0.750 |
| clutter | 762 | 63.25 / 63.25 | 0 / 0 | 0 / 0 | 0.147 / 0.482 | 0.048 / 0.096 | 0.280 / 0.698 |
| defocus | 787 | 42.95 / 42.95 | 0 / 0 | 0 / 0 | 0.390 / 0.864 | 0.077 / 0.310 | 0.687 / 1.411 |
| high exposure | 752 | 53.59 / 53.59 | 0 / 0 | 0 / 0 | 0.285 / 0.672 | 0.114 / 0.344 | 0.476 / 0.874 |
| JPEG | 751 | 59.79 / 59.79 | 0 / 0 | 0 / 0 | 0.269 / 0.661 | 0.059 / 0.096 | 0.294 / 0.918 |
| lighting | 736 | 40.76 / 40.76 | 0 / 0 | 0 / 0 | 0.215 / 0.489 | 0.070 / 0.110 | 0.372 / 0.583 |
| low contrast | 759 | 26.09 / 26.09 | 0 / 0 | 0 / 0 | 0.320 / 0.579 | 0.068 / 0.089 | 0.354 / 1.043 |
| low exposure | 773 | 51.88 / 51.88 | 0 / 0 | 0 / 0 | 0.461 / 0.822 | 0.073 / 0.131 | 0.273 / 0.897 |
| motion | 742 | 40.30 / 40.30 | 0 / 0 | 0 / 0 | 0.691 / 0.906 | 0.128 / 0.329 | 0.794 / 1.364 |
| noise | 752 | 62.77 / 62.77 | 0 / 0 | 0 / 0 | 0.207 / 0.401 | 0.070 / 0.112 | 0.275 / 0.688 |
| occlusion | 737 | 32.70 / 32.56 | 0 / 0 | 0 / 0 | 0.985 / 1.022 | 0.070 / 0.124 | 1.917 / 1.959 |
| 8-12 px | 2693 | 5.16 / 5.16 | 0 / 0 | 0 / 0 | 0.318 / 0.329 | 0.213 / 0.225 | 0.587 / 0.594 |
| 12-20 px | 1422 | 50.35 / 50.28 | 0 / 0 | 0 / 0 | 0.288 / 0.311 | 0.108 / 0.135 | 0.423 / 0.481 |
| 20-40 px | 1492 | 69.57 / 69.57 | 0 / 0 | 0 / 0 | 0.354 / 0.393 | 0.063 / 0.110 | 0.519 / 0.647 |
| 40-100 px | 1479 | 79.45 / 79.45 | 0 / 0 | 0 / 0 | 0.426 / 0.520 | 0.054 / 0.137 | 0.468 / 0.852 |
| 100-250 px | 1013 | 81.24 / 81.24 | 0 / 0 | 0 / 0 | 0.392 / 0.878 | 0.062 / 0.179 | 0.316 / 1.646 |
| 250+ px | 218 | 79.36 / 79.36 | 0 / 0 | 0 / 0 | 0.810 / 1.869 | 0.074 / 0.303 | 0.584 / 4.181 |
| tilt 0-30 | 1171 | 69.26 / 69.26 | 0 / 0 | 0 / 0 | 0.228 / 0.519 | 0.061 / 0.128 | 0.366 / 0.866 |
| tilt 30-50 | 2131 | 66.17 / 66.17 | 0 / 0 | 0 / 0 | 0.382 / 0.642 | 0.062 / 0.129 | 0.394 / 0.921 |
| tilt 50-65 | 1917 | 55.29 / 55.24 | 0 / 0 | 0 / 0 | 0.368 / 0.676 | 0.069 / 0.132 | 0.456 / 0.962 |
| tilt 65-80 | 3098 | 25.27 / 25.27 | 0 / 0 | 0 / 0 | 0.583 / 0.813 | 0.096 / 0.193 | 0.763 / 1.283 |

Tag-set differences: none found only by the reference; 1 found only by the fast backend (frame
1109, tag 466, 14.5 px, occlusion), caused by the contrast floor (§2 item 1; with the floor off
the sets are identical). Recall is therefore equal or higher in every bucket. Recall is low in
absolute terms because the dataset deliberately includes tags too small or too oblique to decode
(8-12 px, 65-80°). The corner maxima (15.1 px, found by both backends) are partly occluded or
motion-blurred tags; RMSE is computed only over tags both backends found.

## 6. Host timing (Ryzen 9 PRO 8945HS, 1600x1200, `orion-bench`, pinned)

p50 / p95 ms per stage, 600 frames over 24 distinct frames, `--pin 2,3`, run under the machine-wide
`scripts/heavy` lock (no competing heavy jobs; load average ~4 from interactive work).

| Stage | typical 1T | typical 2T | clutter 1T | clutter 2T |
|---|---|---|---|---|
| threshold + runs + CCL | 0.60 / 0.73 | 0.32 / 0.39 | 1.54 / 1.73 | 0.81 / 0.92 |
| segment + clusters | 0.59 / 0.82 | 0.41 / 0.60 | 2.52 / 2.94 | 1.58 / 1.90 |
| quad fit | 0.78 / 1.33 | 0.44 / 0.72 | 3.76 / 6.39 | 1.97 / 3.33 |
| refine_edges + decode | 0.30 / 1.01 | 0.17 / 0.52 | 1.41 / 4.55 | 0.76 / 2.32 |
| sub-pixel | 0.47 / 0.66 | 0.27 / 0.38 | 0.56 / 0.80 | 0.31 / 0.47 |
| **total** | **2.92 / 4.09** | **1.71 / 2.26** | **10.09 / 14.60** | **5.51 / 7.81** |

Per frame: typical 55 k boundary points, 161 clusters, 30 quads; clutter 224 k, 810, 147.
Upstream (reference backend) 1 thread on the same frames: 97.5 ms typical, 65.7 ms clutter p50.
Exact upstream tie order (§2 item 2) costs about 0.2 ms typical / 1 ms clutter in the quad stage
(1T). Host targets: 1T typical ≤ 3 ms met; 1T clutter ≤ 5 ms **not met** (10 ms); 2T is 1.7x
(typical) to 1.8x (clutter) faster than 1T.

## 7. A76 estimate (no hardware; derivation)

Method: run the aarch64 build of `orion-bench` (zig/clang, `-mcpu=cortex-a76`) under
qemu-aarch64 10.2.1 with `-d in_asm,exec,nochain`, count executed guest instructions per
translation block, attribute them to symbols, and difference a 4-frame and an 8-frame run (same 4
frames loaded from PGM, so start-up and frame loading cancel). Tooling: a small log parser
(not in the repo; qemu here has no plugin support).

| Scene | instructions / frame | threshold | segment | quad fit | refine+decode | sub-pixel |
|---|---|---|---|---|---|---|
| typical | **35.4 M** | 7.9 M | 7.1 M | 12.4 M | 3.8 M | 3.8 M |
| clutter | **108.6 M** | 19.2 M | 29.2 M | 40.4 M | 14.5 M | 4.5 M |

Before the exact tie order and portable maths the counts were 28.9 M / 90.2 M (quad fit 7.1 M /
24.0 M). The difference is mostly putting points in upstream's order (`to_upstream_order`, 2.4 M /
7.5 M) and the tie-run fix in the sort. On the host the same change costs only +30 % in the quad
stage (the extra instructions are cheap, predictable integer work), so this instruction-count
method probably overstates its A76 cost. Emitting points directly in upstream order in
`segment.cpp` would remove most of `to_upstream_order` (an optimisation not yet done).

Time = instructions / (IPC · f). Assumptions: f = 2.256 GHz (RK3588 A76 under sustained load;
2.4 GHz peak would be 6 % faster); IPC 1.2-1.8 for this mix of branchy integer code, NEON and
scalar FP on a 4-wide A76. Two threads: the host measured 1.71x (typical) and 1.83x (clutter)
over one thread. Cross-check: the CI Neoverse-V3 ran the old 28.9 M-instruction typical frame in
3.26 ms on one thread (8.9 G instructions/s); the estimate assumes an A76 delivers 2.7-4.1 G/s,
i.e. 2.2-3.3x less, consistent with V3 being a much wider core at a higher clock.

| Scene | 1 A76 core | 2 A76 cores | budget |
|---|---|---|---|
| typical | 8.7-13.1 ms | **5.1-7.7 ms** | ≤ 8 ms: met (estimate, small margin at the pessimistic end) |
| clutter | 26.7-40.1 ms | **14.6-21.9 ms** | ≤ 12 ms: **probably not met** |

What the estimate does not capture: cache misses (a 1.9 MB frame plus ~30 MB of run/label
buffers vs 512 KB L2 / 3 MB L3 — the strip structure keeps the working set per strip in L2),
thermal throttling, and the other camera's detector competing for L3 and DRAM bandwidth. Both make
the real numbers worse, not better. **The first thing to do on hardware is**
`orion-bench --scene clutter --threads 2 --pin 4,5` (and `--pin 6,7` concurrently for the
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
| Skip flat regions (NAPA) | exact variant: contrast floor from the decision margin | typical 54.8 → 2.6 ms, clutter 37.8 → 10.1 ms (1T) | gate PASS in all buckets, incl. low contrast (26.09 / 26.09 %); 1 extra tag found (of 8317) |
| Runs + union-find on runs (NAPA, independently) | threshold/CCL stage | threshold+CCL 0.6 ms typical 1T | bit-exact segmentation (incl. image-border columns) |
| Full-resolution edge fit, outlier-robust (NAPA) | sub-pixel stage 1 | 0.46 ms typical 1T | RMSE lower in every bucket; largest gains wide 100° (1.03 → 0.44), 250+ px (1.87 → 0.81), JPEG (0.66 → 0.27) |
| Bowed sides (NAPA) | bow term on edges ≥ 48 px | included above | 100-250 px 0.88 → 0.39, 250+ px 1.87 → 0.81 |
| Blur / tone-curve shrink correction (NAPA) | sub-pixel stage 2 | included above | p50 0.108 → 0.068, RMSE 0.39 → 0.355 when introduced |
| Loose decode before refine (NAPA) | implemented, **off** | −0.1 ms typical | cells ≥ 1 px: fails the 12-20 px recall gate; cells ≥ 2 px: identical set |
| Sparse-grid proposal (NAPA) | **not used** | — | — (would lose tags below `min_tag_px`) |
| NPU proposals + crops (MLTag) | ROI API only | — | not evaluated |

## 10. Temporal tracking (`orion/tracking.h`, `src/tracking.cpp`)

Optional, per camera (`TrackingConfig::enabled`, the dashboard toggle). Most frames run the exact
pipeline only inside windows predicted from the previous frames plus one rotating band of the
image; a hard per-frame work bound keeps the worst frame at the cost of one full-frame detect.

### What is lossless and what is not

| Property | Status |
|---|---|
| Every reported tag is bit-identical (id, hamming, margin, corners, centre, homography) to `Detector::detect()` on the full frame | **Guaranteed** (by construction: a window result is used only when provable, below) |
| No frame costs more than about one full-frame detect | **Guaranteed** by the work bound (`max_frame_work` = 0.85 of the pixels for windows + band + re-search; otherwise the frame is a plain full scan). With the default policy no frame does windows *and* a full frame |
| A tag tracked on the previous frame is never missing if the full frame would find it | **Conditional** (default policy): holds while its image motion stays within the lost-tag re-search neighbourhood of the prediction (`lost_search_px`, 256 px at 1600 px width) and it is provable there; a tag found only unprovably, or whose re-search did not fit the budget, is missing for one frame (the next frame is a full scan). Measured: 0 such misses in 8160 sequence frames (below). `strict_rerun = true` makes it unconditional by re-running the same frame in full, at a large p99 cost |
| New tags (entering, leaving occlusion) appear on the same frame as with full-frame detection | **Not guaranteed**: found by the rotating band or the next full scan. Delay measured below (p95 4 frames, max 8 at 1600x1200) |

### Exact window mode (fast backend, `detect_exact`)

The pipeline runs on the window rounded outwards to the 4-px threshold tile grid; quad fit,
sub-pixel refinement and decoding read the full image in full-frame coordinates, so all float
arithmetic is the same as in a full-frame run. Pixels are only uncertain near the window sides
that are not image edges: there the tile min/max (and therefore the threshold) can differ, and a
component can continue outside. The 4-px band on such sides is forced to "unknown" after
classification. A component staying ≥ 5 px from those bands is then the same pixel set as in the
full frame ("closed"). A cluster (black/white component pair) is **provable** if both are closed,
or if one side A is closed and ≥ 32 px from the bands ("deep") and the other side B is closed or
no other open component touches A (an open component adjacent to a deep A is > 25 px, upstream's
minimum, so it appears as a cluster key; in the full frame it could only be part of B). Points of
a provable cluster are then identical to the full frame's, and so is everything downstream.
Detections from unprovable clusters, from windows that hit a work cap, or overlapping another
same-id detection in the window are returned separately as hints and never reported.
Verification: on the 2000 gate frames every tag whose box + (0.5·side + 40 px) fits a window is
provable and identical (4064/4064); with a 36 px pad 4061; 0 mismatches at any pad.
`test_tracking` checks the same on clutter frames with odd window offsets.

The tracker adds a 40 px pad (4 px band + 32 px deep + tile rounding) to every window.

### Per frame

1. **Full scan** if: disabled; unsupported config (reference backend, `quad_decimate` ≠ 1,
   `quad_sigma` ≠ 0); first frame / after `reset()` / config change; image size change; timestamp
   backwards or gap > `max_frame_gap_us`; a full scan requested by the previous frame; nothing
   tracked; no tracked tag has a velocity yet (one more full scan right after a fresh start —
   a fast new tag cannot be predicted from one sighting); `full_scan_interval` reached.
2. **Windows**: per track, constant-velocity prediction of the four corners from the last two
   sightings (a track seen once uses the median image velocity of the other tracks and also spans
   its last box), grown by `roi_margin`·side + `velocity_margin`·motion + 4·(last observed
   acceleration's displacement) + 40 px, at least `min_roi_px`; merged when the union is not larger
   than the two; tracks predicted fully out of view are expected exits (no window). Windows over
   `max_rois` or `max_roi_area_fraction` → full scan.
3. **Band**: band `k` of `scan_bands` horizontal bands (full width, overlapping by
   `band_overlap_px`), cycling; windows inside the band are dropped. Windows + band over
   `max_frame_work` → full scan (`roi_area`).
4. Run `detect_exact` on windows + band. Every active track predicted in view must be re-found
   among the provable detections (same id, within its match radius). **Lost tracks** get one
   enlarged re-search window each (last + predicted box grown by max(`lost_search_px`, side,
   motion) + pad) as long as the remaining work budget allows. Still missing after that: if seen
   unprovably or not re-searched → full scan on the next frame; if the neighbourhood was searched
   and the tag is not there → it is gone (occluded, left, or not decodable on this frame) and
   coasts (window kept for `max_missed_frames`).
5. Report `filter_and_sort` of the provable detections (exactly `Detector::detect()`'s output for
   those tags); start tracks for new reported tags; unprovable sightings (e.g. a new tag cut by
   the band edge) get a candidate window on the next frame.

Pixel-valued parameters are given for 1600 px width and scale with width/1600. `last_rois()` /
`last_band()` expose the searched geometry (dashboard overlay); `TrackingFrameInfo` gives mode,
reason, pixel fraction, lost tags and re-search windows per frame. Allocation-free after warm-up;
deterministic (independent of thread count); same threading rules as `Detector`.

### Design choices that were measured

* **Lost tag: same-frame full re-run vs bounded re-search.** The first version re-ran the whole
  frame whenever a tracked tag was not provably re-found. In the daemon's bench (1600x1200@60,
  field / clutter / sweep scenes) that *raised* p99 total latency (field 29.0 → 33.2 ms, clutter
  32.4 → 38.6 ms) because such frames cost windows + full frame. With the bounded re-search
  (default), p99 is no worse than tracking off in every scene (daemon bench: field 29.42 → 28.92,
  clutter 33.05 → 32.02, sweep 29.28 → 28.94 ms) and the median drops (detect field 4.86 → 3.40,
  clutter 7.86 → 4.68, sweep 4.91 → 3.58 ms). `orion-eval --sequence` with `strict_rerun=1`:
  280 of 1440 frames re-run, tracker p99 81 ms vs 56 ms off (6 parallel jobs) — kept only as an
  option.
* **Young tracks.** A track seen once had no motion term in its match radius, so on fast motion it
  was never matched again, never got a velocity and every following tracked frame lost it (the
  cause of an 18 % `tag_lost` rate in the daemon's field bench). Fix: young tracks match within the
  re-search radius, predict with the median image velocity, and stale coasting duplicates are
  dropped.
* **Rotating band vs periodic full scan** (`orion-eval --sequence`, 1440 frames, 1600x1200; pixel
  fraction = mean pixels processed / image; delay = new-tag delay in frames):

  | setting | pixel fraction | delay p95 / max | lost |
  |---|---|---|---|
  | 4 bands, 192 px overlap | 0.71 | 2 / 3 | 0 |
  | **6 bands, 128 px (default)** | 0.61¹ | 4 / 8 | 0 |
  | 8 bands, 96 px | 0.59 | 5 / 12 | 0 |
  | 12 bands, 96 px | 0.63 | 5 / 19 | 0 |
  | no band, full scan every 8 frames | 0.57 | 6 / 7 | 0 |
  | no band, full scan every 16 frames | 0.54 | 8 / 15 | 0 |

  ¹ drive/spin/mixed sequences of the 3840-frame run (0.54 including static motion).
  A periodic full scan makes every N-th frame a full-cost frame (p99 = full frame once N < 100);
  the band spreads the same coverage over every frame and keeps the per-frame cost flat, which is
  what the tail-latency goal needs. The band also finds new tags sooner at the same cost.

### Evidence

`orion-eval --sequence` (synthetic motion sequences, 60 fps, 1 ms exposure blur, sweeping
occluder, noise; typical / clutter backgrounds; motions: drive = 4 m/s sideways + 60°/s yaw,
spin = up to 720°/s, mixed = 3 m/s + 450°/s + vertical bumps, static; tags entering and leaving
the view). Ground truth for every frame is `Detector::detect()` on the full frame:

| run (defaults) | frames | tracked | lost (a) | not identical (b) | new-tag delay p50 / p95 / max | pixel fraction |
|---|---|---|---|---|---|---|
| 1600x1200, 4 motions x 2 scenes x 4 seeds | 3840 | 79 % | **0** | **0** | 0 / 4 / 8 frames (133 ms) | 0.54 |
| 1280x720, 3 motions x 2 scenes x 2 seeds | 1440 | 64 % | **0** | **0** | 0 / 3 / 5 | 0.70 |
| 640x480, same | 1440 | 65 % | **0** | **0** | 0 / 3 / 7 | 0.70 |
| 1600x1200, `strict_rerun` | 1440 | 54 % (+19 % re-run) | 0 | 0 | 0 / 2 / 6 | 0.77 |

(a) a tag reported on the previous frame and found by the full frame now, but missing from the
tracked result; (b) a reported tag that differs in any bit from the full-frame detection.
Full-scan frames come from: first frame + one velocity frame per (re)start, nothing tracked,
windows + band over the work bound (fast spin), and full scans requested after an unresolved
lost tag.

Host latency, `orion-bench --tracking`, pinned (`--pin 2` / `--pin 2,3`), 480 frames of a
120-frame sequence played forth and back, off (Detector) and on (TrackingDetector) timed on the
same frames, ms p50 / p95 / p99 / max. These sequence frames are much busier than the bench scenes
of §6 (textured panorama, blur, noise: 47-50 ms typical-sequence full frames on 1 thread vs 2.9 ms for a bench
typical frame), so the ratios, not the absolute numbers, are what carries over:

| scene / motion | threads | off | on | on: tracked frames | tracked |
|---|---|---|---|---|---|
| typical / drive | 1T | 49.4 / 50.6 / 51.0 / 54.1 | 16.6 / 23.8 / 28.1 / 31.4 | 16.6 / 23.8 / 28.1 / 31.4 | 100 % |
| typical / drive | 2T | 25.6 / 26.3 / 26.4 / 26.5 | 9.4 / 13.3 / 15.8 / 17.5 | same | 100 % |
| typical / spin | 1T | 47.7 / 52.5 / 53.9 / 54.3 | 28.2 / 51.8 / 53.4 / 53.9 | 20.6 / 35.8 / 40.3 / 43.0 | 64 % |
| typical / spin | 2T | 24.7 / 27.2 / 27.9 / 28.1 | 15.8 / 26.8 / 27.6 / 28.0 | 11.7 / 19.8 / 22.1 / 24.0 | 64 % |
| typical / mixed | 1T | 46.8 / 49.4 / 50.0 / 50.2 | 24.5 / 48.6 / 49.4 / 49.9 | 22.0 / 34.7 / 40.1 / 41.0 | 81 % |
| typical / mixed | 2T | 24.2 / 25.7 / 26.0 / 26.1 | 13.8 / 25.1 / 25.6 / 25.7 | 12.4 / 19.3 / 22.1 / 22.4 | 81 % |
| typical / static | 1T | 49.6 / 50.5 / 50.8 / 51.2 | 15.3 / 17.3 / 17.5 / 17.8 | same | 100 % |
| typical / static | 2T | 25.3 / 25.9 / 26.7 / 27.6 | 8.7 / 9.8 / 10.1 / 10.6 | same | 100 % |
| clutter / drive | 1T | 28.9 / 31.0 / 31.4 / 31.7 | 11.5 / 17.6 / 19.7 / 29.5 | 11.5 / 17.6 / 19.3 / 25.4 | 99.6 % |
| clutter / drive | 2T | 15.1 / 16.1 / 16.4 / 16.4 | 6.8 / 10.3 / 11.4 / 15.5 | 6.8 / 10.3 / 11.3 / 14.2 | 99.6 % |
| clutter / spin | 1T | 30.3 / 34.9 / 35.4 / 35.6 | 26.5 / 32.2 / 33.9 / 34.8 | 18.7 / 27.0 / 29.1 / 29.4 | 51 % |
| clutter / spin | 2T | 15.8 / 18.1 / 18.3 / 18.4 | 14.2 / 16.7 / 17.8 / 18.3 | 10.6 / 15.4 / 16.4 / 16.8 | 51 % |
| clutter / mixed | 1T | 29.8 / 34.0 / 34.6 / 35.9 | 22.4 / 30.9 / 33.4 / 36.1 | 18.3 / 24.3 / 29.1 / 31.9 | 59 % |
| clutter / mixed | 2T | 16.0 / 18.1 / 18.6 / 19.1 | 12.8 / 16.1 / 17.5 / 18.6 | 10.5 / 13.8 / 16.2 / 17.7 | 59 % |
| clutter / static | 1T | 28.7 / 29.5 / 30.0 / 30.3 | 10.3 / 12.4 / 16.6 / 18.8 | same | 100 % |
| clutter / static | 2T | 15.0 / 15.4 / 15.6 / 15.7 | 6.0 / 7.2 / 9.7 / 10.7 | same | 100 % |

p50, p95 and p99 are lower with tracking on in every row; max is lower or equal (clutter / mixed
1T: 36.1 vs 35.9 ms, within run-to-run noise). No frame exceeded 1.1 x its full-frame time +
0.3 ms (work bound). No fallback (windows + full) frames. Fast spin is the weakest case: windows +
band exceed the work bound on about half the frames, which then run as plain full scans.

**aarch64 instruction counts** (aarch64 build under qemu, same method as §7; 16 frames of a drive
sequence at 1600x1200: 2 full + 14 tracked):

| sequence | full frame | tracked frame | ratio |
|---|---|---|---|
| typical / drive | 201.1 M | 69.2 M | 0.34 |
| clutter / drive | 219.7 M | 95.2 M | 0.43 |

**A76 estimate.** Applying these ratios to §7's per-frame estimates for the bench scenes (2 A76
cores: typical 5.1-7.7 ms, clutter 14.6-21.9 ms) gives tracked frames of about 1.7-2.6 ms
(typical) and 6.3-9.4 ms (clutter). The daemon's field / clutter scenes show smaller savings (mean detect
ratio 0.60-0.70 including the band), i.e. clutter tracked frames 8.8-15.3 ms. Full-scan frames
(first frame, nothing tracked, fast spin over the work bound) still cost a full frame, so
tracking lowers the median and keeps the tail at the full-frame cost; it does not make the
clutter worst case meet 12 ms by itself.

## 11. Pattern-fit detector (experimental, `DetectorConfig::pattern_fit`, default off)

A second full-resolution path for tag36h11 (`dark_quads.cpp`, `pattern_fit.cpp`). It replaces
phases 1-10 of §1; the default path is bit-identical with the option off (`test_xarch_consistency`,
unchanged columns). With another family, `quad_decimate` > 1 or `quad_sigma` ≠ 0 the default path runs.

1. **Dark regions.** Threshold at the midpoint of the 3x3-tile minimum and maximum (same SIMD
   kernels as §3; the contrast floor follows the sampled sensor noise), runs of dark pixels, and
   union-find in fixed 32-row strips joined serially. No boundary points and no clusters: a tag's
   black border is one dark region, and region extents alone reject most candidates.
2. **Quad.** Corners from the region's row extents, then a line fit per side on native pixels, with a
   search range that grows with side length (lens curvature). If the shape is not a quad because
   something dark touches the tag, the four best-supported straight sides are tried.
3. **Decode** as in §1, plus retries with offset thresholds for blurred codes. The correction limit
   (`max_hamming`) is not relaxed.
4. **Pattern fit.** The id gives the colour of every cell, so every black/white cell boundary is a
   measurement (up to 176 instead of the 4 outer edges). Boundaries are located by the area under
   the normalised profile, which symmetric and motion blur do not bias. Robust homography, then a
   cubic displacement per axis (lens curvature) and one shrink term (tone curve after blur). When one
   quadrant disagrees (an occluder holding a corner), the fit is repeated from the other three and
   the better one kept. Tags under 14 px use a small affine fit; above 180 px §4 runs afterwards.
   Boundaries are looked for within 0.4 cells. On a steep tag behind a wide lens they can be bowed
   further than that, which left the corner behind them extrapolated, up to 18 px off. When the
   curvature moves a corner by more than 0.12 cells, the boundaries are measured again around the
   bowed positions until the corners stay put (at most 4 times).

5. **Smeared frames** (`blur_fit.cpp`). Under camera motion neighbouring cells run together; above
   about one cell of travel the border itself turns grey. A full frame is classified once
   (`DarkQuads::inspect`): it is smeared when, along either axis, fewer than 20 % of its strong
   edges make 15/32 of their height within one pixel (sharp frames: 50 % or more). Every other frame
   takes none of the code below, so its result and cost are unchanged. In a smeared frame:
   - the dark threshold is at 5/8 of the local contrast instead of 1/2, which keeps grey borders.
     This asks for 20 strong edges instead of 12: applied to a sharp, noisy frame it loses tags;
   - a code that does not read is un-mixed along one tag axis (a tridiagonal system per row or
     column) and read again. The result counts only if the tag drawn from it matches the image;
   - the decoded tag is drawn with a motion vector and a Gaussian spread, and homography, motion,
     spread and shading (16 unknowns) are fitted to the pixels together. This fit has no lens
     curvature. Below 0.75 cells of motion the pattern fit of step 4 has the better corners and is
     used instead; up to 1 cell it is used when the two are more than 1 px apart. Its covariance includes a term proportional to the motion, because real motion within
     one exposure is not perfectly uniform.
   Exact windows (§10) take the verdict from the whole current frame, so they still match a full run.

**Margin.** Candidates have already passed an outline test, so weaker decodes are still reliable:
`min_decision_margin` is scaled by 1/3 (30 keeps margins ≥ 10). Margins 10 / 15 / 20 / 30 gave
3515 / 3505 / 3465 / 3348 tags on a 1500-frame set, all without a false positive.

**Exact windows.** Thresholds read the real neighbouring tiles and all fits use full-frame
coordinates, so a region that does not touch the window border gives the full frame's bits. Tracking
(§10) works unchanged; `test_tracking --pattern-fit` runs that whole suite on this path.
The daemon still scans every frame in full while this detector runs, because tracking no longer pays:
on simulated drives (1280x800, two threads) a full scan averages 0.34-0.82 ms and a tracked frame
0.39-1.07 ms, and tracking finds 82.7 % of the tags instead of 86.0 % since new ones appear later.

**Covariance.** The propagated covariance of the fit, plus a term along the tag axes for edge spread
beyond that of a sharp edge; without it defocused and motion-blurred tags were claimed twice too
precise. Smeared tags carry the extra term of step 5.

**Accuracy** (the gate set of §5; 8317 tags, 0 false positives and 0 wrong ids on all paths):

| | recall | corners > 2 px | corners > 5 px |
|---|---|---|---|
| upstream | 48.85 % | | |
| default path | 48.86 % | 84 of 16256 | 16 |
| pattern fit | 57.71 % | 10 of 19200 | 0 |

The gate passes against upstream in every bucket; RMSE on tags both found is 0.136 px vs 0.591 px.
On 2000 frames kept out of the tuning of steps 4 and 5 (seed 555001), measuring bowed boundaries again
and the choice between the two fits took unoccluded tags of 60 degrees and more from 0.74 to 0.43 px RMS
(worst corner per tag) and tags with a corner more than 2 px off from 27 to 16, with the same 4812 tags
found. What is left is mostly tilts of 70 degrees and more, and occluded tags.

**Against NAPA 0.6.2** (`min_tag_px=16`, built from source and run through
`tools/napa_compare`). Two 1000-frame sets kept out of all tuning, 8253 tags; Orion at the daemon's
defaults (`max_hamming` 1, margin 30, contrast 25):

| | tags found | RMSE on tags both found (NAPA / pattern fit, per set) | false / wrong id |
|---|---|---|---|
| pattern fit | 4776 | | 0 / 0 |
| NAPA, `max_hamming` 1 | 4591 | 0.44, 0.38 / 0.14, 0.15 px | 0 / 0 |
| NAPA, its default 3 | 4669 | 0.53, 0.44 / 0.14, 0.15 px | 0 / 0 |

Simulated robot drives (`SequenceRenderer` scenes with motion, 3600 frames of 1280x800, 16772 clear
tags of 8 px and up; seeds not used for tuning). Positions come from the daemon's pose solver:

| | tags found | frames with a pose | pose jumps > 10 cm / > 30 cm | false / wrong id |
|---|---|---|---|---|
| pattern fit | 86.0 % | 3131 | 13 / 0 | 0 / 0 |
| default path | 72.7 % | 2773 | 30 / 5 | 0 / 0 |
| NAPA, its default 3 | 83.2 % | 3118 | 35 / 2 | 0 / 0 |

By smear, over the scenes with fast motion (corner RMS on tags all three found):

| smear, cells | found: pattern / default / NAPA | corner RMS, px |
|---|---|---|
| 0.5-1 | 100 / 100 / 100 % | 0.10 / 0.22 / 0.25 |
| 1-1.25 | 99.6 / 96.9 / 99.8 % | 0.13 / 0.41 / 0.30 |
| 1.25-1.5 | 99.5 / 74.7 / 95.1 % | 0.13 / 0.58 / 0.30 |
| 1.5-2 | 59.0 / 11.5 / 40.3 % | 0.15 / 1.19 / 0.66 |

The tags in these drives have a white border 2 cells wide. That matters: smear eats into the border, and
the pattern fit gains more from a wide one than NAPA does. FRC targets are printed with 1 cell of white
(8 1/8 in) on a 10 1/2 in panel, so how a smeared tag looks on a field also depends on what is behind it.
A rerun with new seeds (800 frames of 1280x800 per row, 60-frame drives, about 4400 clear tags, NAPA at its
default `max_hamming` 3 and `min_tag_px=16`), with both borders on the same drives:

| border | tags found: pattern / default / NAPA | 1.5-2 cells of smear | corner RMS on tags all found, px | false / wrong id |
|---|---|---|---|---|
| 2 cells | 80.1 / 74.5 / 77.8 % | 92.9 / 60.3 / 80.8 % | 0.08 / 0.24 / 0.21 | 0 / 0 |
| 1 cell | 76.2 / 72.8 / 77.5 % | 65.4 / 43.3 / 77.2 % | 0.08 / 0.27 / 0.19 | 0 / 0 |

With 1 cell NAPA finds slightly more tags, nearly all of the difference on tags smeared by more than 1.25 cells;
the pattern fit's corners are more accurate either way.

Mean ms per full frame (Ryzen 9 PRO 8945HS, interleaved, median of repeated runs). The first four
scenes are 1600x1304 with NAPA at `max_hamming` 1, the others drives with NAPA at 3:

| scene | pattern 1T | NAPA 1T | default 1T | pattern 2T | NAPA 2T | default 2T |
|---|---|---|---|---|---|---|
| typical | 0.80 | 0.86 | 2.76 | 0.54 | 0.66 | 1.61 |
| clutter | 1.77 | 1.79 | 9.89 | 1.05 | 1.40 | 5.33 |
| far | 0.76 | 0.90 | 2.37 | 0.51 | 0.70 | 1.36 |
| noisy | 0.75 | 0.86 | 2.47 | 0.51 | 0.67 | 1.43 |
| drive: still | 0.55 | 0.60 | | 0.34 | 0.47 | |
| drive: fast | 0.62 | 0.53 | | 0.42 | 0.48 | |
| drive: spin | 0.62 | 0.53 | | 0.42 | 0.48 | |
| drive: bumps | 0.83 | 0.61 | | 0.54 | 0.55 | |
| drive: dark | 0.64 | 0.55 | | 0.40 | 0.45 | |

**Where NAPA is faster:** on one thread when tags are smeared or the frame is dark (above), and under
extreme sensor noise. The noise frames of one blind set take 2.7 ms on average and 8.4 ms at the 98th
percentile on one thread; NAPA takes 1.8 and 2.9, the default path 99 and 118.

**Not measured:** real camera footage and Orange Pi (A76) timing. All images above are synthetic.
