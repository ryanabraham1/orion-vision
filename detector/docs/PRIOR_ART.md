# Prior art: NAPA, MLTag, PhotonVision

What we studied, what we took, what we did not take and why. All three are GPL-3.0 (NAPA,
PhotonVision) or GPL-licensed PhotonVision pull requests (MLTag). **No code was copied,
translated or linked.** The table below was written from NAPA's README, `docs/how-it-works.md` and
its published benchmark tables. Since then NAPA 0.6.2 has been built from source and run on our
frames (`tools/napa_compare`, `docs/FUTURE_STRATEGIES.md`, `DESIGN.md` §11), and its C source was read
while working on `DetectorConfig::pattern_fit`. That binary is local only: no NAPA source or binary
is in this repository or shipped. Everything listed as "adopted" below is our own design and code,
written from the idea, and kept only where it passes our accuracy gate.

Evidence comes from three tools in this directory:

* **Gate**: `orion-eval --gate` over the 2000-frame synthetic dataset (8317 tags; lens
  pinhole 70° / 55° / wide 100° with distortion; clean, clutter, defocus, exposure, JPEG,
  lighting, low contrast, motion, noise, occlusion; size and tilt buckets). Fast must not be worse
  than reference in any bucket (recall −0.2 %, false positives, wrong ids, corner RMSE +0.01 px).
* **Differential**: `test_robust_differential`, 2000 random scenes / 6991 tags, per-tag comparison (0 divergences either way; scenes are rendered identically on every platform).
* **Bench**: `orion-bench`, 1600x1200, per-stage p50 / p95 (host Ryzen 9 8945HS; ARM numbers
  are instruction counts under qemu, see `DESIGN.md` §7).

## Decision on the sparse-grid candidate search

**Not used.** The detector runs the exact full-resolution pipeline on every pixel; there is no
sparse-grid proposal stage, no `min_tag_px`, and no mode in which small or far tags can be
skipped. Following the agreed order (exact path first; sparse grid only if the exact path cannot
meet the target, then opt-in with full-resolution fallback and quantified loss):

* Typical scene (1600x1200): exact path estimated at **5.1-7.7 ms on 2 A76 cores** (35.4 M
  instructions / frame). Meets ≤ 8 ms, with little margin at the pessimistic end.
* Clutter scene: estimated **14.6-21.9 ms on 2 A76 cores** (108.6 M instructions / frame). The
  ≤ 12 ms target is **probably not met**.
* Real ARM data point (GitHub CI, Neoverse-V3, 2 vCPU, before the exact tie-order fix): typical
  306.7 fps 1T / 499 fps 2T, clutter 170.5 fps 2T. A V3 is a much wider, faster core than an A76,
  so this bounds the A76 from above only.

(The exact upstream tie order, needed for platform-independent results identical to upstream,
raised the estimate from 4.1-6.2 / 11.6-17.4 ms; see `DESIGN.md` §2 item 2 and §7.)

The estimate's uncertainty (IPC 1.2-1.8 assumed, no hardware available) is larger than the miss,
so we have not built the sparse-grid mode yet: it is the only change on the table that costs
accuracy, and the decision should be made on a measured Orange Pi 5 number (`orion-bench
--scene clutter --threads 2 --pin 4,5`). If the measurement confirms the miss, the design we would
build is in "If the sparse grid is needed" below. The numbers for that mode do not exist yet;
nothing here claims them.

## NAPA techniques

| # | NAPA technique | Status | Evidence / reason |
|---|---|---|---|
| 1 | **Sparse grid of samples** (every ¾ cell at `min_tag_px`, coarser grids for big tags), full-resolution work only on candidates | **Not adopted** (see above) | It is lossy by construction below `min_tag_px`: NAPA's own table shows the default (`min_tag_px=22`) is 0.315 ms but drops tags vs `min_tag_px=16` (5519 vs 5521 on their corpus; on Spectrum's Orin, ~13 % fewer sightings at the default). Our gate requires no recall loss in the 8-12 px and 12-20 px buckets, where the reference finds 5.2 % and 50.3 % of tags. |
| 2 | **Skip flat tiles**, contrast bar rising with measured noise | **Adopted, exact variant** (`contrast_floor_from_margin`, default on) | We only skip regions whose contrast is below the lowest contrast a tag can have and still reach `min_decision_margin` (floor = 0.6·margin/(1+2·sharpening) = 12 DN at defaults), so it cannot drop a reportable tag. Gate: PASS with it on (all buckets). Not noise-adaptive: a noise-scaled bar would drop low-contrast tags the reference reports (`scenario/low_contrast` bucket). Timing: typical 1600x1200 frame 54.8 → 2.6 ms, clutter 37.8 → 10.1 ms (1 thread, host; boundary points 1.11 M → 0.056 M typical). |
| 3 | **SIMD row thresholding, runs from bitmasks, union-find on runs** (cost ∝ runs) | **Adopted, independently designed** | Same idea as our `threshold.cpp` (fused per 32-row strip: tile min/max, 3x3 dilation, classify 64 px per iteration into bitmasks, runs, union-find on runs, upstream connectivity: white 8-, black 4-connected). Bit-exact with upstream's segmentation, including upstream's union-find behaviour in the first and last image columns. Typical: threshold+CCL 0.6 ms 1T host. |
| 4 | **Diagonal-contact check / `split_touching`** for touching tags | Not adopted | Changes connectivity vs upstream (would change the detection set on non-calibration scenes). FRC tags never touch. |
| 5 | **Early rejection of impossible blobs** (size, aspect, overall darkness) before fitting | Not adopted beyond upstream's own checks | Upstream's cluster-size, area, convexity and critical-angle checks are kept exactly. Extra heuristic rejects were not gate-tested; quad fitting already rejects wrong-polarity clusters before the angle sort (no division), which removes about half of all clusters cheaply. |
| 6 | **Loose decode once, before refinement** | **Implemented, disabled** (`DecodeParams::prefilter`) | Trial decode (hamming + 2, `DecodeTable::any_within`) on the unrefined quad. Restricted to cells ≥ 2 px: identical detection set, ~0.1 ms / frame saved — too small to justify the risk. Allowed on cells ≥ 1 px: **fails the gate** in the 12-20 px bucket (unrefined corners mis-sample tiny cells). |
| 7 | **Edge measurement at full resolution, line fit with outlier rejection, gradient centre / midpoint crossing** | **Adopted in a different form** (our sub-pixel stage 1) | We fit a 2-D blurred-step model (logistic, per-edge blur, levels, Huber weights, saturation censoring) to bilinear samples on an edge-aligned grid, then intersect. Gate: all-tag corner RMSE **0.402 px vs 0.666** reference; p50 0.069 vs 0.139; wide-100° lens RMSE 0.44 vs 1.03. Cost 0.47 ms / frame (typical, 1T). |
| 8 | **Bowed sides** (wide lenses) | **Adopted** | Edges ≥ 48 px get a quadratic bow term, with a straight-line fallback if the sag is implausible. 250+ px bucket RMSE 0.81 px vs 1.87 reference (p50 0.074 vs 0.303). |
| 9 | Sides cut by the frame (partial tags) | Not adopted | Upstream needs four visible sides; we keep upstream's detection set. Would add detections the reference does not have; not a priority for localisation (partial tags have poor geometry). |
| 10 | Regrow small fragmented tags | Not adopted | Changes the detection set; no evidence it is needed at decimate 1. |
| 11 | Grey quiet zone retry / side one cell out | Not adopted | Same reason. |
| 12 | **Clipped exposure, blur and tone curves: measure the shrink, shift sides back** | **Adopted, independently designed** (sub-pixel stage 2) | A gamma-encoded blurred edge is biased towards black, so tags read small. Not identifiable from one edge (tone and offset are collinear), so we fit a three-edge model across quiet zone / border / first white cell where the code has a white cell next to the border followed by a black one, and move each edge by the measured per-side shrink. Gate effect when added: corner p50 0.108 → 0.068 px, RMSE 0.39 → 0.355 px. Gated off when blur is too large for the cell size. |
| 13 | Dedup across grids by centre distance + containment | N/A | Single full-resolution pass; upstream's overlap dedup kept. |
| 14 | ID lookup tolerating 3 bit errors (9-bit block tables) | Not adopted | FRC default is `max_hamming` 1 (PhotonVision uses 0). 3-bit correction raises the false-positive rate; our wrong-id count must stay at the reference's (0 on the gate). |
| 15 | Measured sensor noise per region | Not adopted | See #2 — would be lossy on low-contrast tags. |

## MLTag (Code Orange 3476, PhotonVision PRs #2410 / #2604)

An NPU-run YOLO model proposes tag boxes; the CPU AprilTag detector reads only those crops
(large close tags downscaled to ~200 px). Reported ~2x on their robot, 50-60 fps at 1280x800.

**Not adopted as a default** (a learned proposal can miss tags, and recall is not measurable on
our gate without the model), but **supported by the API**: `Detector::detect(image, rois, n, out)`
runs the exact pipeline inside given rectangles, with results identical to the full-frame run for
tags fully inside an ROI (`tests/test_api.cpp`). The RK3588's NPU could host such a proposer; that
would be the natural lossy-but-fast mode if the A76 measurement misses, competing with the sparse
grid below. Not evaluated.

## Temporal tracking (ROI windows from previous frames)

Searching only around where tags were last seen is a standard speed-up for fiducial tracking, and
MLTag's crop approach above is the learned variant of the same idea. None of the three projects
was the source of our design (`DESIGN.md` §10), and no code or text from them was used. What differs from
the usual "detect in crops" approach, and why:

* **Exactness.** Typical ROI detection re-runs the detector on a crop (often resized), so a tag's
  threshold tiles, components and therefore corners differ from the full-frame result, and tags
  near the crop edge can be lost or distorted silently. Ours runs on the window with the
  full-frame tile grid and full-frame coordinates, and only reports detections whose clusters it
  can *prove* identical to the full frame (unknown border band + closed / deep components).
  Reported tags are bit-identical to full-frame detection; unprovable ones are never reported.
* **Bounded cost.** Crop-based trackers usually fall back to the full frame when a track is lost,
  which makes that frame cost crops + full frame. Our first version did the same and it raised p99
  latency in the daemon bench (field 29.0 → 33.2 ms). The default now re-searches a bounded
  neighbourhood inside a per-frame work budget and defers any full scan to the next frame, so no
  frame costs more than one full-frame detect.
* **Coverage for new tags** comes from a rotating band rather than periodic full frames (flat
  per-frame cost; measured trade-off in `DESIGN.md` §10).

What is not lossless: new tags can appear up to a few frames later than with full-frame
detection (p95 4, max 8 frames at 1600x1200 in `orion-eval --sequence`). A tracked tag can be
missed only if it moves further than the re-search neighbourhood in one frame (0 cases measured);
`strict_rerun` removes even that.

## PhotonVision

Its AprilTag defaults (decimate 1, blur 0, refine_edges on, hamming 0, decision margin 35, 4
threads) are reproduced in our evaluation with both backends:

| Setting (gate dataset, 2000 frames, 8317 tags) | recall | FP | wrong id | corner RMSE | p50 | p95 |
|---|---|---|---|---|---|---|
| fast, PhotonVision defaults¹ | 47.25 % | 0 | 0 | **0.386 px** | 0.068 | 0.437 |
| reference (upstream), PhotonVision defaults | 47.25 % | 0 | 0 | 0.658 px | 0.139 | 0.982 |
| — JPEG scenario only: fast / reference | 59.65 / 59.65 % | 0 / 0 | 0 / 0 | **0.268 / 0.660 px** | 0.059 / 0.095 | 0.285 / 0.894 |
| fast, our defaults (hamming 1, margin 30) | 48.86 % | 0 | 0 | 0.402 px | 0.069 | 0.462 |
| reference, WPILib default decimate 2 | 36.60 % | 0 | 0 | 0.765 px | 0.134 | 1.155 |

¹ Measured before the final sub-pixel fallback change (gate RMSE with our defaults moved
0.406 → 0.402 px with it); recall rows are unaffected.

With PhotonVision's settings the two backends find exactly the same tags (0 differences in any
bucket). The WPILib-default row loses small tags almost entirely (12-20 px: 6.9 % vs 50.3 %
recall; 8-12 px: 0.07 % vs 5.2 %). It finds 6 more of the 218 tags ≥ 250 px than either
full-resolution backend (82.1 % vs 79.4 %). JPEG is the camera's native transport and is weighted
heavily: on JPEG frames the fast backend's corners are 2.5x more accurate (RMSE) and 1.6x (p50)
than upstream's, at the same recall.

## NAPA's published numbers vs ours (not like for like)

| | NAPA (README, i7-12700H, 1 core, their corpus) | Orion fast (Ryzen 8945HS host, 1 thread, 1600x1200) |
|---|---|---|
| median latency | 0.315 ms (default `min_tag_px=22`), 0.569 ms (`min_tag_px=16`) | 2.9 ms typical, 10.1 ms clutter (p50) |
| upstream full resolution on the same machine | 54.6 ms median (173x NAPA default, 96x `min_tag_px=16`) | 97 ms typical, 66 ms clutter (33x / 6.5x slower than fast) |
| recall | 5519/5521 (default), 5521/5521 (16 px) | identical to upstream AprilTag at decimate 1 (bit-identical quads; 1 extra tag of 8317 from the contrast floor) |
| corner error | median / p95 worst-corner 0.017 / 0.080 px | p50 / p95 per-corner 0.069 / 0.46 px over all conditions (0.057 / 0.29 px clean), RMSE 0.40 px |

Their corpus, resolution and error metric differ from ours (worst-corner of matched tags vs our
per-corner over 8317 tags including motion blur, occlusion and wide lenses), so the corner columns
are not comparable; NAPA's latency advantage comes from not processing most pixels, which is the
sparse-grid trade-off above. Spectrum's Chief Delphi report on an Orin (NAPA default 0.48 ms,
`min_tag_px=16` 2.38 ms, AprilTag decimate 1 20.8 ms on 4 threads, −13 % sightings at the default
`min_tag_px`) is consistent with that: NAPA at an accuracy-preserving setting is ~5x slower than
its default.

## If the sparse grid is needed

Only if the Orange Pi 5 measurement misses the clutter budget. Design (not built):

* Opt-in `DetectorConfig` mode, clearly named (e.g. `proposal = SparseGrid`), default off.
* Proposal: our own threshold on a ¾-cell grid at a configured `min_tag_px`, blobs → candidate
  rectangles, then the **exact** pipeline inside those rectangles (the existing ROI path), so every
  reported corner is computed exactly as today.
* Full-resolution fallback: every Nth frame, and any frame with no / low-margin detections, runs
  the exact full-frame path; tags seen in the fallback seed ROIs for the next frames.
* Report: recall by size / distance / tilt / blur bucket, corner error, false positives vs the
  reference on the gate dataset, plus sightings lost per second of a moving-robot sequence.
