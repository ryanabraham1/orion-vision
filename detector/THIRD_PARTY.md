# Third-party code in `detector/`

The detector library (`libhyperion_detect`) links no third-party library other than the
vendored AprilTag sources below and the C/C++ runtime + pthreads. It does **not** depend on
OpenCV. No GPL / LGPL code is included or linked.

| Component | Where | Version | Licence | Used by |
|---|---|---|---|---|
| AprilTag 3 (AprilRobotics/apriltag) | `third_party/apriltag/` | v3.4.5, commit `94be783968e5091bcc9972c72c84fd63efce2935` | BSD 2-Clause (`third_party/apriltag/LICENSE.md`) | Reference backend (built unmodified); tag-family code tables used by both backends |
| libjpeg-turbo | not vendored; found via CMake (`.deps/host`, `.deps/arm64`) | as installed | IJG + BSD-3-Clause + zlib | **Test/eval tools only** (`hyperion_synth`: JPEG degradation of synthetic frames). Optional; never linked into the library |

## AprilTag

`third_party/apriltag/VERSION` lists the subset kept (core detector, tag36h11 / tag16h5 /
tag25h9, `common/`). The files are byte-identical to upstream; nothing is patched. For
platform-independent results, the reference-backend target force-includes our own header
`src/portable_libm/upstream_libm.h` (`-include`, C sources of `hyperion_apriltag_upstream` only),
which redirects `atan2f / sinf / cosf / atan2 / sin / cos / exp` to `src/detmath.h` via macros;
the upstream files themselves are unchanged (verify with a diff against the commit above). The fast
backend (`src/fast/`) is our own code. Where it re-implements upstream algorithms
(`fit_quad`, `refine_edges`, `quad_decode`, quick decode) it follows the upstream maths so the
decision margins and quad geometry mean the same thing; that code is written fresh in C++ for
allocation-free, multi-threaded use and is covered by the same BSD-2 notice as a derived work.

## Prior art studied but not used as code

* **NAPA** (`zwatx/NAPA`, GPL-3.0). Read for ideas only (its README / docs / published benchmark
  numbers). No NAPA code was copied, translated or linked, and the clone was never built or added
  to this repository. What we took and rejected is recorded in `docs/PRIOR_ART.md`.
* **PhotonVision** (GPL-3.0). Only its default AprilTag settings (decimate 1, blur 0,
  refine_edges, hamming 0, decision margin 35) were read, to reproduce them in our evaluation.

## Own code that replaces libm

`src/detmath.h` (portable exp / log / sin / cos / tan / atan2 / acos / hypot / pow) and the
renderer's PRNG transforms (`tools/synth/prng.h`) are written for this project (Cody-Waite
argument reduction, Taylor / atanh series, Box-Muller); no third-party code is included.
