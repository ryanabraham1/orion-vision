# orion-npu — third-party components

`orion-npu` contains no third-party code. It is plain C against the C library.

| Component | Version | License | Where | Use |
|-----------|---------|---------|-------|-----|
| Rockchip RKNN runtime (`librknnrt.so`) | 2.3.2, pinned (`packaging/fetch-rknn-runtime.sh`, SHA-256 `d31fc19c…bac738e8`); any 1.4 .. 2.x works | Rockchip's own licence (closed source, not an open-source licence; `LICENSE` of `airockchip/rknn-toolkit2` at tag `v2.3.2`) | **not in this repository and not linked**, but **redistributed unmodified in the release package and the SD-card image** (`lib/librknnrt.so`, installed to `/opt/orion/lib`), with Rockchip's licence text next to it (`librknnrt.LICENSE.txt`). `scripts/package.sh` downloads both from Rockchip's repository when a release is built (`ORION_BUNDLE_RKNN_RUNTIME=0` builds without). Loaded at run time with `dlopen` | runs the model on the NPU |

Notes:

* Rockchip's licence text for the runtime is a copyright statement and a warranty disclaimer; it
  neither grants nor forbids redistribution in so many words. Shipping the library in releases is
  a decision of the project owner (2026-12); PhotonVision's releases for these boards ship the
  same library. Anyone who passes an Orion release or image on passes Rockchip's library on
  with it, under Rockchip's terms, not under Orion's MIT licence.
* `src/rknn_abi.h` is our own declaration of the part of the runtime's C interface the worker
  calls (function signatures, constants, struct layouts), written from the published interface.
  Rockchip's `rknn_api.h` is not copied into this repository. `tests/abi_check.c` compares our
  declarations with the real header when a developer supplies one
  (`-DORION_RKNN_API_HEADER=...`).
* The post-processing (YOLO decoding, NMS, in `daemon/src/objdet/`) is written from the tensor
  layouts Rockchip's model export produces, as documented in `docs/OBJECT_DETECTION.md`. No code
  was taken from PhotonVision's `rknn_jni` (GPL-3.0) or from Rockchip's model zoo examples.
* `tests/mock_rknnrt.c` is our own stand-in for the runtime, used by tests only and never shipped.
* No model files are in this repository. Models are the user's own files, uploaded at run time.
