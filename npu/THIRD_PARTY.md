# orion-npu — third-party components

`orion-npu` contains no third-party code. It is plain C against the C library.

| Component | Version | License | Where | Use |
|-----------|---------|---------|-------|-----|
| Rockchip RKNN runtime (`librknnrt.so`) | 2.3.2 pinned for the download (`packaging/fetch-rknn-runtime.sh`, SHA-256 `d31fc19c…bac738e8`); any 1.4 .. 2.x works | Rockchip's own licence (closed source; `LICENSE` of `airockchip/rknn-toolkit2`) | **not in this repository and not linked.** Loaded at run time with `dlopen` from `/opt/orion/lib` or the system. Downloaded on the coprocessor by `packaging/install.sh`; inside a release only when it was built with `ORION_BUNDLE_RKNN_RUNTIME=1` | runs the model on the NPU |

Notes:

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
