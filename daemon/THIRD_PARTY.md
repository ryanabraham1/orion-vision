# oriond — third-party components

All dependencies are permissively licensed and pinned. Vendored sources live in
`daemon/third_party/` with their license files next to them; OpenCV and libjpeg-turbo are built
from pinned release tarballs by `scripts/bootstrap-deps.sh` and linked statically.

| Component | Version | License | Where | Use |
|-----------|---------|---------|-------|-----|
| cpp-httplib | 0.18.3 | MIT | `third_party/httplib/` (single header) | HTTP API, dashboard, MJPEG / SSE streaming |
| nlohmann/json | 3.11.3 | MIT | `third_party/nlohmann/` (single header) | config, API and NT4 control-message JSON |
| miniz | 3.0.0 (single-file release; `MZ_VERSION` reports the zlib-compatible "11.0.2") | MIT | `third_party/miniz/` | config export / import zips (`/system/export`, `/system/import`, in memory); recording downloads use our own streaming store-only writer in `src/http/http_server.cpp` |
| doctest | 2.4.11 | MIT | `third_party/doctest/` | unit tests only (not linked into `oriond`) |
| OpenCV (core, imgproc, calib3d; objdetect via `calib/`) | 4.12.0 | Apache-2.0 | `.deps/src/opencv-4.12.0`, static | calibration solve, undistortion helpers, preview resize |
| libjpeg-turbo (TurboJPEG API; libjpeg API in `src/objdet/preprocess.cpp`) | 3.1.0 | BSD-3-Clause / IJG / zlib | `.deps/src/libjpeg-turbo-3.1.0`, static | MJPEG decode (DC-scaled and full), preview and recording JPEG encode, reduced-size colour decode for object detection |

The AprilTag detector (`detector/`, see its own notes) and the calibration library (`calib/`,
see `calib/THIRD_PARTY.md`) are first-party components of this repository.

Object detection (`src/objdet/`) is first-party code. The neural network runs in Rockchip's
closed-source runtime inside the separate `orion-npu` process; `oriond` neither links nor loads
it (see `npu/THIRD_PARTY.md`).

Field layouts in `resources/fields/` are the FRC AprilTag field layouts in the WPILib JSON
format (as distributed with WPILib `apriltag`, BSD-3-Clause).

Test-only Python packages (`.deps/py/venv`, not shipped): requests (Apache-2.0), pyntcore
2026.2.2 (BSD-3-Clause), numpy (BSD-3-Clause), opencv-python-headless (Apache-2.0),
imageio-ffmpeg 0.8.2 (BSD-2-Clause; bundles an ffmpeg binary, LGPL/GPL, used only to verify
recordings in tests, never shipped or linked).
