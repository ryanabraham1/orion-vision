// Preview JPEG encoding for the MJPEG stream and snapshots (runs on HTTP/background threads, only
// while someone is watching). Optional server-side tag overlay.
#pragma once

#include <cstdint>
#include <vector>

#include "core/frame_pool.h"
#include "decode/jpeg.h"
#include "pipeline/camera_pipeline.h"

namespace hyperion {

struct PreviewOptions {
  int scale = 2;          // integer downscale (1 = full resolution)
  int quality = 70;
  bool overlay = false;
};

/// Encode `gray` (optionally downscaled, with the tags of `result` drawn when it belongs to the
/// same frame size) into `out`. `scratch` is reused between calls.
bool encode_preview(const FrameRef& gray, const FrameResultData* result, const PreviewOptions& opt, JpegEncoder& enc,
                    std::vector<uint8_t>& scratch, std::vector<uint8_t>& out);

}  // namespace hyperion
