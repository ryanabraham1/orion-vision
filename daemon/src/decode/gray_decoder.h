// SourceFrame (any supported pixel format) -> 8-bit gray FrameRef from a pool. GREY / NV12 are
// zero-copy when the source buffer has the detector's 64-byte over-read padding.
#pragma once

#include <memory>
#include <string>

#include "camera/source.h"
#include "core/frame_pool.h"
#include "decode/jpeg.h"

namespace orion {

enum class DecodeError { None, PoolExhausted, Corrupt, WrongSize, Unsupported };

class GrayDecoder {
 public:
  /// `jpeg_decoder`: CameraConfig::jpeg_decoder (see make_luma_decoder). The parallel decoder's
  /// second thread inherits the calling thread's CPU affinity and priority; pass `jpeg_threads`
  /// = 1 when that affinity is a single CPU.
  explicit GrayDecoder(const std::string& jpeg_decoder = "turbo", int jpeg_threads = 2);
  /// Decode `f` into a pooled gray buffer. For zero-copy formats sets f.zc_taken (the gray ref
  /// then owns the source buffer). Fills meta width/height/stride/decode_us.
  DecodeError decode(SourceFrame& f, FramePool& pool, FrameRef& out, std::string& err);
  const char* jpeg_backend() const { return jpeg_->name(); }

 private:
  std::unique_ptr<JpegLumaDecoder> jpeg_;
};

}  // namespace orion
