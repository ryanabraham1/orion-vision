// Model input preparation: letterbox a camera frame (gray, MJPEG or raw YUV) into the model's
// uint8 NHWC input, written straight into the memory shared with the NPU worker.
#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

#include "core/frame_pool.h"

namespace orion::objdet {

/// Aspect-preserving fit of a src_w x src_h image into the in_w x in_h model input, centred, the
/// rest padded (as PhotonVision does). Coordinates here are continuous: pixel i spans [i, i+1).
struct Letterbox {
  int src_w = 0, src_h = 0, in_w = 0, in_h = 0, in_c = 3;
  int new_w = 0, new_h = 0, pad_x = 0, pad_y = 0;
  double sx = 1, sy = 1;   // model pixels per image pixel

  static Letterbox make(int src_w, int src_h, int in_w, int in_h, int in_c);
  /// Model-input coordinates -> image coordinates.
  void to_image(float mx, float my, float& ix, float& iy) const {
    ix = float((double(mx) - pad_x) / sx);
    iy = float((double(my) - pad_y) / sy);
  }
  bool operator==(const Letterbox&) const = default;
};

constexpr uint8_t kPadValue = 114;

class Preprocessor {
 public:
  Preprocessor();
  ~Preprocessor();
  Preprocessor(const Preprocessor&) = delete;
  Preprocessor& operator=(const Preprocessor&) = delete;

  /// Gray image -> input (copied to every channel when the model has three).
  void gray(const uint8_t* src, int stride, const Letterbox& lb, uint8_t* dst);
  /// Packed RGB image of any size showing the whole frame -> input (3-channel models).
  void rgb(const uint8_t* src, int w, int h, int stride, const Letterbox& lb, uint8_t* dst);
  /// Colour JPEG -> input. Decoded at the smallest DCT scale that still covers the letterboxed
  /// size, so a 1600x1200 frame for a 640x640 model is decoded at 800x600.
  bool jpeg(const uint8_t* data, size_t bytes, const Letterbox& lb, uint8_t* dst, std::string* err);
  /// Raw YUV (YUYV, UYVY, NV12; BT.601 limited range, as OpenCV converts them) -> input.
  bool yuv(const uint8_t* src, size_t bytes, PixelFormat fmt, int stride, const Letterbox& lb, uint8_t* dst);

 private:
  struct Taps;
  struct Jpeg;
  const Taps& taps(int src_w, int src_h, const Letterbox& lb);
  void pad(const Letterbox& lb, uint8_t* dst);
  const uint8_t* vblend(const uint8_t* r0, const uint8_t* r1, int wy, size_t n);

  std::unique_ptr<Taps> taps_;
  std::unique_ptr<Jpeg> jpeg_;
  std::vector<uint8_t> scratch_, row_;
};

}  // namespace orion::objdet
