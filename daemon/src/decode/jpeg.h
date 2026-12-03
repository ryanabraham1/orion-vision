// JPEG luma-only decode (libjpeg-turbo, JCS_GRAYSCALE: chroma IDCT and upsampling are skipped)
// and gray JPEG encode (preview / recording of raw cameras).
#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace hyperion {

/// Backend interface so a hardware decoder (e.g. Rockchip MPP via dlopen) can be dropped in.
class JpegLumaDecoder {
 public:
  virtual ~JpegLumaDecoder() = default;
  /// Read the frame dimensions from the JPEG header. False if not a parseable JPEG.
  virtual bool header(const uint8_t* jpeg, size_t size, int& width, int& height) = 0;
  /// Decode the luma plane into `dst` (exactly width x height, `dst_stride` bytes per row).
  /// Returns false (with `err`) for corrupt / truncated data or a size mismatch; never crashes.
  virtual bool decode(const uint8_t* jpeg, size_t size, uint8_t* dst, int dst_stride, int width, int height,
                      std::string* err) = 0;
  virtual const char* name() const = 0;
};

/// libjpeg-turbo software decoder. Handles UVC MJPEG frames without DHT (standard tables).
std::unique_ptr<JpegLumaDecoder> make_turbo_luma_decoder();

/// Optional hardware backend. Returns nullptr unless a backend is compiled in and its library can
/// be dlopen()ed at runtime. (Rockchip MPP: not implemented yet — see decode/jpeg.cpp.)
std::unique_ptr<JpegLumaDecoder> make_hw_luma_decoder();

/// Best available decoder (hardware if present, else libjpeg-turbo).
std::unique_ptr<JpegLumaDecoder> make_luma_decoder();

class JpegEncoder {
 public:
  JpegEncoder();
  ~JpegEncoder();
  JpegEncoder(const JpegEncoder&) = delete;
  JpegEncoder& operator=(const JpegEncoder&) = delete;
  /// Encode an 8-bit gray image. `out` capacity is reused across calls.
  bool encode_gray(const uint8_t* src, int width, int height, int stride, int quality, std::vector<uint8_t>& out);

 private:
  void* tj_ = nullptr;
};

}  // namespace hyperion
