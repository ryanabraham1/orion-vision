// JPEG luma-only decode (libjpeg-turbo, JCS_GRAYSCALE: chroma IDCT and upsampling are skipped)
// and gray JPEG encode (preview / recording of raw cameras).
#pragma once

#include <cstddef>
#include <cstdint>
#include <memory>
#include <string>
#include <vector>

namespace orion {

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

/// Two-core software decoder for baseline MJPEG (decode/specjpeg.h, docs/PARALLEL_JPEG.md). Pixels
/// are identical to libjpeg-turbo's, and libjpeg-turbo still decides every frame this decoder does
/// not accept, so no frame is lost that libjpeg-turbo alone would have decoded. Returns nullptr
/// where it cannot run (x86-64 without AVX2).
/// `threads` is 2, or 1 to run the same decoder on the calling thread only (a camera with one CPU).
std::unique_ptr<JpegLumaDecoder> make_parallel_luma_decoder(int threads = 2);

/// Decoder for a camera. `kind` is CameraConfig::jpeg_decoder: "turbo" (hardware if present, else
/// libjpeg-turbo) or "parallel" (the two-core decoder where it can run, else as "turbo").
std::unique_ptr<JpegLumaDecoder> make_luma_decoder(const std::string& kind = "turbo", int threads = 2);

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

}  // namespace orion
