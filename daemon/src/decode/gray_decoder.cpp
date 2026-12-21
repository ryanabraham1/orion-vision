#include "decode/gray_decoder.h"

#include <cstring>

#include "core/time.h"
#include "decode/yuv.h"

namespace orion {

GrayDecoder::GrayDecoder(const std::string& jpeg_decoder, int jpeg_threads)
    : jpeg_(make_luma_decoder(jpeg_decoder, jpeg_threads)) {}

DecodeError GrayDecoder::decode(SourceFrame& f, FramePool& pool, FrameRef& out, std::string& err) {
  const int64_t t0 = mono_us();
  const int w = f.width, h = f.height;
  if (w <= 0 || h <= 0 || !f.data) {
    err = "empty frame";
    return DecodeError::Corrupt;
  }
  if (f.bytes == 0) {
    err = "zero-length frame";
    return DecodeError::Corrupt;
  }
  const size_t gray_bytes = size_t(w) * size_t(h);
  if (gray_bytes > pool.buffer_bytes()) {
    err = "frame larger than the negotiated mode";
    return DecodeError::WrongSize;
  }
  out = pool.acquire();
  if (!out) {
    err = "gray pool exhausted";
    return DecodeError::PoolExhausted;
  }
  FrameBuf& b = *out.get();
  b.meta.width = w;
  b.meta.height = h;
  b.meta.stride = w;
  switch (f.format) {
    case PixelFormat::MJPG: {
      if (!jpeg_->decode(f.data, f.bytes, b.data, w, w, h, &err)) {
        out.reset();
        return err.find("does not match") != std::string::npos ? DecodeError::WrongSize : DecodeError::Corrupt;
      }
      break;
    }
    case PixelFormat::YUYV:
    case PixelFormat::UYVY: {
      const int stride = f.stride > 0 ? f.stride : w * 2;
      if (stride < w * 2 || f.bytes < size_t(stride) * size_t(h - 1) + size_t(w) * 2) {
        out.reset();
        err = "short frame (" + std::to_string(f.bytes) + " bytes)";
        return DecodeError::WrongSize;
      }
      if (f.format == PixelFormat::YUYV) yuyv_to_gray(f.data, stride, b.data, w, w, h);
      else uyvy_to_gray(f.data, stride, b.data, w, w, h);
      break;
    }
    case PixelFormat::GREY:
    case PixelFormat::NV12: {
      const int stride = f.stride > 0 ? f.stride : w;
      const size_t need = size_t(stride) * size_t(h - 1) + size_t(w);
      if (stride < w || f.bytes < need) {
        out.reset();
        err = "short frame (" + std::to_string(f.bytes) + " bytes)";
        return DecodeError::WrongSize;
      }
      if (f.zc_release && f.readable >= need + 64) {
        // Zero copy: the luma plane is used in place; the source buffer is returned when the
        // last reference to this gray frame is dropped.
        b.ext_data = f.data;
        b.ext_release = f.zc_release;
        b.ext_ctx = f.zc_ctx;
        b.ext_index = f.index;
        b.meta.stride = stride;
        f.zc_taken = true;
      } else {
        for (int y = 0; y < h; ++y) std::memcpy(b.data + size_t(y) * size_t(w), f.data + size_t(y) * size_t(stride), size_t(w));
      }
      break;
    }
    default:
      out.reset();
      err = "unsupported pixel format";
      return DecodeError::Unsupported;
  }
  b.meta.decode_us = uint32_t(mono_us() - t0);
  return DecodeError::None;
}

}  // namespace orion
