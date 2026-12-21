#include "decode/jpeg.h"

#include <csetjmp>
#include <cstdio>
#include <cstring>

// clang-format off
#include <jpeglib.h>
#include <jerror.h>
#include <turbojpeg.h>
// clang-format on

#include "core/log.h"
#include "decode/specjpeg.h"

namespace orion {

namespace {

struct ErrMgr {
  jpeg_error_mgr pub;
  jmp_buf jb;
  char msg[JMSG_LENGTH_MAX];
  int warnings;
};

void on_error(j_common_ptr cinfo) {
  auto* e = reinterpret_cast<ErrMgr*>(cinfo->err);
  (*cinfo->err->format_message)(cinfo, e->msg);
  longjmp(e->jb, 1);
}

void on_message(j_common_ptr cinfo, int level) {
  // level -1 = warning (e.g. corrupt data / premature end). Count them: truncated frames give
  // a warning and gray fill, which we reject rather than feed garbage to the detector.
  // "Extraneous bytes before marker" is common and harmless on UVC cameras; ignore it.
  if (level < 0 && cinfo->err->msg_code != JWRN_EXTRANEOUS_DATA) {
    auto* e = reinterpret_cast<ErrMgr*>(cinfo->err);
    if (e->warnings++ == 0) (*cinfo->err->format_message)(cinfo, e->msg);
  }
}

class TurboLumaDecoder final : public JpegLumaDecoder {
 public:
  TurboLumaDecoder() {
    cinfo_.err = jpeg_std_error(&err_.pub);
    err_.pub.error_exit = on_error;
    err_.pub.emit_message = on_message;
    jpeg_create_decompress(&cinfo_);
  }
  ~TurboLumaDecoder() override { jpeg_destroy_decompress(&cinfo_); }

  bool header(const uint8_t* jpeg, size_t size, int& w, int& h) override {
    if (!jpeg || size < 4) return false;
    if (setjmp(err_.jb)) {
      jpeg_abort_decompress(&cinfo_);
      return false;
    }
    jpeg_mem_src(&cinfo_, jpeg, static_cast<unsigned long>(size));
    if (jpeg_read_header(&cinfo_, TRUE) != JPEG_HEADER_OK) {
      jpeg_abort_decompress(&cinfo_);
      return false;
    }
    w = int(cinfo_.image_width);
    h = int(cinfo_.image_height);
    jpeg_abort_decompress(&cinfo_);
    return true;
  }

  bool decode(const uint8_t* jpeg, size_t size, uint8_t* dst, int dst_stride, int width, int height,
              std::string* err) override {
    if (!jpeg || size < 4 || jpeg[0] != 0xFF || jpeg[1] != 0xD8) {
      if (err) *err = size == 0 ? "empty frame" : "not a JPEG (no SOI)";
      return false;
    }
    if (rows_.size() != size_t(height) || rows_base_ != dst || rows_stride_ != dst_stride) {
      rows_.resize(size_t(height));   // only when geometry changes (not per frame)
      for (int y = 0; y < height; ++y) rows_[size_t(y)] = dst + size_t(y) * size_t(dst_stride);
      rows_base_ = dst;
      rows_stride_ = dst_stride;
    }
    err_.warnings = 0;
    if (setjmp(err_.jb)) {
      if (err) *err = std::string("jpeg: ") + err_.msg;
      jpeg_abort_decompress(&cinfo_);
      return false;
    }
    jpeg_mem_src(&cinfo_, jpeg, static_cast<unsigned long>(size));
    jpeg_read_header(&cinfo_, TRUE);
    if (int(cinfo_.image_width) != width || int(cinfo_.image_height) != height) {
      if (err) *err = "jpeg size " + std::to_string(cinfo_.image_width) + "x" + std::to_string(cinfo_.image_height) +
                      " does not match mode " + std::to_string(width) + "x" + std::to_string(height);
      jpeg_abort_decompress(&cinfo_);
      return false;
    }
    // Luma only: for YCbCr input libjpeg marks the chroma components as not needed, so their
    // entropy data is skipped and no chroma IDCT / upsampling / colour conversion runs.
    cinfo_.out_color_space = JCS_GRAYSCALE;
    cinfo_.dct_method = JDCT_ISLOW;   // accurate; SIMD-accelerated in libjpeg-turbo
    cinfo_.do_fancy_upsampling = FALSE;
    jpeg_start_decompress(&cinfo_);
    while (cinfo_.output_scanline < cinfo_.output_height) {
      JDIMENSION n = jpeg_read_scanlines(&cinfo_, rows_.data() + cinfo_.output_scanline,
                                         cinfo_.output_height - cinfo_.output_scanline);
      if (n == 0) break;
    }
    jpeg_finish_decompress(&cinfo_);
    if (err_.warnings > 0) {
      if (err) *err = std::string("corrupt jpeg: ") + err_.msg;
      return false;
    }
    return true;
  }
  const char* name() const override { return "libjpeg-turbo"; }

 private:
  jpeg_decompress_struct cinfo_{};
  ErrMgr err_{};
  std::vector<JSAMPROW> rows_;
  uint8_t* rows_base_ = nullptr;
  int rows_stride_ = 0;
};

// The two-core decoder in front of libjpeg-turbo. A frame it does not accept (not baseline JPEG,
// or damaged) is decoded again by libjpeg-turbo, whose verdict stands: no frame libjpeg-turbo
// accepts is lost, and a damaged frame costs one extra parse. (The other direction is tested, not
// proven: of 30,000 damaged streams it accepted none that libjpeg-turbo rejects.)
class ParallelLumaDecoder final : public JpegLumaDecoder {
 public:
  explicit ParallelLumaDecoder(int threads) : fast_(options(threads)), two_(threads > 1) {}

  bool header(const uint8_t* jpeg, size_t size, int& w, int& h) override { return turbo_.header(jpeg, size, w, h); }

  bool decode(const uint8_t* jpeg, size_t size, uint8_t* dst, int dst_stride, int width, int height,
              std::string* err) override {
    if (!bypass_) {
      if (fast_.decode(jpeg, size, dst, dst_stride, width, height, nullptr) == specjpeg::Result::Ok) {
        declined_ = 0;
        return true;
      }
    }
    const bool ok = turbo_.decode(jpeg, size, dst, dst_stride, width, height, err);
    // A camera whose every frame is declined (progressive JPEG, say) would pay for two decodes
    // per frame: stop trying. A new decoder is made when the camera is reopened or reconfigured.
    if (ok && !bypass_ && ++declined_ >= kMaxDeclined) {
      bypass_ = true;
      log::warn("jpeg: the parallel decoder declined {} frames in a row that libjpeg-turbo decoded; "
                "using libjpeg-turbo for this camera", kMaxDeclined);
    }
    return ok;
  }
  const char* name() const override { return two_ ? "parallel (2 threads)" : "parallel (1 thread)"; }

 private:
  static specjpeg::Options options(int threads) {
    specjpeg::Options o;
    o.threads = threads > 1 ? 2 : 1;
    return o;
  }
  static constexpr int kMaxDeclined = 30;
  specjpeg::Decoder fast_;
  const bool two_;
  TurboLumaDecoder turbo_;
  int declined_ = 0;
  bool bypass_ = false;
};

}  // namespace

std::unique_ptr<JpegLumaDecoder> make_turbo_luma_decoder() { return std::make_unique<TurboLumaDecoder>(); }

std::unique_ptr<JpegLumaDecoder> make_parallel_luma_decoder(int threads) {
  if (!specjpeg::Decoder::available()) return nullptr;
  return std::make_unique<ParallelLumaDecoder>(threads);
}

// Hardware JPEG decode hook. A Rockchip MPP backend would dlopen("librockchip_mpp.so.1"), create
// an MPP_VIDEO_CodingMJPEG decoder, import the V4L2 buffer as an external DMA buffer and return
// the Y plane of the NV12 output. Not implemented: the software path meets the ≤ 4 ms budget
// on an A76 core for luma-only decode, and the hardware path needs real hardware to validate.
std::unique_ptr<JpegLumaDecoder> make_hw_luma_decoder() { return nullptr; }

std::unique_ptr<JpegLumaDecoder> make_luma_decoder(const std::string& kind, int threads) {
  if (kind == "parallel") {
    if (auto par = make_parallel_luma_decoder(threads)) return par;
  }
  if (auto hw = make_hw_luma_decoder()) return hw;
  return make_turbo_luma_decoder();
}

JpegEncoder::JpegEncoder() { tj_ = tjInitCompress(); }
JpegEncoder::~JpegEncoder() {
  if (tj_) tjDestroy(static_cast<tjhandle>(tj_));
}

bool JpegEncoder::encode_gray(const uint8_t* src, int w, int h, int stride, int quality, std::vector<uint8_t>& out) {
  if (!tj_) return false;
  unsigned long cap = tjBufSize(w, h, TJSAMP_GRAY);
  if (out.size() < cap) out.resize(cap);
  unsigned char* buf = out.data();
  unsigned long size = cap;
  int r = tjCompress2(static_cast<tjhandle>(tj_), src, w, stride, h, TJPF_GRAY, &buf, &size, TJSAMP_GRAY, quality,
                      TJFLAG_NOREALLOC | TJFLAG_FASTDCT);
  if (r != 0) return false;
  out.resize(size);   // shrink logical size; capacity retained
  return true;
}

}  // namespace orion
