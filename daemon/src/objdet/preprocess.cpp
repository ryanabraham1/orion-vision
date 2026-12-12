#include "objdet/preprocess.h"

#include <algorithm>
#include <cmath>
#include <csetjmp>
#include <cstdio>
#include <cstring>

// clang-format off
#include <jpeglib.h>
#include <jerror.h>
// clang-format on

namespace orion::objdet {

Letterbox Letterbox::make(int src_w, int src_h, int in_w, int in_h, int in_c) {
  Letterbox lb;
  lb.src_w = src_w;
  lb.src_h = src_h;
  lb.in_w = in_w;
  lb.in_h = in_h;
  lb.in_c = in_c;
  if (src_w <= 0 || src_h <= 0 || in_w <= 0 || in_h <= 0) return lb;
  const double s = std::min(double(in_w) / src_w, double(in_h) / src_h);
  lb.new_w = std::clamp(int(std::lround(src_w * s)), 1, in_w);
  lb.new_h = std::clamp(int(std::lround(src_h * s)), 1, in_h);
  lb.pad_x = (in_w - lb.new_w) / 2;
  lb.pad_y = (in_h - lb.new_h) / 2;
  lb.sx = double(lb.new_w) / src_w;
  lb.sy = double(lb.new_h) / src_h;
  return lb;
}

/// Bilinear taps (half-pixel centres, edges clamped) for one source size -> one letterboxed size.
struct Preprocessor::Taps {
  int sw = 0, sh = 0, nw = 0, nh = 0;
  std::vector<int> x0, x1, y0, y1;
  std::vector<uint16_t> wx, wy;   // weight of x1 / y1, 0..256

  void build(int src_w, int src_h, int new_w, int new_h) {
    sw = src_w;
    sh = src_h;
    nw = new_w;
    nh = new_h;
    auto axis = [](int s, int n, std::vector<int>& a, std::vector<int>& b, std::vector<uint16_t>& w) {
      a.resize(size_t(n));
      b.resize(size_t(n));
      w.resize(size_t(n));
      for (int i = 0; i < n; ++i) {
        const double f = std::clamp((i + 0.5) * s / n - 0.5, 0.0, double(s - 1));
        const int i0 = std::min(int(f), s - 1);
        a[size_t(i)] = i0;
        b[size_t(i)] = std::min(i0 + 1, s - 1);
        w[size_t(i)] = uint16_t(std::lround((f - i0) * 256.0));
      }
    };
    axis(sw, nw, x0, x1, wx);
    axis(sh, nh, y0, y1, wy);
  }
};

namespace {

struct ErrMgr {
  jpeg_error_mgr pub;
  jmp_buf jb;
  char msg[JMSG_LENGTH_MAX];
};

void on_error(j_common_ptr cinfo) {
  auto* e = reinterpret_cast<ErrMgr*>(cinfo->err);
  (*cinfo->err->format_message)(cinfo, e->msg);
  longjmp(e->jb, 1);
}

void on_message(j_common_ptr, int) {}   // warnings: the tag pipeline already rejected corrupt frames

inline uint8_t clip8(int v) { return uint8_t(v < 0 ? 0 : v > 255 ? 255 : v); }

inline int lerp1(int a, int b, int w) { return (a * (256 - w) + b * w + 128) >> 8; }

/// BT.601 limited range, the conversion OpenCV applies to UVC YUV frames.
inline void yuv_to_rgb(int y, int u, int v, uint8_t* rgb) {
  const int c = 298 * (y - 16) + 128, d = u - 128, e = v - 128;
  rgb[0] = clip8((c + 409 * e) >> 8);
  rgb[1] = clip8((c - 100 * d - 208 * e) >> 8);
  rgb[2] = clip8((c + 516 * d) >> 8);
}

}  // namespace

struct Preprocessor::Jpeg {
  jpeg_decompress_struct cinfo{};
  ErrMgr err{};
  std::vector<JSAMPROW> rows;
  Jpeg() {
    cinfo.err = jpeg_std_error(&err.pub);
    err.pub.error_exit = on_error;
    err.pub.emit_message = on_message;
    jpeg_create_decompress(&cinfo);
  }
  ~Jpeg() { jpeg_destroy_decompress(&cinfo); }
};

Preprocessor::Preprocessor() : taps_(std::make_unique<Taps>()) {}
Preprocessor::~Preprocessor() = default;

const Preprocessor::Taps& Preprocessor::taps(int src_w, int src_h, const Letterbox& lb) {
  Taps& t = *taps_;
  if (t.sw != src_w || t.sh != src_h || t.nw != lb.new_w || t.nh != lb.new_h) t.build(src_w, src_h, lb.new_w, lb.new_h);
  return t;
}

void Preprocessor::pad(const Letterbox& lb, uint8_t* dst) {
  const size_t row = size_t(lb.in_w) * size_t(lb.in_c);
  if (lb.pad_y > 0) std::memset(dst, kPadValue, row * size_t(lb.pad_y));
  const int bottom = lb.pad_y + lb.new_h;
  if (bottom < lb.in_h) std::memset(dst + row * size_t(bottom), kPadValue, row * size_t(lb.in_h - bottom));
  const size_t left = size_t(lb.pad_x) * size_t(lb.in_c);
  const size_t right_at = size_t(lb.pad_x + lb.new_w) * size_t(lb.in_c);
  if (left == 0 && right_at == row) return;
  for (int y = lb.pad_y; y < bottom; ++y) {
    uint8_t* r = dst + row * size_t(y);
    if (left) std::memset(r, kPadValue, left);
    if (right_at < row) std::memset(r + right_at, kPadValue, row - right_at);
  }
}

// The resize is done in two passes. Vertical first: the two source rows are blended over their
// whole width into one row (a plain loop the compiler vectorizes); then the horizontal pass reads
// two neighbours per output pixel from that row. Half the table lookups of a 4-tap bilinear, and
// most of the arithmetic in SIMD.
const uint8_t* Preprocessor::vblend(const uint8_t* r0, const uint8_t* r1, int wy, size_t n) {
  if (wy == 0 || r0 == r1) return r0;
  if (row_.size() < n) row_.resize(n);
  uint8_t* t = row_.data();
  const int w0 = 256 - wy;
  for (size_t i = 0; i < n; ++i) t[i] = uint8_t((r0[i] * w0 + r1[i] * wy + 128) >> 8);
  return t;
}

void Preprocessor::gray(const uint8_t* src, int stride, const Letterbox& lb, uint8_t* dst) {
  pad(lb, dst);
  const Taps& t = taps(lb.src_w, lb.src_h, lb);
  const int c = lb.in_c;
  const size_t row = size_t(lb.in_w) * size_t(c);
  const bool copy = lb.new_w == lb.src_w && lb.new_h == lb.src_h;
  const int* x0 = t.x0.data();
  const int* x1 = t.x1.data();
  const uint16_t* wx = t.wx.data();
  for (int y = 0; y < lb.new_h; ++y) {
    uint8_t* o = dst + row * size_t(lb.pad_y + y) + size_t(lb.pad_x) * size_t(c);
    const uint8_t* r0 = src + size_t(t.y0[size_t(y)]) * size_t(stride);
    const uint8_t* r1 = src + size_t(t.y1[size_t(y)]) * size_t(stride);
    if (copy) {
      if (c == 1) {
        std::memcpy(o, r0, size_t(lb.new_w));
      } else {
        for (int x = 0; x < lb.new_w; ++x)
          for (int k = 0; k < c; ++k) o[x * c + k] = r0[x];
      }
      continue;
    }
    const uint8_t* v = vblend(r0, r1, t.wy[size_t(y)], size_t(lb.src_w));
    if (c == 1) {
      for (int x = 0; x < lb.new_w; ++x) o[x] = uint8_t(lerp1(v[x0[x]], v[x1[x]], wx[x]));
    } else if (c == 3) {
      for (int x = 0; x < lb.new_w; ++x) {
        const uint8_t g = uint8_t(lerp1(v[x0[x]], v[x1[x]], wx[x]));
        o[x * 3] = g;
        o[x * 3 + 1] = g;
        o[x * 3 + 2] = g;
      }
    } else {
      for (int x = 0; x < lb.new_w; ++x) {
        const uint8_t g = uint8_t(lerp1(v[x0[x]], v[x1[x]], wx[x]));
        for (int k = 0; k < c; ++k) o[x * c + k] = g;
      }
    }
  }
}

void Preprocessor::rgb(const uint8_t* src, int w, int h, int stride, const Letterbox& lb, uint8_t* dst) {
  pad(lb, dst);
  const Taps& t = taps(w, h, lb);
  const int c = lb.in_c;
  const size_t row = size_t(lb.in_w) * size_t(c);
  const bool copy = lb.new_w == w && lb.new_h == h;
  const int* x0 = t.x0.data();
  const int* x1 = t.x1.data();
  const uint16_t* wx = t.wx.data();
  for (int y = 0; y < lb.new_h; ++y) {
    uint8_t* o = dst + row * size_t(lb.pad_y + y) + size_t(lb.pad_x) * size_t(c);
    const uint8_t* r0 = src + size_t(t.y0[size_t(y)]) * size_t(stride);
    const uint8_t* r1 = src + size_t(t.y1[size_t(y)]) * size_t(stride);
    if (copy && c == 3) {
      std::memcpy(o, r0, size_t(w) * 3);
      continue;
    }
    const uint8_t* v = vblend(r0, r1, t.wy[size_t(y)], size_t(w) * 3);
    for (int x = 0; x < lb.new_w; ++x) {
      const int a = x0[x] * 3, b = x1[x] * 3, f = wx[x];
      const int r = lerp1(v[a], v[b], f);
      const int g = lerp1(v[a + 1], v[b + 1], f);
      const int bl = lerp1(v[a + 2], v[b + 2], f);
      if (c == 3) {
        o[x * 3] = uint8_t(r);
        o[x * 3 + 1] = uint8_t(g);
        o[x * 3 + 2] = uint8_t(bl);
      } else {
        const uint8_t l = uint8_t((77 * r + 150 * g + 29 * bl + 128) >> 8);
        for (int k = 0; k < c; ++k) o[x * c + k] = l;
      }
    }
  }
}

bool Preprocessor::jpeg(const uint8_t* data, size_t bytes, const Letterbox& lb, uint8_t* dst, std::string* err) {
  if (!data || bytes < 4 || data[0] != 0xFF || data[1] != 0xD8) {
    if (err) *err = "not a JPEG";
    return false;
  }
  if (!jpeg_) jpeg_ = std::make_unique<Jpeg>();
  Jpeg& j = *jpeg_;
  if (setjmp(j.err.jb)) {
    if (err) *err = std::string("jpeg: ") + j.err.msg;
    jpeg_abort_decompress(&j.cinfo);
    return false;
  }
  jpeg_mem_src(&j.cinfo, data, static_cast<unsigned long>(bytes));
  jpeg_read_header(&j.cinfo, TRUE);
  if (int(j.cinfo.image_width) != lb.src_w || int(j.cinfo.image_height) != lb.src_h) {
    if (err) *err = "jpeg size does not match the camera mode";
    jpeg_abort_decompress(&j.cinfo);
    return false;
  }
  // Smallest of the 1/8, 1/4, 1/2, 1/1 scales that still covers the letterboxed size: the IDCT
  // does the downscale (and its low-pass) almost for free, and these four are the ones
  // libjpeg-turbo has SIMD code for (3/8, 5/8, ... run in plain C and are slower than 1/1). The
  // resize below does the rest (< 2x).
  int m = 8;
  for (int k : {1, 2, 4}) {
    const int w = (lb.src_w * k + 7) / 8, h = (lb.src_h * k + 7) / 8;
    if (w >= lb.new_w && h >= lb.new_h) {
      m = k;
      break;
    }
  }
  j.cinfo.scale_num = unsigned(m);
  j.cinfo.scale_denom = 8;
  const bool want_gray = lb.in_c == 1 || j.cinfo.num_components == 1;
  j.cinfo.out_color_space = want_gray ? JCS_GRAYSCALE : JCS_RGB;
  j.cinfo.dct_method = JDCT_IFAST;
  j.cinfo.do_fancy_upsampling = FALSE;
  jpeg_start_decompress(&j.cinfo);
  const int ow = int(j.cinfo.output_width), oh = int(j.cinfo.output_height);
  const int oc = int(j.cinfo.output_components);
  const size_t stride = size_t(ow) * size_t(oc);
  if (scratch_.size() < stride * size_t(oh)) scratch_.resize(stride * size_t(oh));
  j.rows.resize(size_t(oh));
  for (int y = 0; y < oh; ++y) j.rows[size_t(y)] = scratch_.data() + stride * size_t(y);
  while (j.cinfo.output_scanline < j.cinfo.output_height) {
    JDIMENSION n = jpeg_read_scanlines(&j.cinfo, j.rows.data() + j.cinfo.output_scanline,
                                       j.cinfo.output_height - j.cinfo.output_scanline);
    if (n == 0) break;
  }
  jpeg_finish_decompress(&j.cinfo);
  if (oc == 3) {
    rgb(scratch_.data(), ow, oh, int(stride), lb, dst);
  } else {
    // Gray source of a size other than the camera mode: use a letterbox for that size with the
    // same placement.
    Letterbox g = lb;
    g.src_w = ow;
    g.src_h = oh;
    gray(scratch_.data(), int(stride), g, dst);
  }
  return true;
}

bool Preprocessor::yuv(const uint8_t* src, size_t bytes, PixelFormat fmt, int stride, const Letterbox& lb,
                       uint8_t* dst) {
  const int w = lb.src_w, h = lb.src_h;
  if (w <= 0 || h <= 0 || (w & 1)) return false;
  int ystep, yoff, uoff, voff;
  const uint8_t* uv_plane = nullptr;
  switch (fmt) {
    case PixelFormat::YUYV: ystep = 2, yoff = 0, uoff = 1, voff = 3; break;
    case PixelFormat::UYVY: ystep = 2, yoff = 1, uoff = 0, voff = 2; break;
    case PixelFormat::NV12: ystep = 1, yoff = 0, uoff = 0, voff = 1; break;
    default: return false;
  }
  if (fmt == PixelFormat::NV12) {
    if (stride < w || bytes < size_t(stride) * size_t(h) + size_t(stride) * size_t((h + 1) / 2)) return false;
    uv_plane = src + size_t(stride) * size_t(h);
  } else if (stride < 2 * w || bytes < size_t(stride) * size_t(h - 1) + size_t(2 * w)) {
    return false;
  }
  pad(lb, dst);
  const Taps& t = taps(w, h, lb);
  const int c = lb.in_c;
  const size_t row = size_t(lb.in_w) * size_t(c);
  const size_t luma_bytes = size_t(w) * size_t(ystep);
  const int* x0 = t.x0.data();
  const int* x1 = t.x1.data();
  const uint16_t* wx = t.wx.data();
  for (int y = 0; y < lb.new_h; ++y) {
    uint8_t* o = dst + row * size_t(lb.pad_y + y) + size_t(lb.pad_x) * size_t(c);
    const int ya = t.y0[size_t(y)], yb = t.y1[size_t(y)];
    // Packed formats: the vertical blend covers the chroma bytes of the row too.
    const uint8_t* v = vblend(src + size_t(ya) * size_t(stride), src + size_t(yb) * size_t(stride), t.wy[size_t(y)],
                              luma_bytes);
    // Chroma: nearest sample horizontally (it is subsampled already, and the model input is
    // smaller still).
    const uint8_t* cr = uv_plane ? uv_plane + size_t(ya / 2) * size_t(stride) : v;
    const int cstep = uv_plane ? 2 : 4;
    if (c != 3) {
      for (int x = 0; x < lb.new_w; ++x) {
        const int luma = lerp1(v[x0[x] * ystep + yoff], v[x1[x] * ystep + yoff], wx[x]);
        // Limited-range luma to full range, like the colour conversion does.
        const uint8_t g = clip8((298 * (luma - 16) + 128) >> 8);
        for (int k = 0; k < c; ++k) o[x * c + k] = g;
      }
      continue;
    }
    for (int x = 0; x < lb.new_w; ++x) {
      const int a = x0[x];
      const int luma = lerp1(v[a * ystep + yoff], v[x1[x] * ystep + yoff], wx[x]);
      const uint8_t* q = cr + (a >> 1) * cstep;
      yuv_to_rgb(luma, q[uoff], q[voff], o + x * 3);
    }
  }
  return true;
}

}  // namespace orion::objdet
