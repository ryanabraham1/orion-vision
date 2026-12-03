#include "doctest.h"

#include <random>

#include "decode/gray_decoder.h"
#include "decode/jpeg.h"
#include "decode/yuv.h"

using namespace hyperion;

TEST_CASE("yuyv/uyvy -> gray (SIMD path matches scalar reference)") {
  for (int w : {2, 14, 16, 30, 32, 66, 1600}) {
    const int h = 3;
    std::vector<uint8_t> yuyv(size_t(w) * h * 2 + 64), uyvy(size_t(w) * h * 2 + 64), g1(size_t(w) * h), g2(size_t(w) * h);
    std::mt19937 rng(w);
    for (auto& v : yuyv) v = uint8_t(rng());
    for (size_t i = 0; i + 1 < yuyv.size(); i += 2) {
      uyvy[i] = yuyv[i + 1];
      uyvy[i + 1] = yuyv[i];
    }
    yuyv_to_gray(yuyv.data(), w * 2, g1.data(), w, w, h);
    uyvy_to_gray(uyvy.data(), w * 2, g2.data(), w, w, h);
    bool ok = true;
    for (int y = 0; y < h; ++y)
      for (int x = 0; x < w; ++x) {
        uint8_t ref = yuyv[size_t(y) * w * 2 + size_t(x) * 2];
        ok &= g1[size_t(y) * w + x] == ref && g2[size_t(y) * w + x] == ref;
      }
    CHECK(ok);
  }
}

TEST_CASE("jpeg: luma-only decode round trip; corrupt / truncated / wrong-size rejected") {
  const int w = 320, h = 240;
  std::vector<uint8_t> img(size_t(w) * h);
  for (int y = 0; y < h; ++y)
    for (int x = 0; x < w; ++x) img[size_t(y) * w + x] = uint8_t((x * 3 + y * 5) & 0xff);
  JpegEncoder enc;
  std::vector<uint8_t> jpg;
  REQUIRE(enc.encode_gray(img.data(), w, h, w, 95, jpg));
  auto dec = make_turbo_luma_decoder();
  int W, H;
  REQUIRE(dec->header(jpg.data(), jpg.size(), W, H));
  CHECK(W == w);
  std::vector<uint8_t> out(size_t(w) * h);
  std::string err;
  REQUIRE(dec->decode(jpg.data(), jpg.size(), out.data(), w, w, h, &err));
  int maxd = 0;
  for (size_t i = 0; i < out.size(); ++i) maxd = std::max(maxd, std::abs(int(out[i]) - int(img[i])));
  CHECK(maxd < 12);
  // truncated
  CHECK_FALSE(dec->decode(jpg.data(), jpg.size() / 2, out.data(), w, w, h, &err));
  // zero length
  CHECK_FALSE(dec->decode(jpg.data(), 0, out.data(), w, w, h, &err));
  // wrong expected size
  CHECK_FALSE(dec->decode(jpg.data(), jpg.size(), out.data(), w, w + 16, h, &err));
  // corrupted entropy data: either rejected or (rarely) decodes, but never crashes
  std::mt19937 rng(1);
  for (int k = 0; k < 50; ++k) {
    auto bad = jpg;
    for (int i = 0; i < 20; ++i) bad[size_t(200 + rng() % (bad.size() - 202))] ^= uint8_t(1 + rng() % 255);
    (void)dec->decode(bad.data(), bad.size(), out.data(), w, w, h, &err);
  }
  // garbage header
  std::vector<uint8_t> junk(1000, 0x55);
  CHECK_FALSE(dec->header(junk.data(), junk.size(), W, H));
}

TEST_CASE("gray decoder: pool exhaustion and wrong-size raw frames are reported, not crashed") {
  const int w = 64, h = 48;
  FramePool pool;
  pool.init(1, size_t(w) * h);
  GrayDecoder d;
  std::vector<uint8_t> yuyv(size_t(w) * h * 2 + 64, 128);
  SourceFrame f;
  f.data = yuyv.data();
  f.bytes = size_t(w) * h * 2;
  f.readable = yuyv.size();
  f.format = PixelFormat::YUYV;
  f.width = w;
  f.height = h;
  f.stride = w * 2;
  FrameRef a, b;
  std::string err;
  CHECK(d.decode(f, pool, a, err) == DecodeError::None);
  CHECK(d.decode(f, pool, b, err) == DecodeError::PoolExhausted);
  a.reset();
  f.bytes = size_t(w) * h;   // short frame
  CHECK(d.decode(f, pool, b, err) == DecodeError::WrongSize);
  f.bytes = 0;
  CHECK(d.decode(f, pool, b, err) != DecodeError::None);
}
