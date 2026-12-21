#include "doctest.h"

#include <algorithm>
#include <cstring>
#include <random>

#include "decode/gray_decoder.h"
#include "decode/jpeg.h"
#include "decode/specjpeg.h"
#include "decode/yuv.h"

#include <turbojpeg.h>

using namespace orion;

namespace {

// A camera-like picture: smooth background, hard edges, some sensor noise. Big enough at the sizes
// used below for the two-thread path of the parallel decoder (it needs 8 KB of entropy data).
std::vector<uint8_t> test_rgb(int w, int h, uint32_t seed) {
  std::vector<uint8_t> rgb(size_t(w) * h * 3);
  std::mt19937 rng(seed);
  for (int y = 0; y < h; ++y)
    for (int x = 0; x < w; ++x) {
      int v = 60 + (x * 90) / w + (y * 50) / h;
      if (((x / 37) + (y / 29) + int(seed)) % 3 == 0) v = 230 - v;   // blocks with sharp edges
      v += int(rng() % 13) - 6;
      uint8_t* p = &rgb[(size_t(y) * w + x) * 3];
      p[0] = uint8_t(std::clamp(v + int(rng() % 9), 0, 255));
      p[1] = uint8_t(std::clamp(v, 0, 255));
      p[2] = uint8_t(std::clamp(v - 20 + (x % 64), 0, 255));
    }
  return rgb;
}

std::vector<uint8_t> encode_rgb(const std::vector<uint8_t>& rgb, int w, int h, int subsamp, int quality, int restart_blocks,
                                bool progressive = false) {
  tjhandle tj = tj3Init(TJINIT_COMPRESS);
  REQUIRE(tj != nullptr);
  tj3Set(tj, TJPARAM_SUBSAMP, subsamp);
  tj3Set(tj, TJPARAM_QUALITY, quality);
  tj3Set(tj, TJPARAM_RESTARTBLOCKS, restart_blocks);
  tj3Set(tj, TJPARAM_PROGRESSIVE, progressive ? 1 : 0);
  unsigned char* buf = nullptr;
  size_t size = 0;
  REQUIRE(tj3Compress8(tj, rgb.data(), w, 0, h, TJPF_RGB, &buf, &size) == 0);
  std::vector<uint8_t> out(buf, buf + size);
  tj3Free(buf);
  tj3Destroy(tj);
  return out;
}

}  // namespace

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

TEST_CASE("jpeg: the parallel decoder gives libjpeg-turbo's pixels (subsampling, restart markers, odd sizes)") {
  if (!specjpeg::Decoder::available()) return;   // x86-64 without AVX2
  CHECK(specjpeg::Decoder::idct_self_test(20000));
  auto turbo = make_turbo_luma_decoder();
  auto par2 = make_parallel_luma_decoder(2);
  auto par1 = make_parallel_luma_decoder(1);
  REQUIRE(par2);
  REQUIRE(par1);
  CHECK(std::string(par2->name()) == "parallel (2 threads)");
  struct Case {
    int w, h, subsamp, quality, restart;
  };
  const Case cases[] = {
      {640, 480, TJSAMP_422, 90, 0},  {640, 480, TJSAMP_420, 92, 0},  {640, 480, TJSAMP_444, 85, 0},
      {640, 480, TJSAMP_GRAY, 90, 0}, {637, 451, TJSAMP_422, 90, 0},  {629, 467, TJSAMP_420, 75, 0},
      {640, 480, TJSAMP_422, 90, 40}, {637, 451, TJSAMP_420, 95, 7},  {1600, 1304, TJSAMP_422, 90, 0},
      {64, 48, TJSAMP_422, 90, 0},    {17, 9, TJSAMP_420, 90, 0},     {640, 480, TJSAMP_422, 50, 0},
  };
  int n = 0;
  for (const Case& c : cases) {
    std::vector<uint8_t> ref(size_t(c.w) * c.h), out(ref.size());
    for (uint32_t frame = 0; frame < 4; ++frame) {   // several in a row: the split point adapts between frames
      const auto jpg = encode_rgb(test_rgb(c.w, c.h, frame + uint32_t(n)), c.w, c.h, c.subsamp, c.quality, c.restart);
      std::string err;
      REQUIRE(turbo->decode(jpg.data(), jpg.size(), ref.data(), c.w, c.w, c.h, &err));
      std::fill(out.begin(), out.end(), uint8_t(0x55));
      REQUIRE(par2->decode(jpg.data(), jpg.size(), out.data(), c.w, c.w, c.h, &err));
      CHECK(out == ref);
      std::fill(out.begin(), out.end(), uint8_t(0xAA));
      REQUIRE(par1->decode(jpg.data(), jpg.size(), out.data(), c.w, c.w, c.h, &err));
      CHECK(out == ref);
    }
    ++n;
  }
  // The two-thread path really ran on the large frame (not just the single-thread fallback).
  {
    specjpeg::Decoder d;
    const int w = 1600, h = 1304;
    const auto jpg = encode_rgb(test_rgb(w, h, 99), w, h, TJSAMP_422, 90, 0);
    std::vector<uint8_t> out(size_t(w) * h);
    REQUIRE(d.decode(jpg.data(), jpg.size(), out.data(), w, w, h) == specjpeg::Result::Ok);
    CHECK(d.stats().speculated);
  }
}

TEST_CASE("jpeg: the parallel decoder hands what it does not accept to libjpeg-turbo") {
  if (!specjpeg::Decoder::available()) return;
  const int w = 640, h = 480;
  auto turbo = make_turbo_luma_decoder();
  auto par = make_parallel_luma_decoder(2);
  REQUIRE(par);
  std::vector<uint8_t> ref(size_t(w) * h), out(ref.size());
  std::string err;
  // Progressive JPEG is not supported by the fast path. More frames than the limit after which
  // it stops trying, then a baseline frame again.
  const auto prog = encode_rgb(test_rgb(w, h, 5), w, h, TJSAMP_420, 90, 0, true);
  {
    specjpeg::Decoder d;
    CHECK(d.decode(prog.data(), prog.size(), out.data(), w, w, h) == specjpeg::Result::Unsupported);
  }
  REQUIRE(turbo->decode(prog.data(), prog.size(), ref.data(), w, w, h, &err));
  for (int i = 0; i < 40; ++i) {
    std::fill(out.begin(), out.end(), uint8_t(i));
    REQUIRE(par->decode(prog.data(), prog.size(), out.data(), w, w, h, &err));
    CHECK(out == ref);
  }
  const auto base = encode_rgb(test_rgb(w, h, 6), w, h, TJSAMP_422, 90, 0);
  REQUIRE(turbo->decode(base.data(), base.size(), ref.data(), w, w, h, &err));
  REQUIRE(par->decode(base.data(), base.size(), out.data(), w, w, h, &err));
  CHECK(out == ref);

  // Damaged frames: accepted or rejected exactly as libjpeg-turbo does, and the usual checks.
  auto par2 = make_parallel_luma_decoder(2);
  std::mt19937 rng(7);
  int accepted = 0, rejected = 0;
  for (int k = 0; k < 300; ++k) {
    auto bad = base;
    const size_t body = 700;
    switch (k % 4) {
      case 0: bad.resize(body + rng() % (bad.size() - body)); break;                            // truncated
      case 1: bad[body + rng() % (bad.size() - body)] ^= uint8_t(1u << (rng() % 8)); break;      // one bit
      case 2: {                                                                                  // a burst
        size_t a = body + rng() % (bad.size() - body), len = std::min<size_t>(bad.size() - a, 1 + rng() % 600);
        for (size_t i = 0; i < len; ++i) bad[a + i] = uint8_t(rng());
        break;
      }
      default: {                                                                                 // bytes lost
        size_t a = body + rng() % (bad.size() - body - 4), len = std::min<size_t>(bad.size() - a - 2, 1 + rng() % 300);
        bad.erase(bad.begin() + long(a), bad.begin() + long(a + len));
      }
    }
    const bool t = turbo->decode(bad.data(), bad.size(), ref.data(), w, w, h, &err);
    const bool p = par2->decode(bad.data(), bad.size(), out.data(), w, w, h, &err);
    CHECK(t == p);
    (t ? accepted : rejected)++;
  }
  CHECK(rejected > 100);   // the test did damage them
  CHECK_FALSE(par2->decode(base.data(), 0, out.data(), w, w, h, &err));
  CHECK_FALSE(par2->decode(base.data(), base.size(), out.data(), w, w + 16, h, &err));
  CHECK(err.find("does not match") != std::string::npos);
}

TEST_CASE("gray decoder: jpegDecoder selects the JPEG backend") {
  CHECK(std::string(GrayDecoder().jpeg_backend()) == "libjpeg-turbo");
  CHECK(std::string(GrayDecoder("turbo").jpeg_backend()) == "libjpeg-turbo");
  if (!specjpeg::Decoder::available()) return;
  CHECK(std::string(GrayDecoder("parallel").jpeg_backend()) == "parallel (2 threads)");
  CHECK(std::string(GrayDecoder("parallel", 1).jpeg_backend()) == "parallel (1 thread)");
  const int w = 640, h = 480;
  const auto jpg = encode_rgb(test_rgb(w, h, 3), w, h, TJSAMP_422, 90, 0);
  FramePool pool;
  pool.init(2, size_t(w) * h);
  GrayDecoder a("turbo"), b("parallel");
  SourceFrame f;
  f.data = jpg.data();
  f.bytes = jpg.size();
  f.readable = jpg.size();
  f.format = PixelFormat::MJPG;
  f.width = w;
  f.height = h;
  FrameRef ra, rb;
  std::string err;
  REQUIRE(a.decode(f, pool, ra, err) == DecodeError::None);
  REQUIRE(b.decode(f, pool, rb, err) == DecodeError::None);
  CHECK(std::memcmp(ra.get()->data, rb.get()->data, size_t(w) * h) == 0);
}
