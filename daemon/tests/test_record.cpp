#include "doctest.h"

#include <unistd.h>

#include <filesystem>

#include "camera/source.h"
#include "core/fault_hooks.h"
#include "core/fs.h"
#include "decode/jpeg.h"
#include "record/mkv_writer.h"

using namespace hyperion;

namespace {
std::string tmpdir(const char* tag) {
  std::string d = std::filesystem::temp_directory_path().string() + "/hyperion-rec-" + tag + "-" + std::to_string(getpid());
  fs::remove_tree(d);
  fs::mkdirs(d);
  return d;
}
std::vector<uint8_t> make_jpeg(int w, int h, int k) {
  std::vector<uint8_t> img(size_t(w) * h);
  for (int y = 0; y < h; ++y)
    for (int x = 0; x < w; ++x) img[size_t(y) * w + x] = uint8_t((x + y + k * 7) & 0xff);
  JpegEncoder e;
  std::vector<uint8_t> j;
  e.encode_gray(img.data(), w, h, w, 80, j);
  return j;
}
}  // namespace

TEST_CASE("mkv: frames written with VFR timestamps replay through the file: source") {
  std::string d = tmpdir("mkv");
  MkvWriter w;
  std::string err;
  REQUIRE(w.open(d + "/a.mkv", 160, 120, err));
  std::vector<int64_t> pts = {0, 16667, 33333, 61000, 70000};
  for (size_t i = 0; i < pts.size(); ++i) {
    auto j = make_jpeg(160, 120, int(i));
    uint64_t off;
    REQUIRE(w.write_frame(j.data(), j.size(), pts[i], off, err));
    // payload offset points at the JPEG SOI
    auto f = fs::read_file(d + "/a.mkv");
    REQUIRE(f);
    CHECK(uint8_t((*f)[off]) == 0xFF);
    CHECK(uint8_t((*f)[off + 1]) == 0xD8);
  }
  REQUIRE(w.close(&err));
  auto src = make_file_source(d + "/a.mkv", err);
  REQUIRE(src);
  REQUIRE(src->open(VideoMode{160, 120, 30, "MJPG"}, err));
  SourceFrame fr;
  REQUIRE(src->grab(fr, 1000, err) == GrabStatus::Ok);
  CHECK(fr.width == 160);
  CHECK(fr.format == PixelFormat::MJPG);
  src->release(fr);
  src->close();
  fs::remove_tree(d);
}

TEST_CASE("mkv: a cut-off file (power loss) is still readable up to the last full frame") {
  std::string d = tmpdir("cut");
  {
    MkvWriter w;
    std::string err;
    REQUIRE(w.open(d + "/b.mkv", 160, 120, err));
    for (int i = 0; i < 10; ++i) {
      auto j = make_jpeg(160, 120, i);
      uint64_t off;
      REQUIRE(w.write_frame(j.data(), j.size(), i * 16667, off, err));
    }
    w.sync();
    // simulate kill -9: no close(); truncate in the middle of the last cluster
    auto sz = fs::file_size(d + "/b.mkv");
    REQUIRE(::truncate((d + "/b.mkv").c_str(), sz - 100) == 0);
  }
  std::string err;
  auto src = make_file_source(d + "/b.mkv", err);
  REQUIRE(src);
  REQUIRE(src->open(VideoMode{160, 120, 30, "MJPG"}, err));
  SourceFrame fr;
  CHECK(src->grab(fr, 1000, err) == GrabStatus::Ok);
  src->release(fr);
  src->close();
  fs::remove_tree(d);
}

TEST_CASE("mkv: ENOSPC mid-frame truncates the partial cluster") {
  std::string d = tmpdir("enospc");
  MkvWriter w;
  std::string err;
  REQUIRE(w.open(d + "/c.mkv", 160, 120, err));
  auto j = make_jpeg(160, 120, 0);
  uint64_t off;
  REQUIRE(w.write_frame(j.data(), j.size(), 0, off, err));
  w.sync();
  auto good = fs::file_size(d + "/c.mkv");
  fault_hooks::enospc = true;
  CHECK_FALSE(w.write_frame(j.data(), j.size(), 16667, off, err));
  fault_hooks::enospc = false;
  CHECK(err.find("No space") != std::string::npos);
  w.sync();
  CHECK(fs::file_size(d + "/c.mkv") == good);
  REQUIRE(w.write_frame(j.data(), j.size(), 33333, off, err));
  CHECK(w.close(&err));
  fs::remove_tree(d);
}
