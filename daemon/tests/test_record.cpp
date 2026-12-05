#include "doctest.h"

#include <unistd.h>

#include <algorithm>
#include <cstring>
#include <filesystem>
#include <functional>

#include "camera/source.h"
#include "core/fault_hooks.h"
#include "core/fs.h"
#include "decode/jpeg.h"
#include "record/mkv_writer.h"
#include "record/recorder.h"

using namespace orion;

namespace {
std::string tmpdir(const char* tag) {
  std::string d = std::filesystem::temp_directory_path().string() + "/orion-rec-" + tag + "-" + std::to_string(getpid());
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

namespace {
// Feeds `n` frames at `fps` to a limiter with a fixed writer queue length; returns frames kept.
int kept(orion::RecRateLimiter& l, int n, double fps, double max_fps, size_t q, int64_t& t) {
  int k = 0;
  for (int i = 0; i < n; ++i, t += int64_t(1e6 / fps)) k += l.accept(t, max_fps, q, 12) ? 1 : 0;
  return k;
}
}  // namespace

TEST_CASE("recording rate limit: 60 fps camera recorded at 30, every frame when 0") {
  orion::RecRateLimiter l;
  int64_t t = 1'000'000;
  CHECK(kept(l, 600, 60, 30, 0, t) == 300);          // exactly every other frame
  orion::RecRateLimiter all;
  int64_t t2 = 1'000'000;
  CHECK(kept(all, 600, 60, 0, 0, t2) == 600);
  orion::RecRateLimiter above;                       // cap above the camera rate: no thinning
  int64_t t3 = 1'000'000;
  CHECK(kept(above, 600, 60, 120, 0, t3) == 600);
}

TEST_CASE("recording rate limit: backs off while the writer is behind, recovers after") {
  orion::RecRateLimiter l;
  int64_t t = 1'000'000;
  kept(l, 60, 60, 30, 0, t);
  // Writer stalled (queue half full or more): the kept rate falls, but never below 5 fps.
  const int during = kept(l, 120, 60, 30, 8, t);   // 2 s
  CHECK(l.scale() > 1);
  CHECK(during < 60);
  CHECK(during >= 10);
  // Queue empty again: steps back to the cap within a few seconds.
  kept(l, 60 * 20, 60, 30, 0, t);
  CHECK(l.scale() == 1);
  CHECK(kept(l, 600, 60, 30, 0, t) == 300);
}

namespace {
// Minimal EBML reader for the checks below (independent of MkvWriter's own encoder).
struct Ebml {
  const std::vector<uint8_t>& b;
  size_t p = 0;
  uint64_t vint(bool keep_marker) {
    const uint8_t first = b[p];
    int len = 1;
    while (len <= 8 && !(first & (0x80 >> (len - 1)))) ++len;
    uint64_t v = keep_marker ? first : first & (0xFF >> len);
    for (int i = 1; i < len; ++i) v = (v << 8) | b[p + size_t(i)];
    p += size_t(len);
    return v;
  }
};
uint64_t be_uint(const std::vector<uint8_t>& b, size_t p, uint64_t n) {
  uint64_t v = 0;
  for (uint64_t i = 0; i < n; ++i) v = (v << 8) | b[p + i];
  return v;
}
struct MkvTimes {
  uint64_t default_duration_ns = 0;
  double duration = -1;
  std::vector<uint64_t> cluster_ts;
};
// Walks Segment > {Info > Duration, Tracks > TrackEntry > DefaultDuration, Cluster > Timestamp}.
MkvTimes read_times(const std::vector<uint8_t>& b) {
  MkvTimes out;
  Ebml e{b};
  std::function<void(size_t, int)> walk = [&](size_t end, int depth) {
    while (e.p < end) {
      const uint64_t id = e.vint(true);
      uint64_t size = e.vint(false);
      if (size == (uint64_t(1) << 56) - 1 || e.p + size > b.size()) size = b.size() - e.p;   // unknown size
      const size_t body = e.p, stop = e.p + size_t(size);
      if (id == 0x18538067 || id == 0x1654AE6B || id == 0xAE || id == 0x1F43B675 || id == 0x1549A966) {
        walk(stop, depth + 1);
      } else if (id == 0x23E383) {
        out.default_duration_ns = be_uint(b, body, size);
      } else if (id == 0xE7) {
        out.cluster_ts.push_back(be_uint(b, body, size));
      } else if (id == 0x4489 && size == 8) {
        const uint64_t u = be_uint(b, body, 8);
        std::memcpy(&out.duration, &u, 8);
      }
      e.p = stop;
    }
  };
  walk(b.size(), 0);
  return out;
}
}  // namespace

TEST_CASE("mkv: nominal frame rate as DefaultDuration, timestamps start at 0 whatever the origin") {
  std::string d = tmpdir("rate");
  MkvWriter w;
  std::string err;
  REQUIRE(w.open(d + "/r.mkv", 160, 120, err, 30.0));
  // Monotonic capture times on the camera clock (seconds since boot), not relative to the recording.
  const int64_t t0 = 12'345'678'901;
  const std::vector<int64_t> t = {t0, t0 + 33'300, t0 + 66'800, t0 + 100'000, t0 + 140'000};
  for (size_t i = 0; i < t.size(); ++i) {
    auto j = make_jpeg(160, 120, int(i));
    uint64_t off;
    REQUIRE(w.write_frame(j.data(), j.size(), t[i], off, err));
  }
  REQUIRE(w.close(&err));
  auto f = fs::read_file(d + "/r.mkv");
  REQUIRE(f);
  const std::vector<uint8_t> bytes(f->begin(), f->end());
  const MkvTimes m = read_times(bytes);
  CHECK(m.default_duration_ns == 33'333'333);
  REQUIRE(m.cluster_ts.size() == t.size());
  for (size_t i = 0; i < t.size(); ++i) CHECK(m.cluster_ts[i] == uint64_t(t[i] - t0));   // true VFR times, from 0
  CHECK(m.duration == doctest::Approx(140'000 + 33'333));                              // last frame + 1 period
  fs::remove_tree(d);

  // Without a nominal rate no DefaultDuration is written (unknown camera rate).
  std::string d2 = tmpdir("rate0");
  MkvWriter w2;
  REQUIRE(w2.open(d2 + "/r.mkv", 160, 120, err));
  auto j = make_jpeg(160, 120, 0);
  uint64_t off;
  REQUIRE(w2.write_frame(j.data(), j.size(), 5, off, err));
  REQUIRE(w2.close(&err));
  auto f2 = fs::read_file(d2 + "/r.mkv");
  REQUIRE(f2);
  const MkvTimes m2 = read_times(std::vector<uint8_t>(f2->begin(), f2->end()));
  CHECK(m2.default_duration_ns == 0);
  REQUIRE(m2.cluster_ts.size() == 1);
  CHECK(m2.cluster_ts[0] == 0);
  fs::remove_tree(d2);
}

TEST_CASE("recording rate limit: nominal recorded rate matches what accept() keeps") {
  CHECK(orion::RecRateLimiter::nominal_fps(60, 30) == doctest::Approx(30));
  CHECK(orion::RecRateLimiter::nominal_fps(50, 30) == doctest::Approx(25));
  CHECK(orion::RecRateLimiter::nominal_fps(60, 25) == doctest::Approx(20));
  CHECK(orion::RecRateLimiter::nominal_fps(60, 120) == doctest::Approx(60));
  CHECK(orion::RecRateLimiter::nominal_fps(60, 0) == doctest::Approx(60));
  CHECK(orion::RecRateLimiter::nominal_fps(0, 30) == doctest::Approx(30));
  CHECK(orion::RecRateLimiter::nominal_fps(0, 0) == 0);
  for (double cam : {30.0, 50.0, 60.0, 90.0})
    for (double cap : {10.0, 15.0, 25.0, 30.0, 60.0}) {
      orion::RecRateLimiter l;
      int64_t ts = 1'000'000;
      const int k = kept(l, int(cam * 10), cam, cap, 0, ts);   // 10 s
      CHECK(double(k) / 10.0 == doctest::Approx(orion::RecRateLimiter::nominal_fps(cam, cap)).epsilon(0.02));
    }
}

TEST_CASE("recorder: drop_camera finishes that camera's files and returns its frames; the rest keeps recording") {
  // App::forget_camera destroys the pipeline (and its frame pools) right after drop_camera:
  // nothing of that camera may stay queued in the recorder.
  const std::string dir = tmpdir("drop");
  Recorder rec(dir, nullptr);
  rec.set_limits(1e6, 0, 80, 0);   // no frame-rate cap: every frame is kept
  std::vector<RecCameraInfo> cams(2);
  cams[0].id = "a";
  cams[1].id = "b";
  for (auto& c : cams) {
    c.nickname = c.id;
    c.width = 64;
    c.height = 48;
    c.fps = 30;
    c.format = "MJPG";
  }
  std::string err;
  REQUIRE(rec.start("drop", "", "manual", cams, err));
  const std::vector<uint8_t> j = make_jpeg(64, 48, 1);
  auto pool_a = std::make_unique<FramePool>();
  FramePool pool_b;
  pool_a->init(8, j.size());
  pool_b.init(8, j.size());
  auto frame = [&](FramePool& p, int k) {
    RecFrame f;
    f.jpeg = p.acquire();
    REQUIRE(f.jpeg);
    std::memcpy(f.jpeg->data, j.data(), j.size());
    f.jpeg->meta.bytes = j.size();
    f.jpeg->meta.width = 64;
    f.jpeg->meta.height = 48;
    f.capture_mono_us = 1'000'000 + int64_t(k) * 33'333;
    return f;
  };
  int kept_a = 0;
  for (int k = 0; k < 6; ++k) {
    kept_a += rec.submit("a", frame(*pool_a, k)) >= 0;
    rec.submit("b", frame(pool_b, k));
  }
  rec.drop_camera("a");
  CHECK(pool_a->in_use() == 0);    // queue drained and released: the pool can go now
  pool_a.reset();
  CHECK(rec.active());
  CHECK_FALSE(rec.recording_camera("a"));
  CHECK(rec.recording_camera("b"));
  CHECK(rec.submit("a", RecFrame{}) == -1);
  for (int k = 6; k < 9; ++k) rec.submit("b", frame(pool_b, k));
  auto files_of = [](const RecordingState& s, const std::string& cam) {
    return std::count_if(s.files.begin(), s.files.end(), [&](const RecFileState& f) { return f.camera == cam; });
  };
  RecordingState mid = rec.state();
  CHECK(files_of(mid, "a") == 1);   // the finished file is still listed while recording
  CHECK(files_of(mid, "b") == 1);
  rec.drop_camera("b");             // last camera: the recording ends
  CHECK_FALSE(rec.active());
  CHECK(pool_b.in_use() == 0);
  RecordingState end = rec.state();
  REQUIRE(end.files.size() == 2);
  for (const auto& f : end.files) {
    const std::string base = dir + "/" + end.id + "/" + f.file.substr(0, f.file.size() - 4);
    auto meta = fs::read_file(base + ".json");
    REQUIRE(meta);
    auto m = nlohmann::json::parse(*meta);
    CHECK(m["complete"] == true);
    CHECK(m["frames"].get<uint64_t>() == f.frames);
    if (f.camera == "a") CHECK(f.frames == uint64_t(kept_a));
    if (f.camera == "b") CHECK(f.frames == 9);
  }
  fs::remove_tree(dir);
}
