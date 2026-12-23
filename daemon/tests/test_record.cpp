#include "doctest.h"

#include <unistd.h>

#include <algorithm>
#include <cstring>
#include <filesystem>
#include <functional>
#include <atomic>
#include <sstream>

#include "camera/source.h"
#include "core/fault_hooks.h"
#include "core/fs.h"
#include "decode/jpeg.h"
#include "json.hpp"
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

namespace {
std::vector<RecCameraInfo> one_camera() {
  std::vector<RecCameraInfo> cams(1);
  cams[0].id = cams[0].nickname = "a";
  cams[0].width = 64;
  cams[0].height = 48;
  cams[0].fps = 30;
  cams[0].format = "MJPG";
  return cams;
}
}  // namespace

TEST_CASE("recorder: a filling disk costs the oldest recordings, not the running one") {
  const std::string dir = tmpdir("low");
  fs::mkdirs(dir + "/20260101-120000");
  REQUIRE(fs::atomic_write(dir + "/20260101-120000/a.mkv", std::string(3 << 20, 'x')));
  Recorder rec(dir, nullptr);
  rec.set_limits(1e6, 0, 80, 0);
  fault_hooks::disk_size_mb = 10;
  std::string err;
  const bool started = rec.start("", "", "manual", one_camera(), err);
  rec.set_limits(1e6, 8, 80, 0);   // about 7 MB free, 8 to be kept free: 3 MB can be won back
  ::usleep(2'500'000);
  const bool running = rec.active(), old_left = fs::exists(dir + "/20260101-120000");
  fault_hooks::disk_size_mb = 6;   // nothing left to delete: now it has to stop
  for (int i = 0; i < 50 && rec.active(); ++i) ::usleep(100'000);
  fault_hooks::disk_size_mb = -1;
  CHECK(started);
  CHECK(running);
  CHECK_FALSE(old_left);
  CHECK_FALSE(rec.active());
  CHECK(rec.state().error.find("reserve") != std::string::npos);
  fs::remove_tree(dir);
}

TEST_CASE("recorder: a stop that robot code or disabling asked for is not an error") {
  const std::string dir = tmpdir("why");
  Recorder rec(dir, nullptr);
  rec.set_limits(1e6, 0, 80, 0);
  std::string err;
  for (const char* why : {"manual", "nt", "auto"}) {
    REQUIRE(rec.start("", "", why, one_camera(), err));
    rec.stop(why);
    CHECK(rec.state().error == "");
  }
  REQUIRE(rec.start("", "", "manual", one_camera(), err));
  rec.drop_camera("a");
  CHECK(rec.state().error == "camera removed");
  fs::remove_tree(dir);
}

TEST_CASE("recorder: a label that is not valid UTF-8 does not throw") {
  const std::string dir = tmpdir("utf8");
  Recorder rec(dir, nullptr);
  rec.set_limits(1e6, 0, 80, 0);
  std::string err;
  // Robot code's match name, cut at 64 bytes in the middle of a character.
  REQUIRE(rec.start("", "qm1\xC3", "nt", one_camera(), err));
  rec.stop("nt");
  auto meta = fs::read_file(dir + "/" + rec.state().id + "/a.json");
  REQUIRE(meta);
  CHECK(nlohmann::json::parse(*meta)["match"] == "qm1\xEF\xBF\xBD");
  fs::remove_tree(dir);
}

// ---- MP4 export --------------------------------------------------------------------------------

#include <chrono>
#include <cstdio>
#include <thread>

#include "record/exporter.h"

namespace {
std::string test_ffmpeg() {
  for (const char* v : {"ORION_TEST_FFMPEG", "ORION_FFMPEG"})
    if (const char* e = std::getenv(v); e && *e && ::access(e, X_OK) == 0) return e;
  return "";
}
std::string run_out(const std::string& cmd) {
  std::string out;
  FILE* p = ::popen(cmd.c_str(), "r");
  if (!p) return out;
  char buf[4096];
  size_t n;
  while ((n = std::fread(buf, 1, sizeof buf, p)) > 0) out.append(buf, n);
  ::pclose(p);
  return out;
}
bool wait_state(VideoExporter& ex, const std::function<bool(const ExportState&)>& pred, int ms = 60000) {
  for (int i = 0; i < ms / 20; ++i) {
    if (pred(ex.state())) return true;
    std::this_thread::sleep_for(std::chrono::milliseconds(20));
  }
  return false;
}
}  // namespace

TEST_CASE("export: H.264 encoders from `ffmpeg -encoders`, preferred first") {
  const std::string out =
      "Encoders:\n V..... = Video\n ------\n"
      " V....D libopenh264          OpenH264 H.264 / AVC / MPEG-4 AVC / MPEG-4 part 10 (codec h264)\n"
      " V....D libx264              libx264 H.264 / AVC / MPEG-4 AVC / MPEG-4 part 10 (codec h264)\n"
      " V....D mjpeg                MJPEG (Motion JPEG)\n"
      " A....D aac                  AAC (Advanced Audio Coding)\n"
      " V..... h264_rkmpp           Rockchip MPP H264 encoder (codec h264)\n";
  CHECK(parse_h264_encoders(out) == std::vector<std::string>{"h264_rkmpp", "libx264", "libopenh264"});
  CHECK(parse_h264_encoders(" V....D mjpeg  MJPEG\n").empty());
  CHECK(export_output_name("front.mkv") == "front.mp4");
  CHECK(export_output_name("x") == "x.mp4");
}

TEST_CASE("export: ffmpeg arguments keep every frame at its recorded time") {
  auto a = export_ffmpeg_args("/usr/bin/ffmpeg", "in.mkv", "out.tmp", "libx264", 1600, 1304);
  auto has = [&](const std::string& k, const std::string& v) {
    for (size_t i = 0; i + 1 < a.size(); ++i)
      if (a[i] == k && a[i + 1] == v) return true;
    return false;
  };
  CHECK(a.front() == "/usr/bin/ffmpeg");
  CHECK(a.back() == "out.tmp");
  CHECK(has("-fps_mode", "passthrough"));
  CHECK(has("-enc_time_base", "1:1000000"));
  CHECK(has("-c:v", "libx264"));
  CHECK(has("-f", "mp4"));
  CHECK(has("-progress", "pipe:1"));
  auto rk = export_ffmpeg_args("ffmpeg", "in.mkv", "o", "h264_rkmpp", 1600, 1304);
  CHECK(std::find(rk.begin(), rk.end(), "-b:v") != rk.end());
  CHECK(std::find(rk.begin(), rk.end(), "-crf") == rk.end());
}

TEST_CASE("export: no ffmpeg -> unavailable, start refused with 503") {
  std::string d = tmpdir("exp-none");
  VideoExporter ex(d, [] { return false; });
  ex.set_ffmpeg("/nonexistent/ffmpeg");
  CHECK_FALSE(ex.support().available);
  CHECK(ex.support().reason.find("not installed") != std::string::npos);
  std::string err;
  int code = 0;
  CHECK_FALSE(ex.start("r", {{"a.mkv", "a.mp4", "cam", 160, 120, 5}}, err, code));
  CHECK(code == 503);
  fs::remove_tree(d);
}

TEST_CASE("export: MKV -> H.264 MP4 with the recorded VFR timestamps, pause while recording, cancel") {
  const std::string ff = test_ffmpeg();
  if (ff.empty()) {
    MESSAGE("no ffmpeg (set ORION_TEST_FFMPEG): skipping the real conversion");
    return;
  }
  std::string root = tmpdir("exp");
  const std::string d = root + "/rec1";
  fs::mkdirs(d);
  std::vector<int64_t> pts = {0, 16667, 33333, 61000, 70000, 100000, 116667};
  for (int i = 8; i < 90; ++i) pts.push_back(i * 16667 + (i * 7919) % 4000 - 2000);   // 60 fps, +-2 ms of jitter
  {
    MkvWriter w;
    std::string err;
    // 162x121: odd height, H.264 needs it padded to even
    REQUIRE(w.open(d + "/front.mkv", 162, 121, err));
    for (size_t i = 0; i < pts.size(); ++i) {
      auto j = make_jpeg(162, 121, int(i));
      uint64_t off;
      REQUIRE(w.write_frame(j.data(), j.size(), pts[i], off, err));
    }
    REQUIRE(w.close(&err));
  }
  std::atomic<bool> recording{true};
  VideoExporter ex(root, [&] { return recording.load(); });
  ex.set_ffmpeg(ff);
  ex.set_reserve_mb(0);
  REQUIRE(ex.support().available);
  std::string err;
  int code = 0;
  REQUIRE(ex.start("rec1", {{"front.mkv", "front.mp4", "front", 162, 121, int64_t(pts.size())}}, err, code));
  // A second job while one runs is refused.
  CHECK_FALSE(ex.start("rec1", {{"front.mkv", "front.mp4", "front", 162, 121, 7}}, err, code));
  CHECK(code == 409);
  // Held while "recording"; the output does not appear.
  CHECK(wait_state(ex, [](const ExportState& s) { return s.state == "paused"; }, 10000));
  std::this_thread::sleep_for(std::chrono::milliseconds(300));
  CHECK(ex.state().state == "paused");
  CHECK_FALSE(fs::exists(d + "/front.mp4"));
  recording = false;
  REQUIRE(wait_state(ex, [](const ExportState& s) { return s.state == "done" || s.state == "failed"; }));
  const ExportState st = ex.state();
  INFO(st.error);
  REQUIRE(st.state == "done");
  CHECK(st.outputs == std::vector<std::string>{"front.mp4"});
  CHECK(st.frame == int64_t(pts.size()));
  CHECK_FALSE(st.encoder.empty());
  REQUIRE(fs::exists(d + "/front.mp4"));
  for (const auto& n : fs::list_dir(d)) CHECK(n.find(".tmp.") == std::string::npos);
  auto f = fs::read_file(d + "/front.mp4");
  REQUIRE(f);
  CHECK(f->substr(4, 4) == "ftyp");

  // Decode it back: same number of frames, same presentation times (VFR kept), H.264, even size.
  const std::string probe = run_out("'" + ff + "' -hide_banner -nostdin -i '" + d + "/front.mp4' -map 0:v -c copy -f framemd5 - 2>&1");
  INFO(probe);
  CHECK(probe.find("Video: h264") != std::string::npos);
  CHECK(probe.find("162x122") != std::string::npos);
  int64_t tb_num = 0, tb_den = 0;
  if (auto p = probe.find("#tb 0: "); p != std::string::npos) std::sscanf(probe.c_str() + p, "#tb 0: %lld/%lld", (long long*)&tb_num, (long long*)&tb_den);
  REQUIRE(tb_den > 0);
  std::vector<int64_t> got;
  std::stringstream ss(probe);
  std::string line;
  while (std::getline(ss, line)) {
    long long sidx, dts, p;
    if (line.empty() || line[0] == '#') continue;
    if (std::sscanf(line.c_str(), "%lld, %lld, %lld,", &sidx, &dts, &p) == 3) got.push_back(p * tb_num * 1'000'000 / tb_den);
  }
  // packets are in decode order (B-frames); compare presentation times
  std::sort(got.begin(), got.end());
  REQUIRE(got.size() == pts.size());
  for (size_t i = 0; i < pts.size(); ++i) CHECK(std::llabs(got[i] - pts[i]) <= 1000);   // within 1 ms

  // Cancel: a long video, cancelled mid-way, leaves nothing behind.
  {
    MkvWriter w;
    std::string e2;
    REQUIRE(w.open(d + "/long.mkv", 640, 480, e2));
    auto j = make_jpeg(640, 480, 1);
    for (int i = 0; i < 3000; ++i) {
      uint64_t off;
      REQUIRE(w.write_frame(j.data(), j.size(), int64_t(i) * 16667, off, e2));
    }
    REQUIRE(w.close(&e2));
  }
  recording = true;   // keep it paused so it cannot finish before the cancel
  REQUIRE(ex.start("rec1", {{"long.mkv", "long.mp4", "front", 640, 480, 3000}}, err, code));
  CHECK(wait_state(ex, [](const ExportState& s) { return s.state == "paused"; }, 10000));
  CHECK_FALSE(ex.cancel("other-recording"));
  CHECK(ex.cancel("rec1"));
  CHECK(ex.state().state == "canceled");
  CHECK_FALSE(ex.busy());
  CHECK_FALSE(fs::exists(d + "/long.mp4"));
  for (const auto& n : fs::list_dir(d)) CHECK(n.find(".tmp.") == std::string::npos);
  fs::remove_tree(root);
}
