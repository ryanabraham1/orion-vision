// Log files, subprocesses, other coprocessors, robot field layout, sharpness, calibration advice.
#include <unistd.h>

#include <cmath>
#include <filesystem>
#include <thread>

#include "app/updater.h"
#include "core/fs.h"
#include "core/log.h"
#include "core/subprocess.h"
#include "core/time.h"
#include "doctest.h"
#include "nt/devices.h"
#include "nt/orion_nt.h"
#include "pipeline/calibration_service.h"
#include "pipeline/sharpness.h"
#include "pose/field_layout.h"

using namespace orion;

static std::string tmp(const std::string& n) {
  const std::string d = std::filesystem::temp_directory_path() / ("orion-rel-" + n + std::to_string(::getpid()));
  fs::remove_tree(d);
  fs::mkdirs(d);
  return d;
}

TEST_CASE("log files: written, rotated, capped, kept across a restart") {
  const std::string d = tmp("log");
  log::start_files(d, 4000, 3);
  log::write(LogLevel::Info, "first run");
  log::stop_files();
  CHECK(fs::read_file(d + "/oriond.log")->find("first run") != std::string::npos);
  for (int i = 0; i < 12; ++i) {
    log::start_files(d, 4000, 3);
    log::write(LogLevel::Info, std::to_string(i) + std::string(1500, '.'));
    log::stop_files();
  }
  log::start_files(d, 4000, 3);
  log::write(LogLevel::Error, "last line");
  for (int i = 0; i < 50 && fs::read_file(d + "/oriond.log")->find("last line") == std::string::npos; ++i)
    std::this_thread::sleep_for(std::chrono::milliseconds(100));   // on disk without a clean stop
  CHECK(fs::read_file(d + "/oriond.log")->find("last line") != std::string::npos);
  const auto files = log::files();
  log::stop_files();
  CHECK(files.size() == 3);
  CHECK(files.back() == d + "/oriond.log");
  CHECK(fs::list_dir(d).size() == 3);
  CHECK(fs::tree_size(d) <= 3 * 4000);
  CHECK(fs::read_file(d + "/oriond.2.log")->find("first run") == std::string::npos);   // the oldest went
  CHECK(log::files().empty());
  fs::remove_tree(d);
}

TEST_CASE("run_command: output, exit code, timeout, missing program") {
  auto r = run_command({"sh", "-c", "echo out; echo err >&2; exit 3"}, 5000);
  CHECK(r.exit_code == 3);
  CHECK(r.output == "out\nerr\n");
  const int64_t t0 = mono_us();
  r = run_command({"sh", "-c", "sleep 30 & sleep 30"}, 200);
  CHECK(r.timed_out);
  CHECK_FALSE(r.ok());
  CHECK(mono_us() - t0 < 5'000'000);
  r = run_command({"orion-no-such-program"}, 1000);
  CHECK_FALSE(r.ok());
  CHECK_FALSE(r.error.empty());
  CHECK(run_command({"sh", "-c", "head -c 100000 /dev/zero"}, 5000, 1000).output.size() == 1000);
}

TEST_CASE("devices: others are found, name clashes reported, silent ones forgotten") {
  DeviceTable t;
  auto put = [&](const std::string& id, const std::string& key, NtValue v, int64_t now) { t.on_value("/orion/devices/" + id + "/" + key, v, now); };
  auto text = [](const std::string& s) { NtValue v; v.type = NtType::String; v.s = s; return v; };
  auto num = [](int64_t i) { NtValue v; v.type = NtType::Int; v.i = i; return v; };
  NtValue cams;
  cams.type = NtType::StringArray;
  cams.sa = {"front", "left"};
  put("aa", "name", text("orion"), 0);
  put("bb", "name", text("orion"), 0);
  put("bb", "cameras", cams, 0);
  put("aa", "heartbeat", num(1), 10'000'000);
  put("bb", "heartbeat", num(1), 10'000'000);
  DeviceEntry self{"aa", "orion", "v1", {"front", "rear"}};
  auto o = t.others("aa", 11'000'000);
  REQUIRE(o.size() == 1);
  CHECK(o[0].id == "bb");
  auto c = device_conflicts(self, o);
  REQUIRE(c.size() == 2);
  CHECK(c[0].find("named 'orion'") != std::string::npos);
  CHECK(c[1].find("'front'") != std::string::npos);
  self.name = "orion-left";
  self.cameras = {"rear"};
  CHECK(device_conflicts(self, o).empty());
  put("bb", "heartbeat", num(1), 14'000'000);   // the same value again is not a sign of life
  CHECK(t.others("aa", 16'000'000).empty());
}

TEST_CASE("device id: Ethernet first, stable format") {
  if (std::getenv("ORION_DEVICE_ID")) return;
  auto nic = [](const char* n, const char* m) { NetInterface i; i.name = n; i.mac = m; return i; };
  CHECK(device_id({nic("docker0", "02:42:00:00:00:01"), nic("wlan0", "11:22:33:44:55:66"), nic("eth0", "AA:bb:CC:00:11:22")}) ==
        "aabbcc001122");
  CHECK(device_id({nic("eth0", "00:00:00:00:00:00"), nic("wlan0", "11:22:33:44:55:66")}) == "112233445566");
  CHECK(reserved_nickname("robot"));
  CHECK_FALSE(reserved_nickname("front"));
}

TEST_CASE("robot field layout: compared tag by tag") {
  FieldLayoutStore st(tmp("fields"));
  st.load();
  const auto lay = st.get(FieldLayoutStore::kDefault);
  REQUIRE(lay);
  std::vector<double> v = {lay->length_m, lay->width_m};
  for (const auto& t : lay->tags)
    for (double d : {double(t.id), t.pose.t.x, t.pose.t.y, t.pose.t.z, -t.q.w, -t.q.x, -t.q.y, -t.q.z}) v.push_back(d);
  CHECK(field_layout_difference(*lay, v) == "");   // q and -q are the same rotation
  const auto centered = st.get(std::string(FieldLayoutStore::kDefault) + "-centered");
  REQUIRE(centered);
  CHECK(field_layout_difference(*centered, v) == "robot code measures from the blue-side corner, this layout from the field centre");
  auto w = v;
  w[2 + 1] += 0.02;
  CHECK(field_layout_difference(*lay, w) == "tag " + std::to_string(lay->tags[0].id) + " is 20 mm apart");
  w = v;
  w[2] = 999;
  CHECK(field_layout_difference(*lay, w).find("tag 999 is only in robot code") != std::string::npos);
  w = v;
  w[2 + 1] = NAN;
  CHECK(field_layout_difference(*lay, w) != "");
  w.pop_back();
  CHECK(field_layout_difference(*lay, w).find("malformed") != std::string::npos);
  CHECK(field_layout_difference(*lay, {}).find("malformed") != std::string::npos);
}

TEST_CASE("sharpness falls with blur, not with brightness") {
  const int w = 320, h = 240;
  auto board = [&](int soft, double gain) {   // a checkerboard whose edges are `soft` px wide
    std::vector<uint8_t> img(size_t(w * h));
    for (int y = 0; y < h; ++y)
      for (int x = 0; x < w; ++x) {
        auto edge = [&](int p) {
          const int m = p % 40;
          const double d = std::min({std::abs(m - 20), m, 40 - m});
          return (m < 20 ? 1 : -1) * std::min(1.0, d / std::max(1, soft));
        };
        img[size_t(y * w + x)] = uint8_t(gain * (100 + 60 * edge(x) * edge(y)));
      }
    return image_sharpness(img.data(), w, h, w);
  };
  CHECK(board(1, 1) > 1.5 * board(4, 1));
  CHECK(board(4, 1) > 1.5 * board(12, 1));
  CHECK(board(4, 0.5) == doctest::Approx(board(4, 1)).epsilon(0.1));
  std::vector<uint8_t> flat(size_t(w * h), 80), tiny(16, 80);
  CHECK(image_sharpness(flat.data(), w, h, w) == 0);
  CHECK(image_sharpness(tiny.data(), 4, 4, 4) == 0);
}

TEST_CASE("calibration advice") {
  Calibration c;
  c.width = 1280;
  c.height = 800;
  c.num_views = 30;
  c.rms = 0.4;
  CHECK(calibration_warnings(c).empty());
  c.num_views = 7;
  CHECK(calibration_warnings(c).size() == 1);
  c.width = 320;
  c.height = 240;
  c.rms = 3;
  CHECK(calibration_warnings(c).size() == 3);
  c.num_views = 0;   // imported: unknown
  CHECK(calibration_warnings(c).size() == 2);
}

TEST_CASE("calibration session: start, solve, accept and cancel from several threads at once") {
  const std::string d = tmp("calib");
  CalibrationStore store(d);
  CalibrationService s("cam0", store);
  VideoMode mode;
  mode.width = 640;
  mode.height = 480;
  std::vector<std::thread> clients;   // two browser tabs, and a camera reconfiguration that cancels
  for (int t = 0; t < 4; ++t)
    clients.emplace_back([&, t] {
      std::string err;
      for (int i = 0; i < 50; ++i) {
        if (t < 2) s.start(calib::Board{}, true, mode);
        else s.cancel();
        s.solve(err);
        s.accept(err);
      }
    });
  for (auto& c : clients) c.join();
  s.start(calib::Board{}, true, mode);
  CHECK(s.active());
  s.cancel();
  CHECK_FALSE(s.active());
  fs::remove_tree(d);
}

TEST_CASE("elf_machine") {
  CHECK(elf_machine("/proc/self/exe") != 0);
  CHECK(elf_machine("/etc/passwd") == 0);
}
