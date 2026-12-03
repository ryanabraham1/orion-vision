#include "doctest.h"

#include "camera/source.h"
#include "camera/v4l2_logic.h"
#include "core/threads.h"

using namespace hyperion;
using namespace hyperion::v4l2;

TEST_CASE("v4l2: format choice prefers exact size, then requested format, then cheap decode") {
  std::vector<FormatCandidate> av = {
      {fourcc_from_string("MJPG"), 1600, 1200, {60, 30}},
      {fourcc_from_string("YUYV"), 1600, 1200, {10, 5}},
      {fourcc_from_string("MJPG"), 1280, 720, {120, 60}},
      {fourcc_from_string("GREY"), 1280, 720, {60}},
  };
  FormatCandidate c;
  double fps;
  VideoMode want{1600, 1200, 60, "MJPG"};
  REQUIRE(choose_format(av, want, c, fps));
  CHECK(c.width == 1600);
  CHECK(fourcc_to_string(c.fourcc) == "MJPG");
  CHECK(fps == 60);
  want = {1280, 720, 60, "YUYV"};
  REQUIRE(choose_format(av, want, c, fps));
  CHECK(c.width == 1280);
  CHECK(fourcc_to_string(c.fourcc) == "GREY");   // YUYV not offered at that size: GREY costs nothing
  want = {1600, 1200, 100, "MJPG"};
  REQUIRE(choose_format(av, want, c, fps));
  CHECK(fps == 60);
  std::vector<FormatCandidate> h264 = {{fourcc_from_string("H264"), 1920, 1080, {30}}};
  CHECK_FALSE(choose_format(h264, want, c, fps));
}

TEST_CASE("v4l2: control naming, UVC exposure units, apply order") {
  CHECK(control_id_from_name("Exposure Time, Absolute") == "exposure_time_absolute");
  CHECK(control_id_from_name("White Balance Temperature, Auto") == "white_balance_temperature_auto");
  CHECK(control_api_scale("exposure_time_absolute", "uvcvideo") == 100.0);
  CHECK(control_api_unit("exposure_time_absolute", "uvcvideo") == "us");
  CHECK(control_api_scale("gain", "uvcvideo") == 1.0);
  auto order = control_apply_order({"exposure_time_absolute", "gain", "auto_exposure", "white_balance_temperature",
                                    "white_balance_automatic"});
  auto pos = [&](const std::string& s) { return std::find(order.begin(), order.end(), s) - order.begin(); };
  CHECK(pos("auto_exposure") < pos("exposure_time_absolute"));
  CHECK(pos("white_balance_automatic") < pos("white_balance_temperature"));
  CHECK(order.size() == 5);
}

TEST_CASE("v4l2: timestamp sanity") {
  const int64_t now = 100'000'000;
  CHECK(stamp_usable(now - 20'000, now - 36'000, now));
  CHECK_FALSE(stamp_usable(0, now - 36'000, now));                    // zero
  CHECK_FALSE(stamp_usable(now - 40'000, now - 36'000, now));         // backwards
  CHECK_FALSE(stamp_usable(now - 3'000'000, 0, now));                 // > 1 s old
  CHECK_FALSE(stamp_usable(now + 500'000, now - 36'000, now));        // in the future (jump)
}

TEST_CASE("v4l2: camera id from by-path is stable and safe") {
  // port path + a short hash of the controller (several controllers can have the same port path)
  std::string a = camera_id_from_by_path("platform-xhci-hcd.0.auto-usb-0:1:1.0-video-index0");
  CHECK(a.rfind("usb-0-1-1.0-", 0) == 0);
  CHECK(a == camera_id_from_by_path("platform-xhci-hcd.0.auto-usb-0:1:1.0-video-index0"));
  CHECK(a != camera_id_from_by_path("platform-xhci-hcd.1.auto-usb-0:1:1.0-video-index0"));
  std::string id = camera_id_from_by_path("pci-0000:00:14.0-usb-0:2.3:1.0-video-index0");
  CHECK(valid_camera_id(id));
  CHECK(id.find(':') == std::string::npos);
}

TEST_CASE("capture time model: SOE / EOF / dequeue") {
  SourceFrame f;
  f.t_stamp_us = 1'000'000;
  f.t_dequeue_us = 1'020'000;
  f.exposure_us = 2000;
  CaptureTimeModel m{700, 15500};
  f.ts_source = TsSource::KernelSOE;
  CHECK(capture_time_us(f, m) == 1'000'000 - 700 - 1000);
  f.ts_source = TsSource::KernelEOF;
  CHECK(capture_time_us(f, m) == 1'000'000 - 15500 - 700 - 1000);
  f.ts_source = TsSource::Dequeue;
  CHECK(capture_time_us(f, m) == 1'020'000 - 15500 - 700 - 1000);
  CHECK(std::string(ts_source_name(TsSource::KernelEOF)) == "kernel-eof");
}

TEST_CASE("cpu plan: two cameras on the A76 pairs, background on the A55s, no pinning on small hosts") {
  std::vector<int> all = {0, 1, 2, 3, 4, 5, 6, 7};
  CHECK(plan_cpus(0, all).pipeline == std::vector<int>{4, 5});
  CHECK(plan_cpus(1, all).pipeline == std::vector<int>{6, 7});
  CHECK(background_cpus(all) == std::vector<int>{0, 1, 2, 3});
  CHECK(plan_cpus(0, {0, 1, 2, 3}).pipeline.empty());
  CHECK(plan_cpus(0, all, {7}).pipeline == std::vector<int>{7});
}
