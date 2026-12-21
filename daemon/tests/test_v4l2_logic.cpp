#include "doctest.h"

#include "camera/source.h"
#include "camera/v4l2_logic.h"
#include "core/threads.h"

#include <thread>

using namespace orion;
using namespace orion::v4l2;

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
  order = control_apply_order({"focus_absolute", "focus_automatic_continuous"});
  CHECK(order.front() == "focus_automatic_continuous");   // the driver refuses focus_absolute while it is on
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

TEST_CASE("v4l2: legacy and usbvN by-path aliases of one camera are one device") {
  auto node = [](const std::string& n, const std::string& dev) {
    return DeviceNode{"/dev/v4l/by-path/" + n, dev, camera_id_from_by_path(n)};
  };
  const auto c0_new = node("platform-fc800000.usb-usbv2-0:1:1.0-video-index0", "/dev/video0");
  const auto c0_old = node("platform-fc800000.usb-usb-0:1:1.0-video-index0", "/dev/video0");
  const auto c1_new = node("platform-xhci-hcd.8.auto-usbv3-0:1:1.0-video-index0", "/dev/video2");
  const auto c1_old = node("platform-xhci-hcd.8.auto-usb-0:1:1.0-video-index0", "/dev/video2");
  const auto c2_old = node("platform-xhci-hcd.0.auto-usb-0:1:1.0-video-index0", "/dev/video4");
  const std::vector<DeviceNode> all = {c0_old, c0_new, c1_old, c1_new, c2_old};

  // Both cameras configured (by either alias): only the genuinely new third camera is offered.
  auto u = unconfigured_devices(all, {c0_new.id, c1_old.id});
  REQUIRE(u.size() == 1);
  CHECK(u[0].id == c2_old.id);

  // Nothing configured: one entry per device, the -usbv alias preferred when there is one.
  u = unconfigured_devices(all, {});
  REQUIRE(u.size() == 3);
  CHECK(u[0].id == c0_new.id);
  CHECK(u[1].id == c1_new.id);
  CHECK(u[2].id == c2_old.id);
}

TEST_CASE("cpu plan: available_cpus ignores the calling thread's own pinning") {
  // Camera pipelines are restarted from HTTP/status threads pinned to the background cores; the
  // plan must still see every CPU, or the pipelines stay on the cores they inherited.
  const std::vector<int> before = available_cpus();
  REQUIRE(!before.empty());
  std::vector<int> seen;
  std::thread t([&] {
    pin_current_thread({before.front()});
    seen = available_cpus();
  });
  t.join();
  CHECK(seen == before);
}

TEST_CASE("cpu plan: a camera added while others run takes a free slot, not its sorted position") {
  CHECK(free_pipeline_index({}) == 0);
  CHECK(free_pipeline_index({0}) == 1);
  // Cameras "b" (slot 0) and "c" (slot 1) run; "a" is added and sorts first. By id order it would
  // get slot 0 and share CPUs 4,5 with "b"; the free slot is 2 (the shared big cores).
  CHECK(free_pipeline_index({0, 1}) == 2);
  // "b" (slot 0) was deleted: the next camera reuses slot 0 instead of piling onto slot 2.
  CHECK(free_pipeline_index({1, 2}) == 0);
  const std::vector<int> all = {0, 1, 2, 3, 4, 5, 6, 7};
  CHECK(plan_cpus(free_pipeline_index({0}), all).pipeline == std::vector<int>{6, 7});
}
