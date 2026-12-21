#include <unistd.h>

#include <filesystem>

#include "camera/quirks.h"
#include "core/fs.h"
#include "doctest.h"

using namespace orion;
using namespace orion::v4l2;

namespace {
ControlInfo ctl(const std::string& id, double min, double max, double value) {
  ControlInfo c;
  c.id = id;
  c.min = min;
  c.max = max;
  c.value = c.def = value;
  return c;
}
std::vector<ControlInfo> uvc(double auto_exposure) {
  return {ctl("auto_exposure", 0, 3, auto_exposure), ctl("exposure_time_absolute", 100, 500000, 15600),
          ctl("exposure_dynamic_framerate", 0, 1, 1), ctl("white_balance_automatic", 0, 1, 1),
          ctl("white_balance_temperature", 2800, 6500, 4600), ctl("focus_automatic_continuous", 0, 1, 1),
          ctl("focus_absolute", 0, 250, 40), ctl("gain", 0, 100, 10)};
}
using Pairs = std::vector<std::pair<std::string, double>>;
}  // namespace

TEST_CASE("quirks: lookup by usb id and name") {
  REQUIRE(find_quirk("0c45:6366", "Arducam OV9281 USB Camera"));
  CHECK(find_quirk("0c45:6366", "Arducam OV9281 USB Camera")->exposure_max_us == 7500);
  CHECK(find_quirk("0c45:6366", "Arducam OV2311 USB Camera")->exposure_max_us == 14000);
  CHECK_FALSE(find_quirk("0c45:6366", "some other sensor"));
  CHECK_FALSE(find_quirk("", "Orion synthetic camera"));
  REQUIRE(find_quirk("046d:0825", "C270 HD WEBCAM"));
  CHECK(*find_quirk("046d:0825", "x")->problem);
}

TEST_CASE("quirks: exposure range and modes") {
  auto c = uvc(1);
  apply_quirk(*find_quirk("0c45:6366", "OV9281"), c);
  CHECK(c[1].min == 100);
  CHECK(c[1].max == 7500);
  CHECK(c[1].def == 7500);
  CHECK(c[1].value == 15600);   // what the camera reports is not rewritten
  CHECK(c[7].max == 100);

  const uint32_t mjpg = fourcc_from_string("MJPG"), yuyv = fourcc_from_string("YUYV");
  std::vector<FormatCandidate> f = {{yuyv, 1280, 800, {10}}, {mjpg, 1280, 800, {120, 60}}};
  apply_quirk(*find_quirk("1bcf:28c5", ""), f);
  REQUIRE(f.size() == 1);
  CHECK(f[0].fourcc == mjpg);
  f = {{yuyv, 320, 240, {187, 125, 100, 60}}, {yuyv, 160, 120, {187}}};
  apply_quirk(*find_quirk("1415:2000", ""), f);
  REQUIRE(f.size() == 1);
  CHECK(f[0].fps == std::vector<double>{100, 60});
  f = {{yuyv, 160, 120, {187}}};   // nothing would be left: keep what there is
  apply_quirk(*find_quirk("1415:2000", ""), f);
  CHECK(f.size() == 1);
}

TEST_CASE("controls: values under automatic control are not written") {
  const std::map<std::string, double> saved = {{"exposure_time_absolute", 2000}, {"gain", 20}, {"auto_exposure", 3},
                                               {"white_balance_temperature", 4000}};
  CHECK(controls_to_apply(saved, uvc(1)) == Pairs{{"auto_exposure", 3}, {"gain", 20}});
  auto manual = saved;
  manual["auto_exposure"] = 1;
  manual["white_balance_automatic"] = 0;
  const auto out = controls_to_apply(manual, uvc(3));
  CHECK(out.size() == 5);
  CHECK(out[0].first == "auto_exposure");   // the mode before the value
  CHECK(std::find(out.begin(), out.end(), std::pair<std::string, double>("exposure_time_absolute", 2000)) != out.end());
  // Not saved: what the camera is set to decides. Shutter priority takes a manual exposure time.
  CHECK(controls_to_apply({{"exposure_time_absolute", 2000}}, uvc(3)).empty());
  CHECK(controls_to_apply({{"exposure_time_absolute", 2000}}, uvc(2)).size() == 1);
  CHECK(controls_to_apply({{"exposure_time_absolute", 2000}}, {}).size() == 1);   // nothing known: write it
  // Out of range (e.g. saved before the limit was known): clamped, not refused by the driver.
  CHECK(controls_to_apply({{"gain", 900}}, uvc(1)) == Pairs{{"gain", 100}});
}

TEST_CASE("controls: defaults only where the user chose nothing") {
  auto d = default_controls(uvc(3), {});
  CHECK(d == std::map<std::string, double>{{"exposure_dynamic_framerate", 0}, {"focus_automatic_continuous", 0},
                                           {"focus_absolute", 0}});
  d = default_controls(uvc(3), {{"focus_automatic_continuous", 1}, {"exposure_dynamic_framerate", 1}});
  CHECK(d.empty());
  d = default_controls(uvc(3), {{"focus_absolute", 33}, {"exposure_dynamic_framerate", 0}});
  CHECK(d == std::map<std::string, double>{{"focus_automatic_continuous", 0}});
  CHECK(default_controls({ctl("gain", 0, 100, 10)}, {}).empty());
}

TEST_CASE("usb id from sysfs") {
  namespace sfs = std::filesystem;
  const std::string root = sfs::temp_directory_path() / ("orion-sys-" + std::to_string(::getpid()));
  const std::string usb = root + "/devices/usb1/1-1";
  sfs::create_directories(usb + "/1-1:1.0");
  sfs::create_directories(root + "/class/video4linux/video7");
  sfs::create_symlink(usb + "/1-1:1.0", root + "/class/video4linux/video7/device");
  fs::atomic_write(usb + "/idVendor", "0c45\n");
  fs::atomic_write(usb + "/idProduct", "6366\n");
  fs::atomic_write(root + "/video7", "");
  CHECK(usb_id_of(root + "/video7", root) == "0c45:6366");
  CHECK(usb_id_of(root + "/nothing", root) == "");
  fs::remove_tree(root);
}
