// What Orion knows about specific USB cameras: limits their driver reports wrongly, and models that
// need special handling. Looked up by USB vendor:product id, plus the name where vendors reuse one
// id for different sensors. Pure logic, unit tested.
#pragma once

#include <map>
#include <string>
#include <vector>

#include "camera/source.h"
#include "camera/v4l2_logic.h"

namespace orion::v4l2 {

struct Quirk {
  const char* usb_id;            // "046d:0825", lower case
  const char* name_contains;     // "" = any name
  const char* label;             // for logs and warnings
  double exposure_min_us = 0;    // range the sensor really follows; 0 / 0 = what the driver says
  double exposure_max_us = 0;
  double max_fps = 0;            // rates above this do not work; 0 = no limit
  bool mjpeg_only = false;       // the uncompressed modes it offers do not work
  /// Ignores a manual exposure after power-up until automatic exposure was on for a moment.
  bool auto_exposure_kick = false;
  /// Not usable for tag tracking; shown as a warning. "" = fine.
  const char* problem = "";
};

/// The entry for a camera, or nullptr. `usb_id` is "vvvv:pppp" (DeviceInfo::usb_id).
const Quirk* find_quirk(const std::string& usb_id, const std::string& name);

/// Removes modes that do not work and rates above the limit (never the last mode).
void apply_quirk(const Quirk& q, std::vector<FormatCandidate>& formats);
/// Narrows the exposure range (µs) to what the sensor follows.
void apply_quirk(const Quirk& q, std::vector<ControlInfo>& controls);

/// Values Orion sets on a camera when the user has not chosen one: no exposure-dependent frame
/// rate, no autofocus (a calibration holds for one focus position), no image stabilisation (it
/// crops and shifts the image). Only controls the camera has, and only where it differs.
std::map<std::string, double> default_controls(const std::vector<ControlInfo>& controls,
                                               const std::map<std::string, double>& saved);

/// True when `auto_id` (e.g. "auto_exposure") puts `id` under automatic control for these values.
/// Shutter priority (2) is automatic iris with a manual exposure time.
bool controlled_automatically(const std::string& id, const std::map<std::string, double>& values,
                              const std::vector<ControlInfo>& controls);

/// The saved controls to write to a camera, in order: exposure, white balance temperature and
/// focus are left out while their automatic mode is on (writing them is refused by some cameras
/// and switches others back to manual), and values are clamped to the control's range.
std::vector<std::pair<std::string, double>> controls_to_apply(const std::map<std::string, double>& saved,
                                                              const std::vector<ControlInfo>& controls);

/// "vvvv:pppp" of the USB device behind /dev/videoN (or a by-path link to it) from sysfs, "" if it
/// is not a USB device. `sys_root` is for tests.
std::string usb_id_of(const std::string& dev_path, const std::string& sys_root = "/sys");

}  // namespace orion::v4l2
