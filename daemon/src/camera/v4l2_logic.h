// Pure, unit-testable V4L2 logic (no ioctls): format choice, control naming / unit conversion,
// timestamp validation, device identity.
#pragma once

#include <cstdint>
#include <string>
#include <vector>

#include "camera/source.h"
#include "config/types.h"

namespace orion::v4l2 {

uint32_t fourcc_from_string(const std::string& s);
std::string fourcc_to_string(uint32_t f);
PixelFormat pixel_format_from_fourcc(uint32_t f);

struct FormatCandidate {
  uint32_t fourcc;
  int width, height;
  std::vector<double> fps;   // discrete rates offered (empty = unknown/stepwise)
};

/// Pick the best supported (format, size, fps) for the requested mode. Preference order:
/// exact size; then requested format; then a format we can decode (GREY > NV12 > YUYV/UYVY >
/// MJPG when the request is unavailable, because uncompressed costs no decode time); fps closest
/// to the request without exceeding it when possible. Returns false if no decodable format exists.
bool choose_format(const std::vector<FormatCandidate>& available, const VideoMode& want, FormatCandidate& chosen,
                   double& fps);

/// "Exposure Time, Absolute" -> "exposure_time_absolute".
std::string control_id_from_name(const std::string& v4l2_name);

/// UVC exposure_time_absolute is in units of 100 µs; the API uses µs. Returns the API scale
/// factor for a control id (API value = driver value * scale).
double control_api_scale(const std::string& id, const std::string& driver);
std::string control_api_unit(const std::string& id, const std::string& driver);

/// Order in which persisted controls must be applied: auto-exposure mode before exposure, white
/// balance auto before temperature, etc. (PhotonVision #1771: exposure lost when set first.)
std::vector<std::string> control_apply_order(const std::vector<std::string>& ids);

/// Timestamp sanity: a driver stamp is unusable if it is zero, earlier than the previous frame's,
/// further than 1 s from the dequeue time, or in the future.
bool stamp_usable(int64_t stamp_us, int64_t prev_stamp_us, int64_t dequeue_us);

/// Camera id from a /dev/v4l/by-path name: "platform-xhci-hcd.0.auto-usb-0:1:1.0-video-index0"
/// -> "usb-0-1-1.0-<4 hex of the controller>". Stable for a given physical port.
std::string camera_id_from_by_path(const std::string& by_path_name);

struct DeviceNode {
  std::string by_path;   // full path under /dev/v4l/by-path (identity), or "" if none
  std::string dev;       // /dev/videoN
  std::string id;        // camera id
};
/// Lists capture devices (video-index0 nodes) under `by_path_dir` (default /dev/v4l/by-path).
std::vector<DeviceNode> list_devices(const std::string& by_path_dir = "/dev/v4l/by-path");

/// Devices to offer as "new, not configured". udev (v252+) creates two by-path links for one USB
/// camera, the legacy "...-usb-0:1:1.0" and "...-usbv2-/usbv3-0:1:1.0", both resolving to the
/// same /dev/videoN, and each yields a different camera id. A node is dropped when any node for
/// the same device is configured (`configured_ids`), and the remaining aliases are collapsed to
/// one per device (the "-usbv" link preferred). Order follows `all`.
std::vector<DeviceNode> unconfigured_devices(const std::vector<DeviceNode>& all,
                                             const std::vector<std::string>& configured_ids);

}  // namespace orion::v4l2
