// Camera sources behind one interface: v4l2:, synthetic:, file:, and the test-only fault: wrapper.
#pragma once

#include <cstdint>
#include <memory>
#include <optional>
#include <string>
#include <vector>

#include "config/types.h"
#include "core/frame_pool.h"

namespace orion {

/// Where the frame timestamp came from (V4L2_BUF_FLAG_TSTAMP_SRC_*), which decides how the
/// capture instant is derived (see capture_time_us()).
enum class TsSource : uint8_t {
  KernelSOE,       // driver stamped the start of frame reception (uvcvideo: first USB packet)
  KernelEOF,       // driver stamped the end of frame reception
  Dequeue,         // unusable driver stamp: time DQBUF returned (fallback, flagged in status)
};
const char* ts_source_name(TsSource s);   // "kernel-soe" | "kernel-eof" | "dequeue"

struct SourceFrame {
  const uint8_t* data = nullptr;
  size_t bytes = 0;          // payload bytes (compressed size for MJPG)
  size_t readable = 0;       // bytes that may be read from data (>= bytes; padding for SIMD)
  PixelFormat format = PixelFormat::Unknown;
  int width = 0, height = 0, stride = 0;
  int64_t t_stamp_us = 0;    // driver timestamp, CLOCK_MONOTONIC (0 if unusable)
  int64_t t_dequeue_us = 0;  // when the frame reached userspace
  TsSource ts_source = TsSource::KernelSOE;
  uint32_t seq = 0;
  int32_t exposure_us = 0;   // exposure in effect for this frame (0 if unknown)
  int index = -1;            // source-private buffer index
  // Zero-copy support: if set, the pipeline may keep the buffer past release() by taking over
  // ownership; it then calls zc_release(zc_ctx, index) exactly once when done.
  void (*zc_release)(void* ctx, int index) = nullptr;
  void* zc_ctx = nullptr;
  bool zc_taken = false;
};

struct ControlMenuItem {
  int64_t value;
  std::string label;
};

struct ControlInfo {
  std::string id;            // snake_case V4L2 control name, e.g. "exposure_time_absolute"
  std::string name;
  std::string type;          // "int" | "bool" | "menu"
  double min = 0, max = 0, step = 1, def = 0, value = 0;
  std::vector<ControlMenuItem> menu;
  bool inactive = false;
  std::string unit;          // "us" for exposure (converted from UVC 100 µs units), else ""
  uint32_t v4l2_id = 0;
  double scale = 1;          // API value = driver value * scale
};

struct DeviceInfo {
  std::string name;          // card name, e.g. "Arducam OV9281 USB Camera" / "ThriftyCam"
  std::string usb_path;      // stable by-path name (identity)
  std::string driver;        // "uvcvideo", "synthetic", "file"
  std::string bus_info;
  std::string usb_id;        // "046d:0825", "" when not a USB camera
};

enum class GrabStatus { Ok, Timeout, Error, Disconnected };

class FrameSource {
 public:
  virtual ~FrameSource() = default;
  virtual std::string kind() const = 0;
  /// Open and start streaming in (the closest available match to) `want`.
  virtual bool open(const VideoMode& want, std::string& err) = 0;
  virtual void close() = 0;
  virtual bool is_open() const = 0;
  /// Negotiated mode (valid after open). fps is the driver-reported rate.
  virtual VideoMode mode() const = 0;
  virtual std::vector<VideoMode> modes() = 0;
  virtual std::vector<ControlInfo> controls() = 0;
  /// Set a control in API units. Reads back and verifies; false + err on failure.
  virtual bool set_control(const std::string& id, double value, std::string& err) = 0;
  virtual DeviceInfo device() = 0;
  /// Wait for the newest frame (older queued frames are dropped and counted).
  virtual GrabStatus grab(SourceFrame& f, int timeout_ms, std::string& err) = 0;
  /// Give the buffer back (no-op if zero-copy ownership was taken).
  virtual void release(SourceFrame& f) = 0;
  /// Frames skipped inside the source (older buffers discarded to get the newest).
  virtual uint64_t skipped() const = 0;
  /// Model of frame readout + transfer time (µs) used for EOF / dequeue stamps.
  virtual double transfer_time_us() const { return 0; }
  /// Synthetic sources know their exact intrinsics; others return false.
  virtual bool ground_truth_intrinsics(std::vector<double>& K, std::vector<double>& dist) const {
    (void)K;
    (void)dist;
    return false;
  }
};

/// Parameters of the capture-time model (all µs). See docs/ARCHITECTURE.md:
///   SOE stamp:      t_cap = t_stamp − sensor_latency − exposure/2
///   EOF stamp:      t_cap = t_stamp − transfer − sensor_latency − exposure/2
///   dequeue time:   t_cap = t_dequeue − transfer − sensor_latency − exposure/2
struct CaptureTimeModel {
  double sensor_latency_us = 700;   // ThriftyCam (OG02B1B) camera-internal delay (bench notes)
  double transfer_us = 15500;       // readout + USB transfer at 60 fps (bench notes)
};
int64_t capture_time_us(const SourceFrame& f, const CaptureTimeModel& m);

struct FieldLayout;
struct Pose3;

/// Everything a source may need besides its spec string.
struct SourceContext {
  std::string camera_id;
  std::string data_dir;
  const FieldLayout* layout = nullptr;        // synthetic: tags to render
  const Pose3* robot_to_camera = nullptr;     // synthetic: camera mount (WPILib)
};

/// "v4l2:<by-path or /dev/videoN>", "synthetic:<scene>[?k=v&...]", "file:<dir|video.mkv|.mjpeg>".
/// Wrapped in a FaultSource when fault injection is enabled.
std::unique_ptr<FrameSource> make_source(const std::string& spec, const SourceContext& ctx, std::string& err);
std::unique_ptr<FrameSource> make_v4l2_source(const std::string& path);
std::unique_ptr<FrameSource> make_synthetic_source(const std::string& scene, const SourceContext& ctx, std::string& err);
std::unique_ptr<FrameSource> make_file_source(const std::string& path, std::string& err);

PixelFormat parse_pixel_format(const std::string& fourcc);
const char* pixel_format_name(PixelFormat f);

}  // namespace orion
