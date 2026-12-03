#include "camera/source.h"

#include "camera/fault.h"

namespace hyperion {

const char* ts_source_name(TsSource s) {
  switch (s) {
    case TsSource::KernelSOE: return "kernel-soe";
    case TsSource::KernelEOF: return "kernel-eof";
    case TsSource::Dequeue: return "dequeue";
  }
  return "dequeue";
}

int64_t capture_time_us(const SourceFrame& f, const CaptureTimeModel& m) {
  const double half_exp = f.exposure_us > 0 ? f.exposure_us / 2.0 : 0.0;
  double t;
  switch (f.ts_source) {
    case TsSource::KernelSOE: t = double(f.t_stamp_us) - m.sensor_latency_us - half_exp; break;
    case TsSource::KernelEOF: t = double(f.t_stamp_us) - m.transfer_us - m.sensor_latency_us - half_exp; break;
    case TsSource::Dequeue:
    default: t = double(f.t_dequeue_us) - m.transfer_us - m.sensor_latency_us - half_exp; break;
  }
  return int64_t(t + 0.5);
}

PixelFormat parse_pixel_format(const std::string& s) {
  if (s == "GREY" || s == "Y8" || s == "GRAY") return PixelFormat::GREY;
  if (s == "YUYV" || s == "YUY2") return PixelFormat::YUYV;
  if (s == "UYVY") return PixelFormat::UYVY;
  if (s == "NV12") return PixelFormat::NV12;
  if (s == "MJPG" || s == "MJPEG" || s == "JPEG") return PixelFormat::MJPG;
  return PixelFormat::Unknown;
}

const char* pixel_format_name(PixelFormat f) {
  switch (f) {
    case PixelFormat::GREY: return "GREY";
    case PixelFormat::YUYV: return "YUYV";
    case PixelFormat::UYVY: return "UYVY";
    case PixelFormat::NV12: return "NV12";
    case PixelFormat::MJPG: return "MJPG";
    default: return "unknown";
  }
}

std::unique_ptr<FrameSource> make_source(const std::string& spec, const SourceContext& ctx, std::string& err) {
  std::unique_ptr<FrameSource> src;
  auto colon = spec.find(':');
  std::string kind = colon == std::string::npos ? spec : spec.substr(0, colon);
  std::string arg = colon == std::string::npos ? "" : spec.substr(colon + 1);
  if (kind == "v4l2") {
    if (arg.empty()) {
      err = "v4l2: source needs a device path";
      return nullptr;
    }
    if (arg[0] != '/') arg = "/dev/v4l/by-path/" + arg;
    if (arg.find("..") != std::string::npos || arg.rfind("/dev/", 0) != 0) {
      err = "v4l2: device path must be under /dev";
      return nullptr;
    }
    src = make_v4l2_source(arg);
  } else if (kind == "synthetic") {
    src = make_synthetic_source(arg.empty() ? "field" : arg, ctx, err);
  } else if (kind == "file") {
    src = make_file_source(arg, err);
  } else {
    err = "unknown source kind '" + kind + "' (expected v4l2:, synthetic: or file:)";
    return nullptr;
  }
  if (!src) return nullptr;
  if (FaultRegistry::instance().enabled())
    src = wrap_fault_source(std::move(src), FaultRegistry::instance().get(ctx.camera_id));
  return src;
}

}  // namespace hyperion
