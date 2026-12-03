// Thin V4L2 ioctl layer. Each method is one or two ioctls with errno mapped to a message; all
// policy lives in v4l2_logic / v4l2_source so it can be unit tested without hardware.
#pragma once

#include <linux/videodev2.h>

#include <cstdint>
#include <string>
#include <vector>

#include "camera/source.h"
#include "camera/v4l2_logic.h"

namespace hyperion::v4l2 {

struct MappedBuffer {
  void* start = nullptr;
  size_t length = 0;
};

class Device {
 public:
  Device() = default;
  ~Device() { close(); }
  Device(const Device&) = delete;
  Device& operator=(const Device&) = delete;

  bool open(const std::string& path, std::string& err);
  void close();
  int fd() const { return fd_; }
  bool is_open() const { return fd_ >= 0; }

  bool query_caps(std::string& card, std::string& driver, std::string& bus, std::string& err);
  std::vector<FormatCandidate> enum_formats();
  bool set_format(uint32_t fourcc, int w, int h, v4l2_pix_format& got, std::string& err);
  bool set_fps(double fps, std::string& err);
  double get_fps();   // 0 if unknown
  std::vector<ControlInfo> query_controls(const std::string& driver);
  bool get_control(uint32_t id, int64_t& value);
  bool set_control(uint32_t id, int64_t value, std::string& err);

  bool request_buffers(int count, std::vector<MappedBuffer>& bufs, std::string& err);
  void free_buffers(std::vector<MappedBuffer>& bufs);
  bool queue(int index, std::string& err);
  /// Non-blocking dequeue. Returns 1 = got buffer, 0 = none ready (EAGAIN), -1 = error (errno in err).
  int dequeue(v4l2_buffer& buf, std::string& err, int& err_no);
  bool stream_on(std::string& err);
  void stream_off();
  /// poll() for readability. 1 = ready, 0 = timeout, -1 = error/hangup (device gone).
  int wait(int timeout_ms);

 private:
  int xioctl(unsigned long req, void* arg);
  int fd_ = -1;
};

}  // namespace hyperion::v4l2
