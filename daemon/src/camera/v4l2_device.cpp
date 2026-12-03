#include "camera/v4l2_device.h"

#include <fcntl.h>
#include <poll.h>
#include <sys/ioctl.h>
#include <sys/mman.h>
#include <unistd.h>

#include <cerrno>
#include <cstring>

namespace hyperion::v4l2 {

static std::string errstr(const char* what) { return std::string(what) + ": " + std::strerror(errno); }

int Device::xioctl(unsigned long req, void* arg) {
  int r;
  do {
    r = ::ioctl(fd_, req, arg);
  } while (r == -1 && errno == EINTR);
  return r;
}

bool Device::open(const std::string& path, std::string& err) {
  close();
  fd_ = ::open(path.c_str(), O_RDWR | O_NONBLOCK | O_CLOEXEC);
  if (fd_ < 0) {
    err = errstr(("open " + path).c_str());
    return false;
  }
  return true;
}

void Device::close() {
  if (fd_ >= 0) ::close(fd_);
  fd_ = -1;
}

bool Device::query_caps(std::string& card, std::string& driver, std::string& bus, std::string& err) {
  v4l2_capability cap{};
  if (xioctl(VIDIOC_QUERYCAP, &cap) < 0) {
    err = errstr("VIDIOC_QUERYCAP");
    return false;
  }
  uint32_t caps = (cap.capabilities & V4L2_CAP_DEVICE_CAPS) ? cap.device_caps : cap.capabilities;
  if (!(caps & V4L2_CAP_VIDEO_CAPTURE) || !(caps & V4L2_CAP_STREAMING)) {
    err = "not a streaming video capture device";
    return false;
  }
  card = reinterpret_cast<const char*>(cap.card);
  driver = reinterpret_cast<const char*>(cap.driver);
  bus = reinterpret_cast<const char*>(cap.bus_info);
  return true;
}

std::vector<FormatCandidate> Device::enum_formats() {
  std::vector<FormatCandidate> out;
  for (uint32_t fi = 0;; ++fi) {
    v4l2_fmtdesc fd{};
    fd.index = fi;
    fd.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    if (xioctl(VIDIOC_ENUM_FMT, &fd) < 0) break;
    for (uint32_t si = 0;; ++si) {
      v4l2_frmsizeenum fs{};
      fs.index = si;
      fs.pixel_format = fd.pixelformat;
      if (xioctl(VIDIOC_ENUM_FRAMESIZES, &fs) < 0) break;
      if (fs.type != V4L2_FRMSIZE_TYPE_DISCRETE) {
        // Stepwise/continuous: offer the maximum size only.
        FormatCandidate c{fd.pixelformat, int(fs.stepwise.max_width), int(fs.stepwise.max_height), {}};
        out.push_back(c);
        break;
      }
      FormatCandidate c{fd.pixelformat, int(fs.discrete.width), int(fs.discrete.height), {}};
      for (uint32_t ii = 0;; ++ii) {
        v4l2_frmivalenum iv{};
        iv.index = ii;
        iv.pixel_format = fd.pixelformat;
        iv.width = fs.discrete.width;
        iv.height = fs.discrete.height;
        if (xioctl(VIDIOC_ENUM_FRAMEINTERVALS, &iv) < 0) break;
        if (iv.type == V4L2_FRMIVAL_TYPE_DISCRETE && iv.discrete.numerator > 0)
          c.fps.push_back(double(iv.discrete.denominator) / double(iv.discrete.numerator));
        else
          break;
      }
      out.push_back(c);
    }
  }
  return out;
}

bool Device::set_format(uint32_t fourcc, int w, int h, v4l2_pix_format& got, std::string& err) {
  v4l2_format f{};
  f.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
  f.fmt.pix.width = uint32_t(w);
  f.fmt.pix.height = uint32_t(h);
  f.fmt.pix.pixelformat = fourcc;
  f.fmt.pix.field = V4L2_FIELD_ANY;
  if (xioctl(VIDIOC_S_FMT, &f) < 0) {
    err = errstr("VIDIOC_S_FMT");
    return false;
  }
  got = f.fmt.pix;
  return true;
}

bool Device::set_fps(double fps, std::string& err) {
  v4l2_streamparm p{};
  p.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
  if (xioctl(VIDIOC_G_PARM, &p) < 0 || !(p.parm.capture.capability & V4L2_CAP_TIMEPERFRAME)) return true;
  p.parm.capture.timeperframe.numerator = 1000;
  p.parm.capture.timeperframe.denominator = uint32_t(fps * 1000.0 + 0.5);
  if (xioctl(VIDIOC_S_PARM, &p) < 0) {
    err = errstr("VIDIOC_S_PARM");
    return false;
  }
  return true;
}

double Device::get_fps() {
  v4l2_streamparm p{};
  p.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
  if (xioctl(VIDIOC_G_PARM, &p) < 0) return 0;
  auto& t = p.parm.capture.timeperframe;
  if (t.numerator == 0) return 0;
  return double(t.denominator) / double(t.numerator);
}

std::vector<ControlInfo> Device::query_controls(const std::string& driver) {
  std::vector<ControlInfo> out;
  v4l2_query_ext_ctrl q{};
  q.id = V4L2_CTRL_FLAG_NEXT_CTRL | V4L2_CTRL_FLAG_NEXT_COMPOUND;
  while (xioctl(VIDIOC_QUERY_EXT_CTRL, &q) == 0) {
    uint32_t cur = q.id;
    if (!(q.flags & V4L2_CTRL_FLAG_DISABLED) && q.type != V4L2_CTRL_TYPE_CTRL_CLASS &&
        (q.type == V4L2_CTRL_TYPE_INTEGER || q.type == V4L2_CTRL_TYPE_BOOLEAN || q.type == V4L2_CTRL_TYPE_MENU ||
         q.type == V4L2_CTRL_TYPE_INTEGER_MENU)) {
      ControlInfo c;
      c.v4l2_id = q.id;
      c.name = q.name;
      c.id = control_id_from_name(c.name);
      c.scale = control_api_scale(c.id, driver);
      c.unit = control_api_unit(c.id, driver);
      c.type = q.type == V4L2_CTRL_TYPE_BOOLEAN ? "bool" : (q.type == V4L2_CTRL_TYPE_INTEGER ? "int" : "menu");
      c.min = double(q.minimum) * c.scale;
      c.max = double(q.maximum) * c.scale;
      c.step = double(q.step) * c.scale;
      c.def = double(q.default_value) * c.scale;
      c.inactive = (q.flags & (V4L2_CTRL_FLAG_INACTIVE | V4L2_CTRL_FLAG_READ_ONLY)) != 0;
      int64_t v;
      if (get_control(q.id, v)) c.value = double(v) * c.scale;
      if (c.type == "menu") {
        for (int64_t i = q.minimum; i <= q.maximum; ++i) {
          v4l2_querymenu m{};
          m.id = q.id;
          m.index = uint32_t(i);
          if (xioctl(VIDIOC_QUERYMENU, &m) == 0) {
            if (q.type == V4L2_CTRL_TYPE_MENU) c.menu.push_back({i, reinterpret_cast<const char*>(m.name)});
            else c.menu.push_back({i, std::to_string(m.value)});
          }
        }
      }
      out.push_back(std::move(c));
    }
    q = v4l2_query_ext_ctrl{};
    q.id = cur | V4L2_CTRL_FLAG_NEXT_CTRL | V4L2_CTRL_FLAG_NEXT_COMPOUND;
  }
  return out;
}

bool Device::get_control(uint32_t id, int64_t& value) {
  v4l2_control c{};
  c.id = id;
  if (xioctl(VIDIOC_G_CTRL, &c) < 0) return false;
  value = c.value;
  return true;
}

bool Device::set_control(uint32_t id, int64_t value, std::string& err) {
  v4l2_control c{};
  c.id = id;
  c.value = int32_t(value);
  if (xioctl(VIDIOC_S_CTRL, &c) < 0) {
    err = errstr("VIDIOC_S_CTRL");
    return false;
  }
  return true;
}

bool Device::request_buffers(int count, std::vector<MappedBuffer>& bufs, std::string& err) {
  v4l2_requestbuffers rb{};
  rb.count = uint32_t(count);
  rb.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
  rb.memory = V4L2_MEMORY_MMAP;
  if (xioctl(VIDIOC_REQBUFS, &rb) < 0) {
    err = errstr("VIDIOC_REQBUFS");
    return false;
  }
  if (rb.count < 2) {
    err = "driver gave fewer than 2 buffers";
    return false;
  }
  bufs.assign(rb.count, {});
  for (uint32_t i = 0; i < rb.count; ++i) {
    v4l2_buffer b{};
    b.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    b.memory = V4L2_MEMORY_MMAP;
    b.index = i;
    if (xioctl(VIDIOC_QUERYBUF, &b) < 0) {
      err = errstr("VIDIOC_QUERYBUF");
      free_buffers(bufs);
      return false;
    }
    void* p = ::mmap(nullptr, b.length, PROT_READ | PROT_WRITE, MAP_SHARED, fd_, b.m.offset);
    if (p == MAP_FAILED) {
      err = errstr("mmap");
      free_buffers(bufs);
      return false;
    }
    bufs[i] = {p, b.length};
  }
  return true;
}

void Device::free_buffers(std::vector<MappedBuffer>& bufs) {
  for (auto& b : bufs)
    if (b.start) ::munmap(b.start, b.length);
  bufs.clear();
  if (fd_ >= 0) {
    v4l2_requestbuffers rb{};
    rb.count = 0;
    rb.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
    rb.memory = V4L2_MEMORY_MMAP;
    xioctl(VIDIOC_REQBUFS, &rb);
  }
}

bool Device::queue(int index, std::string& err) {
  v4l2_buffer b{};
  b.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
  b.memory = V4L2_MEMORY_MMAP;
  b.index = uint32_t(index);
  if (xioctl(VIDIOC_QBUF, &b) < 0) {
    err = errstr("VIDIOC_QBUF");
    return false;
  }
  return true;
}

int Device::dequeue(v4l2_buffer& b, std::string& err, int& err_no) {
  b = v4l2_buffer{};
  b.type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
  b.memory = V4L2_MEMORY_MMAP;
  if (xioctl(VIDIOC_DQBUF, &b) < 0) {
    err_no = errno;
    if (errno == EAGAIN) return 0;
    err = errstr("VIDIOC_DQBUF");
    return -1;
  }
  return 1;
}

bool Device::stream_on(std::string& err) {
  int type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
  if (xioctl(VIDIOC_STREAMON, &type) < 0) {
    err = errstr("VIDIOC_STREAMON");
    return false;
  }
  return true;
}

void Device::stream_off() {
  int type = V4L2_BUF_TYPE_VIDEO_CAPTURE;
  if (fd_ >= 0) xioctl(VIDIOC_STREAMOFF, &type);
}

int Device::wait(int timeout_ms) {
  pollfd p{fd_, POLLIN, 0};
  int r;
  do {
    r = ::poll(&p, 1, timeout_ms);
  } while (r < 0 && errno == EINTR);
  if (r < 0) return -1;
  if (r == 0) return 0;
  if (p.revents & (POLLERR | POLLHUP | POLLNVAL)) return -1;
  return 1;
}

}  // namespace hyperion::v4l2
