// file:<path> — replays a directory of JPEG / PGM images, an MJPEG elementary stream (.mjpeg /
// .mjpg), or a Matroska file with V_MJPEG frames (e.g. a Hyperion recording) at the configured
// frame rate, looping. Frames are read on demand (pread), so large recordings are fine.
#include <fcntl.h>
#include <unistd.h>

#include <algorithm>
#include <condition_variable>
#include <cstring>
#include <mutex>
#include <thread>

#include "camera/source.h"
#include "core/fs.h"
#include "core/log.h"
#include "core/time.h"
#include "decode/jpeg.h"

namespace hyperion {

namespace {

struct FrameRefEntry {
  std::string path;     // file holding the frame
  uint64_t offset = 0;
  uint64_t size = 0;
  bool pgm = false;
};

// --- minimal EBML walker for Matroska V_MJPEG ---
bool read_vint(const uint8_t* p, size_t n, size_t& len, uint64_t& val, bool strip) {
  if (n == 0 || p[0] == 0) return false;
  int l = 1;
  while (l <= 8 && !(p[0] & (0x80 >> (l - 1)))) ++l;
  if (l > 8 || size_t(l) > n) return false;
  uint64_t v = strip ? (p[0] & (0xFF >> l)) : p[0];
  for (int i = 1; i < l; ++i) v = (v << 8) | p[i];
  len = size_t(l);
  val = v;
  return true;
}

bool index_mkv(const std::string& path, std::vector<FrameRefEntry>& out, std::string& err) {
  auto data = fs::read_file(path, size_t(1) << 34);   // mapped read of the whole file index pass
  if (!data) {
    err = "cannot read " + path;
    return false;
  }
  const uint8_t* b = reinterpret_cast<const uint8_t*>(data->data());
  const size_t n = data->size();
  size_t pos = 0;
  // Containers we descend into: Segment, Cluster, BlockGroup.
  while (pos < n) {
    size_t il, sl;
    uint64_t id, size;
    if (!read_vint(b + pos, n - pos, il, id, false)) break;
    if (!read_vint(b + pos + il, n - pos - il, sl, size, true)) break;
    const size_t hdr = il + sl;
    const bool unknown = size == ((uint64_t(1) << (7 * sl)) - 1);
    if (id == 0x18538067 || id == 0x1F43B675 || id == 0xA0) {   // descend
      pos += hdr;
      continue;
    }
    if (unknown) break;   // only containers may have unknown size
    if (pos + hdr + size > n) break;   // truncated element: stop (crash-cut file)
    if (id == 0xA3 || id == 0xA1) {     // SimpleBlock / Block
      const uint8_t* q = b + pos + hdr;
      size_t tl;
      uint64_t track;
      if (read_vint(q, size, tl, track, true) && size > tl + 3) {
        size_t skip = tl + 3;   // track vint + int16 timecode + flags
        out.push_back({path, pos + hdr + skip, size - skip, false});
      }
    }
    pos += hdr + size_t(size);
  }
  if (out.empty()) {
    err = "no MJPEG frames found in " + path;
    return false;
  }
  return true;
}

bool index_mjpeg_stream(const std::string& path, std::vector<FrameRefEntry>& out, std::string& err) {
  auto data = fs::read_file(path, size_t(1) << 32);
  if (!data) {
    err = "cannot read " + path;
    return false;
  }
  const auto& d = *data;
  size_t start = std::string::npos;
  for (size_t i = 0; i + 1 < d.size(); ++i) {
    if (uint8_t(d[i]) == 0xFF && uint8_t(d[i + 1]) == 0xD8 && start == std::string::npos) start = i;
    else if (uint8_t(d[i]) == 0xFF && uint8_t(d[i + 1]) == 0xD9 && start != std::string::npos) {
      out.push_back({path, start, i + 2 - start, false});
      start = std::string::npos;
    }
  }
  if (out.empty()) {
    err = "no JPEG frames in " + path;
    return false;
  }
  return true;
}

bool parse_pgm_header(const std::string& d, int& w, int& h, size_t& off) {
  if (d.size() < 2 || d[0] != 'P' || d[1] != '5') return false;
  size_t p = 2;
  int vals[3];
  for (int k = 0; k < 3; ++k) {
    while (p < d.size() && (std::isspace(static_cast<unsigned char>(d[p])) || d[p] == '#')) {
      if (d[p] == '#')
        while (p < d.size() && d[p] != '\n') ++p;
      else
        ++p;
    }
    size_t e = p;
    while (e < d.size() && std::isdigit(static_cast<unsigned char>(d[e]))) ++e;
    if (e == p) return false;
    vals[k] = std::atoi(d.substr(p, e - p).c_str());
    p = e;
  }
  w = vals[0];
  h = vals[1];
  off = p + 1;
  return vals[2] == 255 && w > 0 && h > 0;
}

class FileSource final : public FrameSource {
 public:
  explicit FileSource(std::string path) : path_(std::move(path)) {}
  ~FileSource() override { close(); }
  std::string kind() const override { return "file"; }

  bool open(const VideoMode& want, std::string& err) override {
    close();
    entries_.clear();
    if (fs::is_dir(path_)) {
      for (const auto& n : fs::list_dir(path_)) {
        std::string lower = n;
        for (auto& c : lower) c = char(std::tolower(static_cast<unsigned char>(c)));
        bool jpg = lower.ends_with(".jpg") || lower.ends_with(".jpeg");
        bool pgm = lower.ends_with(".pgm");
        if (!jpg && !pgm) continue;
        std::string p = path_ + "/" + n;
        entries_.push_back({p, 0, uint64_t(std::max<int64_t>(0, fs::file_size(p))), pgm});
      }
      if (entries_.empty()) {
        err = "no .jpg/.jpeg/.pgm images in " + path_;
        return false;
      }
    } else if (path_.ends_with(".mkv") || path_.ends_with(".mka") || path_.ends_with(".webm")) {
      if (!index_mkv(path_, entries_, err)) return false;
    } else if (path_.ends_with(".mjpeg") || path_.ends_with(".mjpg")) {
      if (!index_mjpeg_stream(path_, entries_, err)) return false;
    } else {
      err = "file: expected an image directory, .mkv or .mjpeg (got " + path_ + ")";
      return false;
    }
    // Probe the first frame for the size / format.
    std::vector<uint8_t> first;
    if (!load(0, first)) {
      err = "cannot read first frame";
      return false;
    }
    int w = 0, h = 0;
    if (entries_[0].pgm) {
      size_t off;
      std::string s(first.begin(), first.end());
      if (!parse_pgm_header(s, w, h, off)) {
        err = "bad PGM header";
        return false;
      }
      fmt_ = PixelFormat::GREY;
    } else {
      auto dec = make_turbo_luma_decoder();
      if (!dec->header(first.data(), first.size(), w, h)) {
        err = "first frame is not a decodable JPEG";
        return false;
      }
      fmt_ = PixelFormat::MJPG;
    }
    mode_ = {w, h, std::clamp(want.fps, 1.0, 240.0), pixel_format_name(fmt_)};
    for (auto& b : bufs_) {
      b.data.clear();
      b.held = false;
    }
    next_ = 0;
    seq_ = 0;
    t_next_ = mono_us();
    open_ = true;
    log::info("file source {}: {} frames, {}x{} {}", path_, entries_.size(), w, h, mode_.format);
    return true;
  }

  void close() override {
    for (int i = 0; i < 200; ++i) {
      bool held = false;
      {
        std::lock_guard lk(mu_);
        for (auto& b : bufs_) held |= b.held;
      }
      if (!held) break;
      usleep(10000);
    }
    open_ = false;
  }
  bool is_open() const override { return open_; }
  VideoMode mode() const override { return mode_; }
  std::vector<VideoMode> modes() override { return {mode_}; }
  std::vector<ControlInfo> controls() override { return {}; }
  bool set_control(const std::string& id, double, std::string& err) override {
    err = "file source has no control " + id;
    return false;
  }
  DeviceInfo device() override { return {"file replay", "file:" + path_, "file", ""}; }

  GrabStatus grab(SourceFrame& f, int timeout_ms, std::string& err) override {
    if (!open_) {
      err = "not open";
      return GrabStatus::Error;
    }
    const int64_t now = mono_us();
    if (t_next_ - now > int64_t(timeout_ms) * 1000) {
      usleep(useconds_t(timeout_ms) * 1000);
      return GrabStatus::Timeout;
    }
    sleep_until_mono_us(t_next_);
    const int64_t period = int64_t(1e6 / mode_.fps);
    t_next_ += period;
    if (mono_us() - t_next_ > 4 * period) t_next_ = mono_us() + period;   // fell behind: resync
    int bi = -1;
    {
      std::lock_guard lk(mu_);
      for (int i = 0; i < 3; ++i)
        if (!bufs_[i].held) {
          bi = i;
          break;
        }
      if (bi >= 0) bufs_[bi].held = true;
    }
    if (bi < 0) return GrabStatus::Timeout;
    Buf& b = bufs_[bi];
    size_t idx = next_++ % entries_.size();
    if (!load(idx, b.data)) {
      std::lock_guard lk(mu_);
      b.held = false;
      err = "read failed: " + entries_[idx].path;
      return GrabStatus::Error;
    }
    b.data.reserve(b.data.size() + 64);   // SIMD over-read padding (before any pointer is taken)
    f = SourceFrame{};
    if (entries_[idx].pgm) {
      int w, h;
      size_t off;
      std::string s(b.data.begin(), b.data.begin() + std::min<size_t>(b.data.size(), 64));
      if (!parse_pgm_header(s, w, h, off) || b.data.size() < off + size_t(w) * h) {
        std::lock_guard lk(mu_);
        b.held = false;
        err = "bad PGM";
        return GrabStatus::Error;
      }
      f.data = b.data.data() + off;
      f.bytes = size_t(w) * size_t(h);
      f.width = w;
      f.height = h;
      f.stride = w;
      f.format = PixelFormat::GREY;
    } else {
      f.data = b.data.data();
      f.bytes = b.data.size();
      f.width = mode_.width;
      f.height = mode_.height;
      f.format = PixelFormat::MJPG;
    }
    f.readable = f.bytes + 64 <= b.data.capacity() - size_t(f.data - b.data.data()) ? f.bytes + 64 : f.bytes;
    f.t_dequeue_us = mono_us();
    f.t_stamp_us = f.t_dequeue_us;
    f.ts_source = TsSource::KernelSOE;   // replay: "now" is the capture instant
    f.seq = seq_++;
    f.index = bi;
    return GrabStatus::Ok;
  }

  void release(SourceFrame& f) override {
    if (f.index < 0) return;
    std::lock_guard lk(mu_);
    bufs_[f.index].held = false;
    f.index = -1;
  }
  uint64_t skipped() const override { return 0; }

 private:
  bool load(size_t i, std::vector<uint8_t>& out) {
    const auto& e = entries_[i];
    int fd = ::open(e.path.c_str(), O_RDONLY | O_CLOEXEC);
    if (fd < 0) return false;
    size_t size = e.size;
    if (size == 0 || size > (256u << 20)) {
      ::close(fd);
      return false;
    }
    out.resize(size);
    size_t got = 0;
    while (got < size) {
      ssize_t n = ::pread(fd, out.data() + got, size - got, off_t(e.offset + got));
      if (n <= 0) break;
      got += size_t(n);
    }
    ::close(fd);
    out.resize(got);
    return got == size;
  }

  struct Buf {
    std::vector<uint8_t> data;
    bool held = false;
  };
  std::string path_;
  std::vector<FrameRefEntry> entries_;
  PixelFormat fmt_ = PixelFormat::MJPG;
  VideoMode mode_;
  std::mutex mu_;
  Buf bufs_[3];
  size_t next_ = 0;
  uint32_t seq_ = 0;
  int64_t t_next_ = 0;
  std::atomic<bool> open_{false};
};

}  // namespace

std::unique_ptr<FrameSource> make_file_source(const std::string& path, std::string& err) {
  if (path.empty() || path.find('\0') != std::string::npos) {
    err = "file: needs a path";
    return nullptr;
  }
  return std::make_unique<FileSource>(path);
}

}  // namespace hyperion
