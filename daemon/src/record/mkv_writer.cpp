#include "record/mkv_writer.h"
#include "core/fault_hooks.h"

#include <fcntl.h>
#include <sys/uio.h>
#include <unistd.h>

#include <algorithm>
#include <cerrno>
#include <cmath>
#include <cstring>

namespace orion {

namespace {

void put_id(std::vector<uint8_t>& b, uint32_t id) {
  if (id >= 0x1000000) b.push_back(uint8_t(id >> 24));
  if (id >= 0x10000) b.push_back(uint8_t(id >> 16));
  if (id >= 0x100) b.push_back(uint8_t(id >> 8));
  b.push_back(uint8_t(id));
}

void put_size(std::vector<uint8_t>& b, uint64_t size, int len = 0) {
  if (len == 0) {
    len = 1;
    while (len < 8 && size >= (uint64_t(1) << (7 * len)) - 1) ++len;
  }
  uint64_t v = size | (uint64_t(1) << (7 * len));
  for (int i = len - 1; i >= 0; --i) b.push_back(uint8_t(v >> (8 * i)));
}

void put_uint(std::vector<uint8_t>& b, uint32_t id, uint64_t v) {
  int n = 1;
  while (n < 8 && (v >> (8 * n))) ++n;
  put_id(b, id);
  put_size(b, uint64_t(n));
  for (int i = n - 1; i >= 0; --i) b.push_back(uint8_t(v >> (8 * i)));
}

void put_str(std::vector<uint8_t>& b, uint32_t id, const std::string& s) {
  put_id(b, id);
  put_size(b, s.size());
  b.insert(b.end(), s.begin(), s.end());
}

void put_f64(std::vector<uint8_t>& b, uint32_t id, double d) {
  put_id(b, id);
  put_size(b, 8);
  uint64_t u;
  std::memcpy(&u, &d, 8);
  for (int i = 7; i >= 0; --i) b.push_back(uint8_t(u >> (8 * i)));
}

void put_master(std::vector<uint8_t>& b, uint32_t id, const std::vector<uint8_t>& body) {
  put_id(b, id);
  put_size(b, body.size());
  b.insert(b.end(), body.begin(), body.end());
}

void put_void(std::vector<uint8_t>& b, size_t total) {
  // Void element occupying exactly `total` bytes (total >= 9): ID(1) + 8-byte size + payload.
  b.push_back(0xEC);
  put_size(b, total - 9, 8);
  b.insert(b.end(), total - 9, 0);
}

}  // namespace

MkvWriter::~MkvWriter() { close(); }

bool MkvWriter::write_all(const void* p, size_t n, std::string& err) {
  const uint8_t* c = static_cast<const uint8_t*>(p);
  size_t off = 0;
  while (off < n) {
    ssize_t w = fault_hooks::enospc.load(std::memory_order_relaxed) ? (errno = ENOSPC, -1) : ::write(fd_, c + off, n - off);
    if (w < 0) {
      if (errno == EINTR) continue;
      err = std::string("write: ") + std::strerror(errno);
      return false;
    }
    off += size_t(w);
  }
  pos_ += n;
  return true;
}

bool MkvWriter::open(const std::string& path, int width, int height, std::string& err, double nominal_fps) {
  close();
  fd_ = ::open(path.c_str(), O_WRONLY | O_CREAT | O_EXCL | O_CLOEXEC, 0644);
  if (fd_ < 0) {
    err = "open " + path + ": " + std::strerror(errno);
    return false;
  }
  pos_ = 0;
  frames_ = 0;
  first_pts_ = -1;
  last_pts_ = 0;
  frame_us_ = nominal_fps > 0 ? std::max<int64_t>(1, std::llround(1e6 / nominal_fps)) : 16667;
  cues_.clear();
  last_cue_t_ = -1000000000;
  std::vector<uint8_t> b;
  // EBML header
  std::vector<uint8_t> eh;
  put_uint(eh, 0x4286, 1);
  put_uint(eh, 0x42F7, 1);
  put_uint(eh, 0x42F2, 4);
  put_uint(eh, 0x42F3, 8);
  put_str(eh, 0x4282, "matroska");
  put_uint(eh, 0x4287, 4);
  put_uint(eh, 0x4285, 2);
  put_master(b, 0x1A45DFA3, eh);
  // Segment, unknown size (8-byte vint, patched on close)
  put_id(b, 0x18538067);
  segment_size_pos_ = b.size();
  b.push_back(0x01);
  for (int i = 0; i < 7; ++i) b.push_back(0xFF);
  segment_data_start_ = b.size();
  // Reserved space for SeekHead
  seekhead_pos_ = b.size();
  seekhead_space_ = 96;
  put_void(b, seekhead_space_);
  // Info
  info_pos_ = b.size();
  std::vector<uint8_t> info;
  put_uint(info, 0x2AD7B1, 1000);   // TimestampScale: 1 µs
  put_str(info, 0x4D80, "oriond");
  put_str(info, 0x5741, "oriond");
  size_t dur_in_info = info.size();
  put_f64(info, 0x4489, 0.0);       // Duration (patched on close)
  std::vector<uint8_t> info_el;
  put_id(info_el, 0x1549A966);
  put_size(info_el, info.size());
  duration_pos_ = info_pos_ + info_el.size() + dur_in_info + 3;   // id(2)+size(1) then 8 bytes
  info_el.insert(info_el.end(), info.begin(), info.end());
  b.insert(b.end(), info_el.begin(), info_el.end());
  // Tracks
  tracks_pos_ = b.size();
  std::vector<uint8_t> video, entry, tracks;
  put_uint(video, 0xB0, uint64_t(width));
  put_uint(video, 0xBA, uint64_t(height));
  put_uint(entry, 0xD7, 1);
  put_uint(entry, 0x73C5, 1);
  put_uint(entry, 0x83, 1);
  put_uint(entry, 0x9C, 0);
  put_str(entry, 0x86, "V_MJPEG");
  if (nominal_fps > 0) put_uint(entry, 0x23E383, uint64_t(std::llround(1e9 / nominal_fps)));   // DefaultDuration, ns
  put_master(entry, 0xE0, video);
  put_master(tracks, 0xAE, entry);
  put_master(b, 0x1654AE6B, tracks);
  if (!write_all(b.data(), b.size(), err)) {
    ::close(fd_);
    fd_ = -1;
    return false;
  }
  return true;
}

bool MkvWriter::write_frame(const uint8_t* jpeg, size_t n, int64_t pts_us, uint64_t& payload_offset, std::string& err) {
  if (fd_ < 0) {
    err = "not open";
    return false;
  }
  if (first_pts_ < 0) first_pts_ = pts_us;
  pts_us -= first_pts_;                          // the file starts at 0 whatever the caller's origin
  if (pts_us < last_pts_) pts_us = last_pts_;   // never go backwards
  last_pts_ = pts_us;
  const uint64_t cluster_pos = pos_;
  // Cluster { Timestamp, SimpleBlock { track 1, rel 0, keyframe, data } }
  hdr_.clear();
  std::vector<uint8_t> ts;
  put_uint(ts, 0xE7, uint64_t(pts_us));
  const uint64_t block_size = 4 + n;
  std::vector<uint8_t> blk_hdr;
  put_id(blk_hdr, 0xA3);
  put_size(blk_hdr, block_size);
  blk_hdr.push_back(0x81);   // track 1
  blk_hdr.push_back(0);      // relative timecode 0
  blk_hdr.push_back(0);
  blk_hdr.push_back(0x80);   // keyframe
  const uint64_t cluster_body = ts.size() + blk_hdr.size() + n;
  put_id(hdr_, 0x1F43B675);
  put_size(hdr_, cluster_body);
  hdr_.insert(hdr_.end(), ts.begin(), ts.end());
  hdr_.insert(hdr_.end(), blk_hdr.begin(), blk_hdr.end());
  payload_offset = pos_ + hdr_.size();
  iovec iov[2] = {{hdr_.data(), hdr_.size()}, {const_cast<uint8_t*>(jpeg), n}};
  size_t total = hdr_.size() + n, done = 0;
  while (done < total) {
    ssize_t w;
    if (fault_hooks::enospc.load(std::memory_order_relaxed)) {
      // Simulated full disk: a partial write followed by ENOSPC.
      (void)!::write(fd_, hdr_.data(), hdr_.size());
      errno = ENOSPC;
      w = -1;
    } else {
      w = ::writev(fd_, iov, 2);
    }
    if (w < 0) {
      if (errno == EINTR) continue;
      err = std::string("write: ") + std::strerror(errno);
      // Truncate the partial cluster so the file stays clean.
      if (ftruncate(fd_, off_t(cluster_pos)) == 0) lseek(fd_, off_t(cluster_pos), SEEK_SET);
      pos_ = cluster_pos;
      return false;
    }
    done += size_t(w);
    // advance iovecs
    size_t adv = size_t(w);
    for (auto& v : iov) {
      size_t k = std::min(adv, v.iov_len);
      v.iov_base = static_cast<uint8_t*>(v.iov_base) + k;
      v.iov_len -= k;
      adv -= k;
    }
  }
  pos_ += total;
  ++frames_;
  if (pts_us - last_cue_t_ >= 500000) {
    cues_.push_back({pts_us, cluster_pos - segment_data_start_});
    last_cue_t_ = pts_us;
  }
  return true;
}

void MkvWriter::sync() {
  if (fd_ >= 0) ::fdatasync(fd_);
}

bool MkvWriter::close(std::string* err) {
  if (fd_ < 0) return true;
  bool ok = true;
  std::string e;
  // Cues
  const uint64_t cues_pos = pos_;
  std::vector<uint8_t> cues_body;
  for (const auto& c : cues_) {
    std::vector<uint8_t> tp, cp;
    put_uint(tp, 0xF7, 1);
    put_uint(tp, 0xF1, c.cluster_rel);
    put_uint(cp, 0xB3, uint64_t(c.t));
    put_master(cp, 0xB7, tp);
    put_master(cues_body, 0xBB, cp);
  }
  std::vector<uint8_t> cues;
  if (!cues_.empty()) put_master(cues, 0x1C53BB6B, cues_body);
  if (!cues.empty() && !write_all(cues.data(), cues.size(), e)) ok = false;
  if (ok) {
    // SeekHead into the reserved Void
    std::vector<uint8_t> sh_body;
    auto seek = [&](uint32_t id, uint64_t pos) {
      std::vector<uint8_t> s, idb;
      put_id(idb, id);
      put_id(s, 0x53AB);
      put_size(s, idb.size());
      s.insert(s.end(), idb.begin(), idb.end());
      put_uint(s, 0x53AC, pos - segment_data_start_);
      put_master(sh_body, 0x4DBB, s);
    };
    seek(0x1549A966, info_pos_);
    seek(0x1654AE6B, tracks_pos_);
    if (!cues.empty()) seek(0x1C53BB6B, cues_pos);
    std::vector<uint8_t> sh;
    put_master(sh, 0x114D9B74, sh_body);
    if (sh.size() + 9 <= seekhead_space_) {
      put_void(sh, seekhead_space_ - sh.size());
      if (pwrite(fd_, sh.data(), sh.size(), off_t(seekhead_pos_)) != ssize_t(sh.size())) ok = false;
    }
    // Duration (µs units, float)
    double dur = double(last_pts_ + frame_us_);
    uint64_t u;
    std::memcpy(&u, &dur, 8);
    uint8_t d8[8];
    for (int i = 0; i < 8; ++i) d8[i] = uint8_t(u >> (8 * (7 - i)));
    if (frames_ > 0 && pwrite(fd_, d8, 8, off_t(duration_pos_)) != 8) ok = false;
    // Segment size
    uint64_t seg = pos_ - segment_data_start_;
    uint8_t s8[8];
    uint64_t v = seg | (uint64_t(1) << 56);
    for (int i = 0; i < 8; ++i) s8[i] = uint8_t(v >> (8 * (7 - i)));
    if (pwrite(fd_, s8, 8, off_t(segment_size_pos_)) != 8) ok = false;
  }
  ::fsync(fd_);
  ::close(fd_);
  fd_ = -1;
  if (!ok && err) *err = e.empty() ? "finalize failed" : e;
  return ok;
}

}  // namespace orion
