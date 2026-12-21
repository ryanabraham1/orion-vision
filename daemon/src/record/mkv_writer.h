// Crash-safe Matroska writer for V_MJPEG with true per-frame timestamps (µs TimestampScale).
//
// Layout: EBML header, Segment (size patched on close; "unknown" until then), SeekHead in a
// reserved Void (filled on close), Info (Duration patched on close), Tracks, then one Cluster per
// frame written with a single write() call, Cues appended on close. A file cut off at any point
// (power loss) is still a valid Matroska stream up to the last complete cluster: the Segment has
// unknown size and every cluster is self-contained, so ffmpeg/VLC play it up to the cut.
#pragma once

#include <cstdint>
#include <string>
#include <vector>

namespace orion {

class MkvWriter {
 public:
  ~MkvWriter();
  /// `nominal_fps` > 0 is written as the track's DefaultDuration (players and ffprobe then report a
  /// frame rate instead of 0/0, and every packet has a duration); the per-frame timestamps stay the
  /// real capture times (variable frame rate).
  bool open(const std::string& path, int width, int height, std::string& err, double nominal_fps = 0);
  /// `pts_us` relative to the first frame; the file's timestamps always start at 0 (the first frame's
  /// pts is subtracted) and never go backwards. `payload_offset` receives the
  /// absolute file offset of the JPEG bytes.
  bool write_frame(const uint8_t* jpeg, size_t n, int64_t pts_us, uint64_t& payload_offset, std::string& err);
  /// fdatasync (bounded loss on power cut); call ~1 Hz from the writer thread.
  void sync();
  bool close(std::string* err = nullptr);
  bool is_open() const { return fd_ >= 0; }
  uint64_t bytes() const { return pos_; }
  uint64_t frames() const { return frames_; }

 private:
  bool write_all(const void* p, size_t n, std::string& err);
  int fd_ = -1;
  uint64_t pos_ = 0;
  uint64_t segment_data_start_ = 0;
  uint64_t segment_size_pos_ = 0;
  uint64_t seekhead_pos_ = 0, seekhead_space_ = 0;
  uint64_t info_pos_ = 0, tracks_pos_ = 0;
  uint64_t duration_pos_ = 0;
  int64_t last_pts_ = 0;
  int64_t frame_us_ = 16667;   // nominal frame period (Duration of the last frame)
  int64_t first_pts_ = -1;
  uint64_t frames_ = 0;
  struct Cue {
    int64_t t;
    uint64_t cluster_rel;
  };
  std::vector<Cue> cues_;
  int64_t last_cue_t_ = -1000000000;
  std::vector<uint8_t> hdr_;
};

}  // namespace orion
