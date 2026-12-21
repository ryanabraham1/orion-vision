// Dark-region detector (DetectorConfig::pattern_fit): groups dark pixels directly, fits the outer
// border of each region on native pixels, decodes, then refits the whole decoded pattern.
// Replaces the boundary-point clustering and quad fitting of the default path. Output does not
// depend on the thread count.
#pragma once

#include <cmath>
#include <cstdint>
#include <vector>

#include "fast/fast_internal.h"
#include "fast/kernels.h"
#include "fast/thread_pool.h"

namespace orion::detail::fast {

struct Point {
  double x, y;
  Point operator+(Point b) const { return {x + b.x, y + b.y}; }
  Point operator-(Point b) const { return {x - b.x, y - b.y}; }
  Point operator*(double v) const { return {x * v, y * v}; }
  double dot(Point b) const { return x * b.x + y * b.y; }
  double len() const { return std::sqrt(dot(*this)); }
  Point perp() const { return {y, -x}; }
};

class DarkQuads {
 public:
  struct Frame {
    int contrast = 0;      // smallest tile contrast treated as an edge
    bool smeared = false;  // camera motion (or defocus) blurs the whole frame by about 3 px or more
    bool grey_borders = false;  // the same on more evidence, as adapting the threshold costs tags if wrong
  };
  /// Properties of the full frame, which window runs share: `min_contrast` raised by the sensor
  /// noise, and whether even the sharpest edges are soft.
  static Frame inspect(const Img& im, int min_contrast);
  struct Stats {
    uint32_t segment_us = 0, decode_us = 0;
    uint32_t num_regions = 0, num_quads = 0;
  };
  /// Append the detections whose dark region lies in the window [x0, x1) x [y0, y1) of `im` (x0, y0
  /// multiples of 4), in raster order, de-duplicated. `unprovable` == nullptr: all of them.
  /// Otherwise `out` gets the ones that are bit-identical to a full-frame run: everything is
  /// computed from the full image, so that only takes a region clear of the window border. The
  /// others go to `unprovable` without the final corner fit.
  void run(const Img& im, const Roi& window, const FamilyInfo& fam, const DecodeTable& table, const DecodeParams& dp, const Frame& frame,
           const Kernels& k, ThreadPool& pool, std::vector<Detection>& out,
           std::vector<Detection>* unprovable, Stats& st);

 private:
  struct DarkRun {
    int16_t l, r, y;  // inclusive
    int32_t link;     // union-find parent within the strip, then the region index
    int32_t next;     // next run of the region
  };
  struct Region {
    int32_t l, r, t, b, area, head, tail, parent;
  };
  struct Strip {
    int runs = 0, regions = 0;
    int first_row_end = 0, last_row_begin = 0;
  };
  struct Scratch {
    Buf<uint8_t> mn[3], mx[3], dmn, dmx, thr, valid;
    Buf<uint64_t> wbits, bbits;
    Buf<int16_t> left, right;  // row extents of the region being fitted
  };
  struct Slot {
    Detection d;
    bool ok, quad, whole;  // whole: the region does not touch the window border
  };
  void label_strip(const Img& im, const Kernels& k, int s, Scratch& ws);
  void stitch(int nstrips);
  bool clear_of_window(const Region& b) const;
  bool try_region(const Img& im, const Region& b, int16_t* left, int16_t* right, Slot& slot) const;
  bool read_smeared(const Img& im, const Quad& q, Detection& d) const;
  bool fit_corners(const Img& im, const Point (&p)[4], double area, double min_side, Slot& slot) const;
  int32_t region_root(int32_t i);

  const FamilyInfo* fam_ = nullptr;
  const DecodeTable* table_ = nullptr;
  DecodeParams dp_;
  Frame frame_;
  Roi win_;
  int end_x_ = 0, end_y_ = 0;  // image size in whole tiles, px
  int run_cap_ = 0, region_cap_ = 0;  // per strip
  Buf<DarkRun> runs_;
  Buf<Region> regions_;
  std::vector<Strip> strips_;
  std::vector<Scratch> scratch_;
  Vec<int32_t> cand_;
  Buf<Slot> slots_;
  std::vector<Detection> found_;
  Vec<uint8_t> whole_;
};

}  // namespace orion::detail::fast
