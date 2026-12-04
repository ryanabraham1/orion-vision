// Strip pipeline of the fast backend: adaptive threshold -> run-length rows -> union-find on runs
// -> boundary points between large white/black components.
#pragma once

#include <atomic>

#include "fast/fast_internal.h"

namespace hyperion::detail::fast {

/// Global per-frame segmentation state (indices of runs are row-sparse: row y owns
/// [y * w, y * w + row_len[y]), so strips can be filled independently and in parallel).
struct SegState {
  int w = 0, h = 0, words = 0;
  Buf<uint64_t> wbits, bbits;  // per row ternary classification bitmasks (h * words)
  Buf<Run> runs;               // h * w (sparse)
  Buf<uint32_t> parent;        // union-find parent (same indexing)
  Buf<uint32_t> root;          // flattened root (same indexing)
  Buf<uint32_t> size;          // component pixel count (valid at root indices)
  Buf<uint32_t> row_len;       // runs per row
  void ensure(int w_, int h_);
};

/// Scratch for one strip's thresholding.
struct ThreshScratch {
  Buf<uint8_t> mn[3], mx[3];  // raw tile rows ty-1, ty, ty+1 (ring)
  Buf<uint8_t> dmn, dmx;      // dilated tile row
  Buf<uint8_t> thr, valid;    // per-pixel threshold / validity for the current tile row
  Buf<Run> wr, br;            // per-row temp runs
  void ensure(int w);
};

/// Threshold rows [y0, y1) of `im` into seg.wbits/bbits, extract runs, union within the strip and
/// compress paths. Upstream threshold() semantics (4x4 tiles, 3x3 tile min/max dilation,
/// min_white_black_diff, partial tiles use the last full tile without the contrast check).
void threshold_and_label_strip(const Img& im, const Kernels& k, int min_wb_diff, int y0, int y1, SegState& seg,
                               ThreshScratch& ts);

/// Union row y with row y-1 (used to stitch strips; serial).
void union_rows(SegState& seg, int y);

/// Resolve roots for runs of rows [y0, y1) (read-only finds) and add pixel counts to root sizes
/// (atomic). seg.size must have been zeroed for every run index of the frame beforehand.
void resolve_strip(SegState& seg, int y0, int y1);

/// Per-worker cluster hash (pair of component roots -> strip-local cluster index).
struct PairMap {
  struct Slot {
    uint64_t key;
    uint32_t val;
    uint32_t gen;
  };
  Buf<Slot> slots;
  size_t cap = 0, used = 0;
  uint32_t gen = 0;
  void reset();  // O(1)
  /// Grow to at least `c` slots (power of two); contents discarded. No-op if already large enough.
  void ensure_capacity(size_t c);
  /// Returns existing value or inserts `next`, setting inserted=true.
  uint32_t find_or_insert(uint64_t key, uint32_t next, bool& inserted);
  void grow();
};

/// Output of one strip's boundary-point pass.
struct StripPoints {
  Vec<EPt> pts;
  Vec<uint64_t> keys;     // strip-local cluster -> pair key
  Vec<uint32_t> counts;   // strip-local cluster -> points
  Vec<uint32_t> to_global;
  Vec<uint32_t> cursor;
  void clear() {
    pts.clear();
    keys.clear();
    counts.clear();
  }
};

/// Emit boundary points for pixel rows y in [y0, y1) (paired with y+1), upstream
/// gradient_clusters() semantics. Stops (returns false) if more than max_points would be emitted.
bool boundary_points_strip(const SegState& seg, int y0, int y1, PairMap& map, StripPoints& out, size_t max_points);

}  // namespace hyperion::detail::fast
