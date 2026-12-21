// Internal data structures of the fast backend.
#pragma once

#include <cstdint>
#include <cstring>
#include <memory>
#include <vector>

#include "orion/detector.h"
#include "fast/kernels.h"
#include "tag_family_internal.h"

namespace orion::detail::fast {

/// Gray image view used internally (no ownership).
struct Img {
  const uint8_t* buf = nullptr;
  int w = 0, h = 0, stride = 0;
  uint8_t at(int x, int y) const { return buf[static_cast<ptrdiff_t>(y) * stride + x]; }
};

/// Uninitialised growable buffer: like std::vector for trivially-copyable T, but grow() never
/// value-initialises (pages are only touched when written) and never shrinks. Capacity is kept
/// across frames, so after warm-up there is no allocation.
template <class T>
class Buf {
 public:
  Buf() = default;
  Buf(const Buf&) = delete;
  Buf& operator=(const Buf&) = delete;
  Buf(Buf&& o) noexcept : p_(std::move(o.p_)), cap_(o.cap_) { o.cap_ = 0; }
  Buf& operator=(Buf&& o) noexcept {
    p_ = std::move(o.p_);
    cap_ = o.cap_;
    o.cap_ = 0;
    return *this;
  }
  /// Ensure capacity >= n (contents are NOT preserved when growing).
  void reserve_discard(size_t n) {
    if (n <= cap_) return;
    size_t c = cap_ ? cap_ : 64;
    while (c < n) c *= 2;
    p_.reset(new T[c]);
    cap_ = c;
  }
  /// Ensure capacity >= n, preserving the first `keep` elements.
  void reserve_keep(size_t n, size_t keep) {
    if (n <= cap_) return;
    size_t c = cap_ ? cap_ : 64;
    while (c < n) c *= 2;
    std::unique_ptr<T[]> q(new T[c]);
    if (keep) std::memcpy(static_cast<void*>(q.get()), p_.get(), keep * sizeof(T));
    p_ = std::move(q);
    cap_ = c;
  }
  T* data() { return p_.get(); }
  const T* data() const { return p_.get(); }
  T& operator[](size_t i) { return p_[i]; }
  const T& operator[](size_t i) const { return p_[i]; }
  size_t capacity() const { return cap_; }

 private:
  std::unique_ptr<T[]> p_;
  size_t cap_ = 0;
};

/// Simple append buffer with stable capacity.
template <class T>
struct Vec {
  Buf<T> b;
  size_t n = 0;
  void clear() { n = 0; }
  void push(const T& v) {
    if (n == b.capacity()) b.reserve_keep(n + 1, n);
    b[n++] = v;
  }
  T* grow(size_t k) {  // append k uninitialised elements, return pointer to the first
    if (n + k > b.capacity()) b.reserve_keep(n + k, n);
    T* p = b.data() + n;
    n += k;
    return p;
  }
  size_t size() const { return n; }
  T& operator[](size_t i) { return b[i]; }
  const T& operator[](size_t i) const { return b[i]; }
  T* data() { return b.data(); }
  const T* data() const { return b.data(); }
};

/// A horizontal run of same-class pixels in one row: [x0, x1), white or black.
struct Run {
  uint16_t x0c;  // x0 | (white << 15)
  uint16_t x1;
  int x0() const { return x0c & 0x7fff; }
  int white() const { return x0c >> 15; }
};

/// Boundary point between a white and a black pixel, in half-pixel units (upstream struct pt).
struct Pt {
  uint16_t x, y;
  int8_t gx, gy;  // sign of the gradient (upstream stores +-255 / 0)
};

/// Horizontal span emitted by a strip before clusters are gathered.
struct EPt {
  uint32_t cluster;  // strip-local cluster index
  Pt p;
  uint16_t length;  // half-pixel x advances by two per point
};

/// Upstream quad: corners in the quad image's coordinates (upstream pixel-centre-at-0.5 units).
struct Quad {
  double p[4][2];
  bool reversed_border;
};

/// Parameters for quad fitting (upstream apriltag_quad_thresh_params, same types).
struct QuadParams {
  bool fast_quads = false;
  int min_cluster_pixels = 5;
  int max_nmaxima = 10;
  float cos_critical_rad = 0.98480775f;
  float max_line_fit_mse = 10.0f;
  int tag_width = 8;          // smallest family width_at_border (scaled by decimation, >= 3)
  float max_aspect = 0;       // reject clusters with a longer bbox side > max_aspect x the shorter (0 = off)
  bool normal_border = true;
  bool reversed_border = false;
};

struct LineFitPt {
  double Mx, My, Mxx, Myy, Mxy, W;
};

/// Per-thread scratch for quad fitting (sized to the largest cluster seen).
struct QuadScratch {
  Buf<Pt> pts, tmp;
  Buf<float> slope, slope_tmp;
  Buf<uint32_t> idx, idx_tmp, ord, ord_tmp, blk;
  Buf<LineFitPt> lfps;
  Buf<double> errs, errs_tmp;
  Buf<int> maxima;
  Buf<double> maxima_errs, maxima_errs_sorted;
  // Memo of segment fits between error maxima (indices < kMaxMaxima, valid when stamp == gen).
  static constexpr int kMaxMaxima = 64;  // >= the clamp applied to max_nmaxima
  struct Seg {
    double err, mse, nx, ny;
  };
  Buf<Seg> seg;
  Buf<uint32_t> seg_stamp;
  uint32_t seg_gen = 0;
  void ensure(size_t n);
};

/// Fit a quad to one cluster (upstream fit_quad semantics). `pts` is modified (sorted by angle).
bool fit_quad(const Img& im, Pt* pts, int sz, const QuadParams& qp, QuadScratch& s, Quad& out);

/// Quick decode table (upstream quick_decode semantics): rcode -> (id, hamming).
class DecodeTable {
 public:
  void build(const FamilyInfo& fam, int max_hamming);
  /// Returns false if no rotation of rcode is within max_hamming of a code.
  bool lookup(uint64_t rcode, int& id, int& hamming, int& rotation) const;
  /// Brute force: true if some rotation of rcode is within max_d bits of any code.
  bool any_within(uint64_t rcode, int max_d) const;
  int max_hamming() const { return max_hamming_; }

 private:
  struct Entry {
    uint64_t code;
    uint16_t id;
    uint8_t hamming;
  };
  std::vector<Entry> table_;
  uint64_t mask_ = 0;
  int nbits_ = 0;
  int max_hamming_ = -1;
  const FamilyInfo* fam_ = nullptr;
};

struct DecodeParams {
  bool recover = false;    // retry marginal codes; also reports the margin of a failed decode
  bool third_bit = false;  // with recover: accept one bit beyond the table (max_hamming >= 3)
  bool unsmear = false;    // undo motion along a tag axis before the lookup
  bool fast_quads = false;
  float quad_decimate = 1.0f;
  bool refine_edges = true;
  bool subpixel_refine = true;
  double decode_sharpening = 0.25;
  bool prefilter = false;  // trial decode before refine_edges (evaluated; off: not exact, ~0.1 ms gain)
  double prefilter_cell_px = 2.0;  // minimum cell size (px) for the trial decode
};

/// Refine (optionally), decode and, on success, produce a detection in upstream coordinates
/// (+0.5 convention). Returns true if decoded. `q` may be modified (edge refinement).
bool refine_and_decode(const Img& full, const FamilyInfo& fam, const DecodeTable& table, const DecodeParams& dp,
                       Quad& q, Detection& det);

/// Additional sub-pixel corner refinement on a decoded detection (OpenCV convention in and out).
void subpixel_refine_detection(const Img& full, const FamilyInfo& fam, Detection& det);

/// Homography from tag corners (-1,1),(1,1),(1,-1),(-1,-1) to pixel corners c[0..3].
bool homography_from_corners(const double c[4][2], double H[9]);

struct PatternCorners {
  double corners[4][2];
  double cov[4][3];  // propagated {xx, xy, yy}, px^2, before calibration
  double blur[4][3];  // squared excess edge spread along the two tag axes, as a covariance, px^2
};
/// Corners from all black/white cell boundaries of the decoded tag `id` (OpenCV convention in and
/// out; H maps the tag square to pixels). False if too few boundaries are visible.
bool fit_tag_pattern(const Img& im, const FamilyInfo& fam, int id, const double H[9], PatternCorners& out);

struct TagSmear {
  double motion = 0, spread = 0;  // cells
  double misfit = 0;              // rms residual / black-white range
  double agreement = 0;           // share of the samples that fit
};
/// The same for tags smeared by motion: draws the tag with the smear and fits that to the pixels.
/// False if the tag is not smeared or the image does not look like it.
bool fit_smeared_tag(const Img& im, const FamilyInfo& fam, int id, const double H[9], PatternCorners& out, TagSmear& smear);

}  // namespace orion::detail::fast
