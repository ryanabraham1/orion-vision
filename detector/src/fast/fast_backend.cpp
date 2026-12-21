// The fast backend: orchestration of the strip pipeline, clustering, quad fitting and decoding.
//
// Phases per detect() (all buffers persistent; no heap allocation after warm-up):
//   0  preprocess (decimate / blur) — only if configured
//   1  [parallel over strips] threshold + run extraction + strip-local union-find
//   2  [serial] stitch strips (union of the boundary rows)
//   3  [parallel] resolve roots, accumulate component sizes
//   4  [parallel] boundary points per strip (strip-local clusters)
//   5  [serial] merge strip clusters into global clusters, filter by size, assign offsets
//   6  [parallel] scatter points into per-cluster contiguous ranges (raster order kept)
//   7  [parallel over clusters] quad fitting
//   8  [parallel over quads] edge refinement, decode
//   9  [serial] collect in cluster order, de-duplicate
//  10  [parallel over detections] sub-pixel corner refinement (subpixel.cpp)
// Strip partitioning is fixed (independent of the thread count) and every reduction is done in
// a fixed order, so the output is bit-identical for any number of threads.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>

#include "detmath.h"
#include "backend.h"
#include "fast/dark_quads.h"
#include "fast/fast_internal.h"
#include "fast/pipeline.h"
#include "fast/thread_pool.h"

namespace orion::detail {

namespace {

using namespace fast;
using Clock = std::chrono::steady_clock;

inline uint32_t us_since(Clock::time_point t0) {
  return static_cast<uint32_t>(std::chrono::duration_cast<std::chrono::microseconds>(Clock::now() - t0).count());
}

constexpr int kStripRows = 32;                 // multiple of 4 (threshold tile)
constexpr size_t kMaxPointsPerFrame = 2000000;  // adversarial-input bound (typical: 0.05-0.4 M)
constexpr size_t kMaxQuadsPerFrame = 4096;      // adversarial-input bound (typical: < 300)

struct Cluster {
  uint64_t key;
  uint32_t count;
  uint32_t offset;  // ~0u if filtered out
};

struct QuadSlot {
  Quad q;
  bool ok;
};

struct DetSlot {
  Detection d;
  bool ok;
};

class FastBackend final : public Backend {
 public:
  void configure(const DetectorConfig& cfg) override {
    const int threads = std::max(1, cfg.threads);
    if (threads != pool_.size() || cfg.cpu_affinity != cfg_.cpu_affinity || !configured_)
      pool_.configure(threads, cfg.cpu_affinity);
    cfg_ = cfg;
    qp_.fast_quads = dp_.fast_quads = cfg.fast_quads;
    configured_ = true;
    fam_ = &family_info(cfg.family);
    table_.build(*fam_, std::clamp(cfg.max_hamming, 0, 2));
    kernels_ = &best_kernels();
    const int nworkers = pool_.size();
    if (static_cast<int>(workers_.size()) < nworkers) workers_.resize(static_cast<size_t>(nworkers));

    qp_.min_cluster_pixels = cfg.min_cluster_pixels;
    qp_.max_nmaxima = std::clamp(cfg.max_nmaxima, 4, 64);
    const float crit = static_cast<float>(cfg.critical_angle_deg * M_PI / 180.0);
    qp_.cos_critical_rad = detmath::cos(crit);
    qp_.max_line_fit_mse = cfg.max_line_fit_mse;
    qp_.max_aspect = cfg.max_cluster_aspect > 0 ? cfg.max_cluster_aspect : 0.0f;
    qp_.normal_border = !fam_->reversed_border;
    qp_.reversed_border = fam_->reversed_border;
    decimate_ = cfg.quad_decimate > 1.0f ? cfg.quad_decimate : 1.0f;
    int tag_width = fam_->width_at_border;
    if (decimate_ > 1) tag_width = static_cast<int>(tag_width / decimate_);  // upstream int /= float
    qp_.tag_width = std::max(tag_width, 3);
    dp_.quad_decimate = decimate_;
    dp_.refine_edges = cfg.refine_edges;
    dp_.subpixel_refine = cfg.subpixel_refine;
    dp_.decode_sharpening = cfg.decode_sharpening;
    dp_.third_bit = cfg.max_hamming >= 3;
    pattern_fit_ = cfg.pattern_fit && cfg.family == TagFamily::Tag36h11 && decimate_ == 1.0f && cfg.quad_sigma == 0.0f;
    min_wb_diff_ = cfg.min_white_black_diff;
    if (cfg.contrast_floor_from_margin && cfg.min_decision_margin > 0) {
      const double amp = 1.0 + 2.0 * std::max(0.0f, cfg.decode_sharpening);
      const int floor_ = static_cast<int>(0.6 * cfg.min_decision_margin / amp);
      min_wb_diff_ = std::max(min_wb_diff_, floor_);
    }
  }

  void detect(const ImageU8& img, const Roi* rois, size_t num_rois, std::vector<Detection>& out,
              DetectorTimings& t) override {
    if (num_rois == 0) {
      set_contrast(img);
      run(img, 0, 0, img.width, img.height, out, t, nullptr);
      return;
    }
    if (exact_supported()) {
      // Windows run in full-frame coordinates: tags far enough inside a window come out
      // bit-identical to the full-frame result; the rest are reported too (public ROI API).
      unprov_.clear();
      detect_exact(img, rois, num_rois, out, unprov_, t);
      for (const Detection& d : unprov_) out.push_back(d);
      dedup_detections(out);
      return;
    }
    const int align = 4 * std::max(1, static_cast<int>(std::ceil(decimate_)));
    DetectorTimings acc{};
    for (size_t i = 0; i < num_rois; ++i) {
      int x0 = std::clamp(rois[i].x0, 0, img.width), x1 = std::clamp(rois[i].x1, 0, img.width);
      int y0 = std::clamp(rois[i].y0, 0, img.height), y1 = std::clamp(rois[i].y1, 0, img.height);
      x0 -= x0 % align;
      y0 -= y0 % align;
      if (x1 - x0 < 10 || y1 - y0 < 10) continue;
      DetectorTimings ti{};
      run(img, x0, y0, x1 - x0, y1 - y0, out, ti, nullptr);
      acc.preprocess_us += ti.preprocess_us;
      acc.threshold_us += ti.threshold_us;
      acc.segment_us += ti.segment_us;
      acc.quads_us += ti.quads_us;
      acc.refine_us += ti.refine_us;
      acc.decode_us += ti.decode_us;
      acc.num_clusters += ti.num_clusters;
      acc.num_quads += ti.num_quads;
      acc.num_points += ti.num_points;
      acc.capped |= ti.capped;
    }
    t = acc;
    dedup_detections(out);
  }

  float margin_scale() const override { return pattern_fit_ ? 1.0f / 3 : 1.0f; }

  bool exact_supported() const override { return decimate_ == 1.0f && cfg_.quad_sigma == 0.0f; }

  void detect_exact(const ImageU8& img, const Roi* rois, size_t num_rois, std::vector<Detection>& out,
                    std::vector<Detection>& unprovable, DetectorTimings& t) override {
    set_contrast(img);
    DetectorTimings acc{};
    for (size_t i = 0; i < num_rois; ++i) {
      // Outwards to the 4-px tile grid so every full tile of the window is a full-frame tile.
      int x0 = std::clamp(rois[i].x0, 0, img.width), x1 = std::clamp(rois[i].x1, 0, img.width);
      int y0 = std::clamp(rois[i].y0, 0, img.height), y1 = std::clamp(rois[i].y1, 0, img.height);
      x0 -= x0 % 4;
      y0 -= y0 % 4;
      x1 = std::min(img.width, (x1 + 3) / 4 * 4);
      y1 = std::min(img.height, (y1 + 3) / 4 * 4);
      if (x1 - x0 < 10 || y1 - y0 < 10) continue;
      DetectorTimings ti{};
      run(img, x0, y0, x1 - x0, y1 - y0, out, ti, &unprovable);
      acc.preprocess_us += ti.preprocess_us;
      acc.threshold_us += ti.threshold_us;
      acc.segment_us += ti.segment_us;
      acc.quads_us += ti.quads_us;
      acc.refine_us += ti.refine_us;
      acc.decode_us += ti.decode_us;
      acc.num_clusters += ti.num_clusters;
      acc.num_quads += ti.num_quads;
      acc.num_points += ti.num_points;
      acc.capped |= ti.capped;
    }
    t = acc;
  }

 private:
  // Pattern fit: from the full frame, so that windows and full frames agree.
  void set_contrast(const ImageU8& img) {
    if (pattern_fit_) contrast_ = DarkQuads::contrast_floor({img.data, img.width, img.height, img.stride}, min_wb_diff_);
  }

  // Exact window mode: is the cluster with this key provably identical to its full-frame
  // counterpart? Window border bands (seg_.band_*) are "unknown" pixels, so a component that
  // stays >= 5 px from a band side ("closed") is the same set of pixels as in the full frame.
  // For a cluster (A, B): A must be closed and deep (>= kDeep px from band sides), so every
  // opposite-class component adjacent to A that reaches a band is large (> 25 px, upstream's
  // minimum) and therefore appears as a cluster key (A, X). If B is closed, (A, B) is exact. If B
  // is open it may be larger in the full frame, but its pixels next to A are the same as long as
  // no other open component X touches A (in the full frame X could be part of B). See DESIGN §10.
  bool provable_cluster(uint64_t key, int w, int h) const {
    constexpr int kClosed = 5, kDeep = 32;
    const SegState& g = seg_;
    auto inside = [&](uint32_t r, int m) {
      return (!g.band_l || g.bx0[r] >= m) && (!g.band_r || g.bx1[r] <= w - 1 - m) && (!g.band_t || g.by0[r] >= m) &&
             (!g.band_b || g.by1[r] <= h - 1 - m);
    };
    const uint32_t a = static_cast<uint32_t>(key), b = static_cast<uint32_t>(key >> 32);
    const bool ca = inside(a, kClosed), cb = inside(b, kClosed);
    if (ca && cb) return true;
    auto ok = [&](uint32_t A, uint32_t B, bool cB) {
      if (!inside(A, kDeep)) return false;
      if (cB) return true;
      for (size_t i = 0; i < clusters_.size(); ++i) {
        const uint64_t k = clusters_[i].key;
        const uint32_t p = static_cast<uint32_t>(k), q = static_cast<uint32_t>(k >> 32);
        const uint32_t other = p == A ? q : (q == A ? p : ~0u);
        if (other != ~0u && other != B && !inside(other, kClosed)) return false;
      }
      return true;
    };
    return ok(a, b, cb) || ok(b, a, ca);
  }

  struct Worker {
    ThreshScratch ts;
    PairMap map;
    QuadScratch qs;
  };

  // ---- preprocessing (upstream image_u8_decimate / gaussian blur semantics) ------------------
  Img preprocess(const Img& src) {
    Img cur = src;
    if (decimate_ > 1) {
      if (decimate_ == 1.5f) {
        const int sw = src.w / 3 * 2, sh = src.h / 3 * 2;
        dec_.reserve_discard(static_cast<size_t>(sw) * sh + 64);
        uint8_t* d = dec_.data();
        for (int y = 0, sy = 0; sy < sh; y += 3, sy += 2) {
          for (int x = 0, sx = 0; sx < sw; x += 3, sx += 2) {
            const int a = src.at(x, y), b = src.at(x + 1, y), c = src.at(x + 2, y);
            const int dd = src.at(x, y + 1), e = src.at(x + 1, y + 1), f = src.at(x + 2, y + 1);
            const int g = src.at(x, y + 2), hh = src.at(x + 1, y + 2), i = src.at(x + 2, y + 2);
            d[sy * sw + sx] = static_cast<uint8_t>((4 * a + 2 * b + 2 * dd + e) / 9);
            d[sy * sw + sx + 1] = static_cast<uint8_t>((4 * c + 2 * b + 2 * f + e) / 9);
            d[(sy + 1) * sw + sx] = static_cast<uint8_t>((4 * g + 2 * dd + 2 * hh + e) / 9);
            d[(sy + 1) * sw + sx + 1] = static_cast<uint8_t>((4 * i + 2 * f + 2 * hh + e) / 9);
          }
        }
        cur = Img{d, sw, sh, sw};
      } else {
        const int f = static_cast<int>(decimate_);
        const int sw = 1 + (src.w - 1) / f, sh = 1 + (src.h - 1) / f;
        dec_.reserve_discard(static_cast<size_t>(sw) * sh + 64);
        uint8_t* d = dec_.data();
        for (int sy = 0; sy < sh; ++sy) {
          const uint8_t* row = src.buf + static_cast<ptrdiff_t>(sy) * f * src.stride;
          for (int sx = 0; sx < sw; ++sx) d[sy * sw + sx] = row[sx * f];
        }
        cur = Img{d, sw, sh, sw};
      }
    }
    if (cfg_.quad_sigma != 0) {
      const float sigma = std::fabs(cfg_.quad_sigma);
      int ksz = static_cast<int>(4 * sigma);
      if ((ksz & 1) == 0) ksz++;
      if (ksz > 1) {
        const size_t n = static_cast<size_t>(cur.w) * cur.h;
        blur_.reserve_discard(n + 64);
        uint8_t* b = blur_.data();
        for (int y = 0; y < cur.h; ++y) std::memcpy(b + static_cast<size_t>(y) * cur.w, cur.buf + static_cast<ptrdiff_t>(y) * cur.stride, cur.w);
        gaussian_blur(b, cur.w, cur.h, sigma, ksz);
        if (cfg_.quad_sigma < 0) {
          for (int y = 0; y < cur.h; ++y)
            for (int x = 0; x < cur.w; ++x) {
              const int v = 2 * cur.at(x, y) - b[static_cast<size_t>(y) * cur.w + x];
              b[static_cast<size_t>(y) * cur.w + x] = static_cast<uint8_t>(std::clamp(v, 0, 255));
            }
        }
        cur = Img{b, cur.w, cur.h, cur.w};
      }
    }
    return cur;
  }

  void gaussian_blur(uint8_t* im, int w, int h, double sigma, int ksz) {
    double dk[64];
    uint8_t k[64];
    ksz = std::min(ksz, 63);
    double acc = 0;
    for (int i = 0; i < ksz; i++) {
      const int x = -ksz / 2 + i;
      dk[i] = detmath::exp(-.5 * (x / sigma) * (x / sigma));
      acc += dk[i];
    }
    for (int i = 0; i < ksz; i++) k[i] = static_cast<uint8_t>(dk[i] / acc * 255);
    line_.reserve_discard(static_cast<size_t>(std::max(w, h)) * 2);
    uint8_t* x = line_.data();
    uint8_t* y = x + std::max(w, h);
    auto convolve = [&](int sz) {
      for (int i = 0; i < ksz / 2 && i < sz; i++) y[i] = x[i];
      for (int i = 0; i < sz - ksz; i++) {
        uint32_t a = 0;
        for (int j = 0; j < ksz; j++) a += k[j] * x[i + j];
        y[ksz / 2 + i] = static_cast<uint8_t>(a >> 8);
      }
      for (int i = std::max(0, sz - ksz + ksz / 2); i < sz; i++) y[i] = x[i];
    };
    for (int r = 0; r < h; ++r) {
      std::memcpy(x, im + static_cast<size_t>(r) * w, w);
      convolve(w);
      std::memcpy(im + static_cast<size_t>(r) * w, y, w);
    }
    for (int c = 0; c < w; ++c) {
      for (int r = 0; r < h; ++r) x[r] = im[static_cast<size_t>(r) * w + c];
      convolve(h);
      for (int r = 0; r < h; ++r) im[static_cast<size_t>(r) * w + c] = y[r];
    }
  }

  // ---- main pipeline -------------------------------------------------------------------------
  // `unprov` != nullptr: exact window mode (see detect_exact); requires exact_supported().
  void run(const ImageU8& img, int ox, int oy, int width, int height, std::vector<Detection>& out,
           DetectorTimings& t, std::vector<Detection>* unprov) {
    t = DetectorTimings{};
    if (width < 10 || height < 10 || !img.data) return;
    if (pattern_fit_) {
      const Img G{img.data, img.width, img.height, img.stride};
      DarkQuads::Stats st;
      dark_.run(G, {ox, oy, ox + width, oy + height}, *fam_, table_, dp_, contrast_,
                *kernels_, pool_, out, unprov, st);
      t.segment_us = st.segment_us;
      t.decode_us = st.decode_us;
      t.num_clusters = st.num_regions;
      t.num_quads = st.num_quads;
      return;
    }
    const bool exact = unprov != nullptr;
    const Img full{img.data + static_cast<ptrdiff_t>(oy) * img.stride + ox, width, height, img.stride};
    const Img G{img.data, img.width, img.height, img.stride};  // full frame (exact mode coordinates)
    seg_.band_l = exact && ox > 0 ? 4 : 0;
    seg_.band_t = exact && oy > 0 ? 4 : 0;
    seg_.band_r = exact && ox + width < img.width ? 4 : 0;
    seg_.band_b = exact && oy + height < img.height ? 4 : 0;
    auto t0 = Clock::now();
    const Img im = preprocess(full);
    t.preprocess_us = us_since(t0);
    if (im.w < 10 || im.h < 10) return;
    const int w = im.w, h = im.h;
    seg_.ensure(w, h);
    for (auto& wk : workers_) wk.ts.ensure(w);
    const int nstrips = (h + kStripRows - 1) / kStripRows;
    if (static_cast<int>(strips_.size()) < nstrips) strips_.resize(static_cast<size_t>(nstrips));

    // 1. threshold + runs + strip-local CC
    t0 = Clock::now();
    pool_.run(nstrips, [&](int s, int wi) {
      const int y0 = s * kStripRows, y1 = std::min(h, y0 + kStripRows);
      threshold_and_label_strip(im, *kernels_, min_wb_diff_, y0, y1, seg_, workers_[wi].ts, cfg_.fast_quads);
    });
    t.threshold_us = us_since(t0);

    // 2-6. segmentation and clustering
    t0 = Clock::now();
    for (int s = 1; s < nstrips; ++s) union_rows(seg_, s * kStripRows);
    pool_.run(nstrips, [&](int s, int) {
      resolve_strip(seg_, s * kStripRows, std::min(h, (s + 1) * kStripRows));
    });
    if (exact) {
      seg_.ensure_bbox();
      component_bboxes(seg_);
    }
    const size_t per_strip_cap = std::max<size_t>(65536, 4 * kMaxPointsPerFrame * kStripRows / h);
    pool_.run(nstrips, [&](int s, int wi) {
      const int y0 = s * kStripRows, y1 = std::min(h, y0 + kStripRows);
      strips_[s].overflow = !boundary_points_strip(seg_, y0, y1, workers_[wi].map, strips_[s].sp, per_strip_cap, cfg_.fast_quads);
    });
    // Which worker gets which strip / cluster depends on scheduling, so per-worker scratch is
    // kept at the high-water mark of all workers: growth (allocation) happens only when the
    // content itself needs more, never because a different worker happened to get the work.
    {
      size_t cap = 0;
      for (auto& wk : workers_) cap = std::max(cap, wk.map.cap);
      for (auto& wk : workers_) wk.map.ensure_capacity(cap);
    }
    // 5. merge strip-local clusters (fixed strip order => deterministic cluster ids/order)
    gmap_.reset();
    clusters_.clear();
    size_t total_points = 0;
    for (int s = 0; s < nstrips; ++s) {
      StripPoints& sp = strips_[s].sp;
      if (strips_[s].overflow) t.capped |= 1;
      sp.to_global.clear();
      for (size_t c = 0; c < sp.keys.size(); ++c) {
        bool ins;
        const uint32_t g = gmap_.find_or_insert(sp.keys[c], static_cast<uint32_t>(clusters_.size()), ins);
        if (ins) clusters_.push(Cluster{sp.keys[c], 0, 0});
        clusters_[g].count += sp.counts[c];
        sp.to_global.push(g);
      }
      total_points += sp.point_count;
    }
    t.num_points = static_cast<uint32_t>(total_points);
    const int min_pts = std::max(24, cfg_.min_cluster_pixels);
    const uint32_t max_pts = static_cast<uint32_t>(2 * (2 * w + 2 * h));
    uint32_t off = 0;
    valid_.clear();
    size_t budget = kMaxPointsPerFrame;
    for (size_t g = 0; g < clusters_.size(); ++g) {
      Cluster& c = clusters_[g];
      if (static_cast<int>(c.count) < min_pts || c.count > max_pts) {
        c.offset = ~0u;
        continue;
      }
      if (c.count > budget) {
        c.offset = ~0u;
        t.capped |= 1;
        continue;
      }
      budget -= c.count;
      c.offset = off;
      off += c.count;
      valid_.push(static_cast<uint32_t>(g));
    }
    t.num_clusters = static_cast<uint32_t>(valid_.size());
    points_.reserve_discard(off + 1);
    // cursors: per strip, per local cluster, the write position (strip order preserves raster order)
    for (int s = 0; s < nstrips; ++s) {
      StripPoints& sp = strips_[s].sp;
      sp.cursor.clear();
      for (size_t c = 0; c < sp.keys.size(); ++c) {
        Cluster& g = clusters_[sp.to_global[c]];
        if (g.offset == ~0u) {
          sp.cursor.push(~0u);
        } else {
          sp.cursor.push(g.offset);
          g.offset += sp.counts[c];
        }
      }
    }
    for (size_t i = 0; i < valid_.size(); ++i) {  // restore offsets
      Cluster& c = clusters_[valid_[i]];
      c.offset -= c.count;
    }
    pool_.run(nstrips, [&](int s, int) {
      StripPoints& sp = strips_[s].sp;
      uint32_t* cur = sp.cursor.data();
      const EPt* p = sp.pts.data();
      Pt* dst = points_.data();
      // Exact mode: full-frame coordinates (half-pixel units), so every later float operation
      // sees the same numbers as in a full-frame run.
      const uint16_t dx = static_cast<uint16_t>(exact ? 2 * ox : 0), dy = static_cast<uint16_t>(exact ? 2 * oy : 0);
      for (size_t i = 0, n = sp.pts.size(); i < n; ++i) {
        const uint32_t c = p[i].cluster;
        if (cur[c] != ~0u) {
          Pt q = p[i].p;
          q.x = static_cast<uint16_t>(q.x + dx);
          q.y = static_cast<uint16_t>(q.y + dy);
          if (p[i].length == 1) {
            dst[cur[c]++] = q;
            continue;
          }
          Pt* span = dst + cur[c];
          cur[c] += p[i].length;
          for (int j = 0; j < p[i].length; ++j) {
            span[j] = q;
            q.x = static_cast<uint16_t>(q.x + 2);
          }
        }
      }
    });
    t.segment_us = us_since(t0);

    // 7. quad fitting
    t0 = Clock::now();
    const int nvalid = static_cast<int>(valid_.size());
    quads_.reserve_discard(static_cast<size_t>(nvalid) + 1);
    {
      uint32_t max_count = 0;
      for (int i = 0; i < nvalid; ++i) max_count = std::max(max_count, clusters_[valid_[i]].count);
      for (auto& wk : workers_) wk.qs.ensure(max_count);  // same scheduling argument as above
    }
    constexpr int kFitChunk = 16;
    pool_.run((nvalid + kFitChunk - 1) / kFitChunk, [&](int task, int wi) {
      const int i0 = task * kFitChunk, i1 = std::min(nvalid, i0 + kFitChunk);
      for (int i = i0; i < i1; ++i) {
        const Cluster& c = clusters_[valid_[i]];
        QuadSlot& qs = quads_[i];
        qs.ok = fit_quad(exact ? G : im, points_.data() + c.offset, static_cast<int>(c.count), qp_, workers_[wi].qs, qs.q);
      }
    });
    qidx_.clear();
    for (int i = 0; i < nvalid; ++i) {
      if (!quads_[i].ok) continue;
      if (qidx_.size() >= kMaxQuadsPerFrame) {
        t.capped |= 2;
        break;
      }
      qidx_.push(static_cast<uint32_t>(i));
    }
    t.num_quads = static_cast<uint32_t>(qidx_.size());
    t.quads_us = us_since(t0);

    // 8. refine + decode
    t0 = Clock::now();
    const int nq = static_cast<int>(qidx_.size());
    dets_.reserve_discard(static_cast<size_t>(nq) + 1);
    constexpr int kDecChunk = 4;
    pool_.run((nq + kDecChunk - 1) / kDecChunk, [&](int task, int) {
      const int i0 = task * kDecChunk, i1 = std::min(nq, i0 + kDecChunk);
      for (int i = i0; i < i1; ++i) {
        Quad q = quads_[qidx_[i]].q;
        if (decimate_ > 1) {
          for (int j = 0; j < 4; ++j) {
            q.p[j][0] = static_cast<float>(q.p[j][0] * decimate_);  // upstream: float *= float
            q.p[j][1] = static_cast<float>(q.p[j][1] * decimate_);
          }
        }
        DetSlot& ds = dets_[i];
        ds.ok = refine_and_decode(exact ? G : full, *fam_, table_, dp_, q, ds.d);
        if (!ds.ok) continue;
        // Upstream (+0.5) -> OpenCV convention, then into full-image coordinates.
        if (exact) to_opencv(ds.d, 0, 0);
        else to_opencv(ds.d, ox, oy);
      }
    });
    t.decode_us = us_since(t0);

    // 9. collect (cluster order) + de-duplicate
    const size_t first = out.size();
    if (exact) {
      // Provable detections go to `out`; a provable one that overlaps another detection of the
      // same id in this window is demoted (the full frame's dedup could pick the other one).
      tmp_.clear();
      prov_.clear();
      for (int i = 0; i < nq; ++i) {
        if (!dets_[i].ok) continue;
        tmp_.push_back(dets_[i].d);
        prov_.push(!t.capped && provable_cluster(clusters_[valid_[qidx_[i]]].key, w, h) ? 1 : 0);
      }
      for (size_t i = 0; i < tmp_.size(); ++i)
        for (size_t j = 0; j < tmp_.size() && prov_[i]; ++j)
          if (j != i && tmp_[j].id == tmp_[i].id && quads_overlap(tmp_[i].corners, tmp_[j].corners)) prov_[i] = 0;
      for (size_t i = 0; i < tmp_.size(); ++i) {
        if (!prov_[i]) fill_fallback_corner_cov(tmp_[i], dp_.refine_edges, false);  // never sub-pixel refined
        (prov_[i] ? out : *unprov).push_back(tmp_[i]);
      }
    } else {
      for (int i = 0; i < nq; ++i)
        if (dets_[i].ok) out.push_back(dets_[i].d);
    }
    if (out.size() - first > 1) {
      // Dedup only among this run's detections (ROI runs are reconciled by the caller).
      tmp_.assign(out.begin() + static_cast<long>(first), out.end());
      dedup_detections(tmp_);
      out.resize(first);
      out.insert(out.end(), tmp_.begin(), tmp_.end());
    }

    // 10. sub-pixel refinement of the surviving detections (independent per tag)
    if (dp_.subpixel_refine && out.size() > first) {
      t0 = Clock::now();
      const Img fim{img.data, img.width, img.height, img.stride};
      Detection* d0 = out.data() + first;
      pool_.run(static_cast<int>(out.size() - first),
                [&](int task, int) { subpixel_refine_detection(fim, *fam_, d0[task]); });
      t.refine_us = us_since(t0);
    }
    // Corners without a fitted covariance (sub-pixel off / failed / per-corner fallback).
    for (size_t i = first; i < out.size(); ++i)
      fill_fallback_corner_cov(out[i], dp_.refine_edges, dp_.subpixel_refine);
  }

  static void to_opencv(Detection& d, int ox, int oy) {
    const double dx = ox - 0.5, dy = oy - 0.5;
    for (auto& c : d.corners) {
      c[0] += dx;
      c[1] += dy;
    }
    d.center[0] += dx;
    d.center[1] += dy;
    double* H = d.homography;
    for (int c = 0; c < 3; ++c) {
      H[0 * 3 + c] += dx * H[2 * 3 + c];
      H[1 * 3 + c] += dy * H[2 * 3 + c];
    }
  }

  struct Strip {
    StripPoints sp;
    bool overflow = false;
  };

  DetectorConfig cfg_;
  bool configured_ = false;
  const FamilyInfo* fam_ = nullptr;
  const Kernels* kernels_ = nullptr;
  DecodeTable table_;
  QuadParams qp_;
  DecodeParams dp_;
  float decimate_ = 1.0f;
  int min_wb_diff_ = 5;
  ThreadPool pool_;
  std::vector<Worker> workers_;
  std::vector<Strip> strips_;
  SegState seg_;
  PairMap gmap_;
  Vec<Cluster> clusters_;
  Vec<uint32_t> valid_, qidx_;
  Buf<Pt> points_;
  Buf<QuadSlot> quads_;
  Buf<DetSlot> dets_;
  Buf<uint8_t> dec_, blur_, line_;
  std::vector<Detection> tmp_, unprov_;
  bool pattern_fit_ = false;
  int contrast_ = 0;
  DarkQuads dark_;
  Vec<uint8_t> prov_;
};

}  // namespace

std::unique_ptr<Backend> make_fast_backend() { return std::make_unique<FastBackend>(); }

}  // namespace orion::detail
