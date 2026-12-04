// Reference backend: unmodified upstream AprilTag 3 (v3.4.5). Accuracy oracle and fallback.
//
// Pixel convention: upstream v3.4.5 reports corners in a convention where the CENTRE of the
// top-left pixel is (0.5, 0.5) when refine_edges is on (refine_edges and decode bilinear sampling
// both subtract 0.5 before indexing). Measured against supersampled ground truth by
// tests/test_convention.cpp. We convert to the OpenCV convention (centre of top-left pixel is
// (0,0)) promised by detector.h by subtracting kUpstreamOffset from every output coordinate and
// pre-multiplying the homography with the matching translation.
#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstring>
#include <memory>
#include <string>
#include <vector>

#include "backend.h"
#include "detmath.h"

extern "C" {
#include "apriltag.h"
#include "common/image_u8.h"
#include "common/matd.h"
#include "common/timeprofile.h"
#include "common/zarray.h"
#include "tag16h5.h"
#include "tag25h9.h"
#include "tag36h11.h"
}

namespace orion::detail {

// See header comment; verified by test_convention (undecimated + refine_edges, and decimated).
double upstream_offset(const DetectorConfig& cfg);

namespace {

using Clock = std::chrono::steady_clock;

class ReferenceBackend final : public Backend {
 public:
  ~ReferenceBackend() override { destroy(); }

  void configure(const DetectorConfig& cfg) override {
    const bool rebuild = !td_ || cfg.family != cfg_.family || cfg.max_hamming != cfg_.max_hamming;
    cfg_ = cfg;
    if (rebuild) {
      destroy();
      td_ = apriltag_detector_create();
      switch (cfg.family) {
        case TagFamily::Tag16h5:
          fam_ = tag16h5_create();
          fam_destroy_ = tag16h5_destroy;
          break;
        case TagFamily::Tag25h9:
          fam_ = tag25h9_create();
          fam_destroy_ = tag25h9_destroy;
          break;
        default:
          fam_ = tag36h11_create();
          fam_destroy_ = tag36h11_destroy;
          break;
      }
      apriltag_detector_add_family_bits(td_, fam_, std::clamp(cfg.max_hamming, 0, 3));
    }
    td_->nthreads = std::max(1, cfg.threads);
    td_->quad_decimate = std::max(1.0f, cfg.quad_decimate);
    td_->quad_sigma = cfg.quad_sigma;
    td_->refine_edges = cfg.refine_edges;
    td_->decode_sharpening = cfg.decode_sharpening;
    td_->debug = false;
    td_->qtp.min_cluster_pixels = cfg.min_cluster_pixels;
    td_->qtp.max_nmaxima = cfg.max_nmaxima;
    td_->qtp.critical_rad = static_cast<float>(cfg.critical_angle_deg * M_PI / 180.0);
    td_->qtp.cos_critical_rad = detmath::cos(td_->qtp.critical_rad);
    td_->qtp.max_line_fit_mse = cfg.max_line_fit_mse;
    td_->qtp.min_white_black_diff = cfg.min_white_black_diff;
    td_->qtp.deglitch = false;
    offset_ = upstream_offset(cfg);
  }

  void detect(const ImageU8& img, const Roi* rois, size_t num_rois, std::vector<Detection>& out,
              DetectorTimings& t) override {
    if (num_rois == 0) {
      run(img, 0, 0, img.width, img.height, out, t, true);
      return;
    }
    // Each ROI is cropped (origin aligned down to the threshold tile grid so tile statistics
    // match the full-frame run), detected, and shifted back. Duplicates are reconciled after.
    const int align = 4 * std::max(1, static_cast<int>(std::ceil(cfg_.quad_decimate)));
    bool first = true;
    for (size_t i = 0; i < num_rois; ++i) {
      int x0 = std::clamp(rois[i].x0, 0, img.width), x1 = std::clamp(rois[i].x1, 0, img.width);
      int y0 = std::clamp(rois[i].y0, 0, img.height), y1 = std::clamp(rois[i].y1, 0, img.height);
      x0 -= x0 % align;
      y0 -= y0 % align;
      if (x1 - x0 < 10 || y1 - y0 < 10) continue;
      run(img, x0, y0, x1 - x0, y1 - y0, out, t, first);
      first = false;
    }
    dedup_detections(out);
  }

 private:
  void run(const ImageU8& img, int x0, int y0, int w, int h, std::vector<Detection>& out,
           DetectorTimings& t, bool reset_timing) {
    if (w < 10 || h < 10 || !img.data) return;
    const uint8_t* src = img.data + static_cast<size_t>(y0) * img.stride + x0;
    uint8_t* buf = const_cast<uint8_t*>(src);
    int stride = img.stride;
    // Upstream blurs the input in place when quad_sigma != 0 and quad_decimate == 1; never
    // write to the caller's image.
    if (cfg_.quad_sigma != 0.0f && td_->quad_decimate <= 1.0f) {
      copy_.resize(static_cast<size_t>(w) * h + 64);
      for (int y = 0; y < h; ++y) std::memcpy(&copy_[static_cast<size_t>(y) * w], src + static_cast<size_t>(y) * img.stride, w);
      buf = copy_.data();
      stride = w;
    }
    image_u8_t im{w, h, stride, buf};
    zarray_t* dets = apriltag_detector_detect(td_, &im);
    collect_timings(t, reset_timing);
    for (int i = 0; i < zarray_size(dets); ++i) {
      apriltag_detection_t* d;
      zarray_get(dets, i, &d);
      Detection o;
      o.id = d->id;
      o.hamming = d->hamming;
      o.decision_margin = d->decision_margin;
      const double ox = x0 - offset_, oy = y0 - offset_;
      for (int k = 0; k < 4; ++k) {
        o.corners[k][0] = d->p[k][0] + ox;
        o.corners[k][1] = d->p[k][1] + oy;
      }
      o.center[0] = d->c[0] + ox;
      o.center[1] = d->c[1] + oy;
      // H' = T(ox, oy) * H
      const double* H = d->H->data;
      for (int c = 0; c < 3; ++c) {
        o.homography[0 * 3 + c] = H[0 * 3 + c] + ox * H[2 * 3 + c];
        o.homography[1 * 3 + c] = H[1 * 3 + c] + oy * H[2 * 3 + c];
        o.homography[2 * 3 + c] = H[2 * 3 + c];
      }
      fill_fallback_corner_cov(o, cfg_.refine_edges, false);
      out.push_back(o);
    }
    apriltag_detections_destroy(dets);
  }

  void collect_timings(DetectorTimings& t, bool reset) {
    if (reset) t = DetectorTimings{};
    timeprofile_t* tp = td_->tp;
    int64_t last = tp->utime;
    for (int i = 0; i < zarray_size(tp->stamps); ++i) {
      struct timeprofile_entry e;
      zarray_get(tp->stamps, i, &e);
      const uint32_t dt = static_cast<uint32_t>(std::max<int64_t>(0, e.utime - last));
      last = e.utime;
      const std::string n = e.name;
      if (n == "decimate" || n == "blur/sharp") t.preprocess_us += dt;
      else if (n == "threshold") t.threshold_us += dt;
      else if (n == "unionfind" || n == "make clusters") t.segment_us += dt;
      else if (n == "fit quads to clusters" || n == "quads") t.quads_us += dt;
      else if (n == "decode+refinement" || n == "reconcile" || n == "cleanup") t.decode_us += dt;
    }
    t.num_quads += static_cast<uint32_t>(td_->nquads);
  }

  void destroy() {
    if (td_) {
      apriltag_detector_destroy(td_);
      td_ = nullptr;
    }
    if (fam_) {
      fam_destroy_(fam_);
      fam_ = nullptr;
    }
  }

  DetectorConfig cfg_;
  apriltag_detector_t* td_ = nullptr;
  apriltag_family_t* fam_ = nullptr;
  void (*fam_destroy_)(apriltag_family_t*) = nullptr;
  std::vector<uint8_t> copy_;
  double offset_ = 0.5;
};

}  // namespace

std::unique_ptr<Backend> make_reference_backend() { return std::make_unique<ReferenceBackend>(); }

}  // namespace orion::detail
