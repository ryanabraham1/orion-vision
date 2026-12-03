#include "hyperion/detector.h"

#include <chrono>
#include <cstdlib>
#include <cstring>

#include "backend.h"
#include "fast/kernels.h"

namespace hyperion {

namespace detail {

double upstream_offset(const DetectorConfig& cfg) {
  // Empirically determined against supersampled ground truth (tests/test_convention.cpp):
  // upstream v3.4.5 output = OpenCV-convention position + 0.5 px in both axes.
  (void)cfg;
  return 0.5;
}

}  // namespace detail

namespace {

DetectorBackend resolve_backend(DetectorBackend requested) {
  if (requested != DetectorBackend::Default) {
#ifndef HYPERION_DETECTOR_HAVE_FAST
    return DetectorBackend::Reference;
#else
    return requested;
#endif
  }
  if (const char* env = std::getenv("HYPERION_DETECTOR_BACKEND")) {
    if (std::strcmp(env, "reference") == 0) return DetectorBackend::Reference;
#ifdef HYPERION_DETECTOR_HAVE_FAST
    if (std::strcmp(env, "fast") == 0) return DetectorBackend::Fast;
#endif
  }
#if defined(HYPERION_DETECTOR_DEFAULT_REFERENCE) || !defined(HYPERION_DETECTOR_HAVE_FAST)
  return DetectorBackend::Reference;
#else
  return DetectorBackend::Fast;
#endif
}

}  // namespace

struct Detector::Impl {
  DetectorConfig cfg;
  DetectorBackend kind = DetectorBackend::Reference;
  std::unique_ptr<detail::Backend> backend;
  DetectorTimings timings;

  void apply(const DetectorConfig& c) {
    cfg = c;
    const DetectorBackend want = resolve_backend(c.backend);
    if (!backend || want != kind) {
      backend.reset();
      if (want == DetectorBackend::Fast) backend = detail::make_fast_backend();
      if (!backend) {
        backend = detail::make_reference_backend();
        kind = DetectorBackend::Reference;
      } else {
        kind = DetectorBackend::Fast;
      }
    }
    backend->configure(cfg);
  }
};

Detector::Detector(const DetectorConfig& config) : impl_(std::make_unique<Impl>()) {
  impl_->apply(config);
}

Detector::~Detector() = default;

void Detector::set_config(const DetectorConfig& config) { impl_->apply(config); }

const DetectorConfig& Detector::config() const { return impl_->cfg; }

int Detector::detect(const ImageU8& image, std::vector<Detection>& out) {
  return detect(image, nullptr, 0, out);
}

int Detector::detect(const ImageU8& image, const Roi* rois, size_t num_rois,
                     std::vector<Detection>& out) {
  out.clear();
  const auto t0 = std::chrono::steady_clock::now();
  impl_->timings = DetectorTimings{};
  if (image.data && image.width > 0 && image.height > 0 && image.stride >= image.width) {
    if (num_rois == 0 || rois != nullptr) {
      impl_->backend->detect(image, rois, num_rois, out, impl_->timings);
    }
  }
  detail::filter_and_sort(impl_->cfg, out);
  impl_->timings.total_us = static_cast<uint32_t>(
      std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::steady_clock::now() - t0)
          .count());
  return static_cast<int>(out.size());
}

const DetectorTimings& Detector::last_timings() const { return impl_->timings; }

const char* Detector::simd_backend() { return detail::simd_name(); }

DetectorBackend Detector::backend() const { return impl_->kind; }

const char* Detector::backend_name() const {
  return impl_->kind == DetectorBackend::Fast ? "fast" : "reference";
}

}  // namespace hyperion

#ifndef HYPERION_DETECTOR_HAVE_FAST
namespace hyperion::detail {
std::unique_ptr<Backend> make_fast_backend() { return nullptr; }
const char* simd_name() { return "scalar"; }
}  // namespace hyperion::detail
#endif
