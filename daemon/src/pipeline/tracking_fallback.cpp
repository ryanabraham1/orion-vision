// Stand-in for orion::TrackingDetector, compiled ONLY while the detector library does not yet
// provide the implementation of detector/include/orion/tracking.h (see daemon/CMakeLists.txt,
// ORION_TRACKING_FALLBACK). Every frame is a plain full-frame detect: mode Full, reason Disabled
// when tracking is switched off, otherwise Unsupported. Results are therefore exactly the
// detector's. The daemon reports this build state as status `tracking.available = false`.
#include <chrono>

#include "orion/tracking.h"

namespace orion {

struct TrackingDetector::Impl {
  Detector det;
  TrackingConfig tcfg;
  TrackingFrameInfo info;
  std::vector<int> prev_ids;
  std::vector<int> cur_ids;
  std::vector<Roi> rois;   // always empty: every frame is full
  explicit Impl(const DetectorConfig& c, const TrackingConfig& t) : det(c), tcfg(t) {}
};

TrackingDetector::TrackingDetector(const DetectorConfig& config, const TrackingConfig& tracking)
    : impl_(std::make_unique<Impl>(config, tracking)) {}
TrackingDetector::~TrackingDetector() = default;

void TrackingDetector::set_config(const DetectorConfig& config) {
  impl_->det.set_config(config);
  reset();
}
void TrackingDetector::set_tracking_config(const TrackingConfig& tracking) {
  impl_->tcfg = tracking;
  reset();
}
const DetectorConfig& TrackingDetector::config() const { return impl_->det.config(); }
const TrackingConfig& TrackingDetector::tracking_config() const { return impl_->tcfg; }

int TrackingDetector::detect(const ImageU8& image, int64_t, std::vector<Detection>& out) {
  const auto t0 = std::chrono::steady_clock::now();
  const int n = impl_->det.detect(image, out);
  auto& in = impl_->info;
  in = TrackingFrameInfo{};
  in.mode = TrackingMode::Full;
  in.reason = impl_->tcfg.enabled ? TrackingFallback::Unsupported : TrackingFallback::Disabled;
  in.pixel_fraction = 1.0f;
  impl_->cur_ids.clear();
  for (int i = 0; i < n; ++i) {
    const int id = out[size_t(i)].id;
    bool seen = false;
    for (int p : impl_->prev_ids) seen |= p == id;
    if (!seen) ++in.new_tags;
    impl_->cur_ids.push_back(id);
  }
  impl_->prev_ids.swap(impl_->cur_ids);
  in.num_tracks = 0;
  in.total_us = uint32_t(std::chrono::duration_cast<std::chrono::microseconds>(std::chrono::steady_clock::now() - t0).count());
  return n;
}

// Hints only steer tracking windows; the stand-in has none, so they are ignored (num_hints 0).
int TrackingDetector::detect(const ImageU8& image, int64_t timestamp_us, const TagHint*, size_t,
                             std::vector<Detection>& out) {
  return detect(image, timestamp_us, out);
}

void TrackingDetector::reset() { impl_->prev_ids.clear(); }

const std::vector<Roi>& TrackingDetector::last_rois() const { return impl_->rois; }
bool TrackingDetector::last_band(Roi&) const { return false; }

const DetectorTimings& TrackingDetector::last_timings() const { return impl_->det.last_timings(); }
const TrackingFrameInfo& TrackingDetector::last_frame_info() const { return impl_->info; }
DetectorBackend TrackingDetector::backend() const { return impl_->det.backend(); }
const char* TrackingDetector::backend_name() const { return impl_->det.backend_name(); }

const char* tracking_mode_name(TrackingMode m) {
  switch (m) {
    case TrackingMode::Full: return "full";
    case TrackingMode::Tracked: return "tracked";
    case TrackingMode::FallbackFull: return "fallback_full";
  }
  return "full";
}

const char* tracking_fallback_name(TrackingFallback r) {
  switch (r) {
    case TrackingFallback::None: return "none";
    case TrackingFallback::Disabled: return "disabled";
    case TrackingFallback::Unsupported: return "unsupported";
    case TrackingFallback::FirstFrame: return "first_frame";
    case TrackingFallback::SizeChanged: return "size_changed";
    case TrackingFallback::TimeGap: return "time_gap";
    case TrackingFallback::TimeBackwards: return "time_backwards";
    case TrackingFallback::NoTracks: return "no_tracks";
    case TrackingFallback::Interval: return "interval";
    case TrackingFallback::TooManyRois: return "too_many_rois";
    case TrackingFallback::RoiAreaTooLarge: return "roi_area";
    case TrackingFallback::TagLost: return "tag_lost";
    case TrackingFallback::NotProvable: return "not_provable";
  }
  return "none";
}

}  // namespace orion
