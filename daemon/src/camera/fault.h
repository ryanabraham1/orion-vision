// Test-only fault injection (enabled with --enable-fault-injection; never on by default).
// Every camera source is wrapped in a FaultSource whose knobs are set through
// POST /api/v1/debug/fault. All knobs are atomics read on the capture thread.
#pragma once

#include <atomic>
#include <cstdint>
#include <memory>
#include <mutex>
#include <string>
#include <vector>

#include "camera/source.h"
#include "json.hpp"

namespace orion {

struct FaultState {
  std::atomic<bool> unplugged{false};
  std::atomic<int64_t> stall_until_us{0};
  std::atomic<int> fps_divisor{1};
  // 0 none, 1 corrupt bytes, 2 truncate, 3 zero-length, 4 wrong size (short raw / other-size JPEG)
  std::atomic<int> corrupt_mode{0};
  std::atomic<int> corrupt_every{1};
  std::atomic<int> corrupt_remaining{-1};   // -1 = forever
  // 0 none, 1 zero, 2 backwards, 3 jump forward by ts_jump_us
  std::atomic<int> ts_mode{0};
  std::atomic<int64_t> ts_jump_us{500000};
  std::atomic<bool> fail_open{false};
  std::atomic<bool> fail_controls{false};
  std::atomic<int64_t> extra_delay_us{0};   // emulate slow delivery (CPU/USB starvation)
  /// Adds the automatic-mode controls a UVC camera has (auto_exposure, exposure_dynamic_framerate,
  /// focus_automatic_continuous, focus_absolute). Like some real cameras it refuses an exposure
  /// time while automatic exposure is on.
  std::atomic<bool> uvc_controls{false};
  std::mutex mu;
  std::string device_name, usb_path, usb_id;   // identity override ("" = pass through)
  std::vector<std::string> control_writes;     // "id=value" of every write since the knob was set
};

class FaultRegistry {
 public:
  static FaultRegistry& instance();
  void enable(bool on) { enabled_ = on; }
  bool enabled() const { return enabled_; }
  std::shared_ptr<FaultState> get(const std::string& camera_id);
  /// Apply a JSON patch of knobs; throws ConfigError on bad input.
  void apply(const std::string& camera_id, const nlohmann::json& j);
  nlohmann::json describe(const std::string& camera_id);
  void clear_all();

 private:
  std::atomic<bool> enabled_{false};
  std::mutex mu_;
  std::map<std::string, std::shared_ptr<FaultState>> states_;
};

std::unique_ptr<FrameSource> wrap_fault_source(std::unique_ptr<FrameSource> inner, std::shared_ptr<FaultState> st);

}  // namespace orion
