// Preview bandwidth governor (docs/API.md Settings.network / Status.network).
//
// Keeps the bytes oriond sends to radio (non-loopback) HTTP clients under the budget in force by
// degrading MJPEG previews: frame rate first, then scale, then JPEG quality, down to a floor of
// about 160x120 @ 2 fps. The budget is shared fairly (water-filling: a stream that needs less than
// its share gives the rest to the others). Closed loop: each stream's bytes per frame are measured
// and the size model is corrected from them; steps up need clear headroom and a settle time, so it
// does not oscillate. Never touches the vision pipeline, NT or recording: it only decides how each
// preview stream encodes and paces its frames.
//
// The decision logic (plan()) is a pure function of its inputs so it can be unit tested.
#pragma once

#include <atomic>
#include <cstdint>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

namespace orion::net {

struct Level {
  double fps = 30;
  int scale = 2;
  int quality = 70;
  bool operator==(const Level&) const = default;
};

/// Degradation ladder from `req` (index 0) to the floor (last): fps, then scale, then quality,
/// then the last fps steps to 2. `w`, `h` = full-resolution frame size.
std::vector<Level> ladder(const Level& req, int w, int h);

/// Relative JPEG size vs quality (1.0 at quality 70); a coarse model, corrected by measurement.
double quality_factor(int quality);

struct PlanStream {
  Level requested;
  int width = 0, height = 0;   // full resolution
  bool radio = true;
  int current = 0;             // current ladder index
  double coeff = 0.25;         // measured bytes per (pixel * quality_factor)
  int64_t last_change_us = 0;
};

struct PlanResult {
  std::vector<int> level;   // chosen ladder index per stream
  bool limited = false;     // any radio stream below its requested level
  bool at_floor = false;    // a radio stream is at the floor (lowest level)
  bool over_at_floor = false;   // ... and still over its share: the budget cannot be met
};

/// Bytes/s a stream would send at ladder level `l`.
double predict_bps(const PlanStream& s, const Level& l);

/// Choose a level for every stream. `budget_bps` nullopt = unlimited (everything at requested).
/// `other_bps` = radio traffic that is not previews (SSE + API). Hysteresis: a stream only moves
/// up if the new level fits in 85 % of its share and it has not changed for `settle_us`.
PlanResult plan(const std::vector<PlanStream>& streams, std::optional<double> budget_bps, double other_bps,
                int64_t now_us, int64_t settle_us = 1'500'000);

class PreviewGovernor {
 public:
  struct Stream {
    uint64_t id = 0;
    std::string camera, client;
    bool radio = true;
    Level requested;
    int width = 0, height = 0;
    std::atomic<double> fps{30};
    std::atomic<int> scale{2}, quality{70};
    // measurement (guarded by mu)
    std::mutex mu;
    double coeff = 0.25;
    int64_t last_change_us = 0;
    int level = 0;
    std::vector<std::pair<int64_t, size_t>> recent;   // (time, bytes) of the last ~2 s
  };

  using BudgetFn = std::function<std::optional<double>()>;   // bit/s, nullopt = unlimited
  explicit PreviewGovernor(BudgetFn budget);
  ~PreviewGovernor();
  void start();
  void stop();

  /// Register a stream. nullptr = refused (a budget is in force and even the floor of every
  /// stream would not fit). `w`, `h`: full-resolution size of the camera.
  std::shared_ptr<Stream> open(const std::string& camera, const std::string& client, bool radio, const Level& req,
                               int w, int h, std::string* why = nullptr);
  void close(const std::shared_ptr<Stream>& s);
  /// A frame of `bytes` was written for this stream (scale / quality it was encoded with).
  void on_frame(Stream& s, size_t bytes, int scale, int quality, int64_t now_us);

  void tick(int64_t now_us);   // recompute (the thread calls it every 200 ms)

  struct StreamInfo {
    std::string camera, client;
    bool radio;
    Level requested, effective;
    double bps;
  };
  struct Info {
    bool limited = false, at_floor = false, over_at_floor = false;
    int refused_recently = 0;   // previews refused (503) in the last 10 s
    std::optional<double> budget_bps;
    std::vector<StreamInfo> streams;
  };
  Info info() const;

 private:
  BudgetFn budget_;
  mutable std::mutex mu_;
  std::vector<std::shared_ptr<Stream>> streams_;
  uint64_t next_id_ = 1;
  bool limited_ = false, at_floor_ = false, over_at_floor_ = false;
  std::vector<int64_t> refused_;   // times of recent refusals
  std::thread th_;
  std::atomic<bool> stop_{true};
};

}  // namespace orion::net
