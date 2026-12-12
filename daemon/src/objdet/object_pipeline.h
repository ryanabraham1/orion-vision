// Object detection for one camera, beside its AprilTag pipeline.
//
//   capture thread --offer()--> latest-frame slot --> worker threads (one per NPU core)
//                                                       letterbox into the worker process's input
//                                                       orion-npu: inference
//                                                       decode + NMS
//                                                     --> publish (in capture order): track ids,
//                                                         3D solve, NT, dashboard
//
// The capture thread only copies a frame when a worker is waiting for one (wants()), so nothing
// queues and the tag pipeline pays nothing while the NPU is busy.
#pragma once

#include <atomic>
#include <functional>
#include <memory>
#include <mutex>
#include <optional>
#include <string>
#include <thread>
#include <vector>

#include "config/types.h"
#include "core/frame_pool.h"
#include "core/latest.h"
#include "core/stats.h"
#include "nt/nt4_client.h"
#include "objdet/locate.h"
#include "objdet/model_store.h"
#include "objdet/npu_client.h"
#include "objdet/tracker.h"
#include "objdet/yolo.h"
#include "pose/camera_model.h"
#include "pose/geometry.h"

namespace orion {

class OrionNt;
class ClockSync;

namespace objdet {

/// One object of a result (docs/API.md ObjectsResult.objects[]).
struct ObjectOut {
  int class_id = 0;
  std::string label;
  float confidence = 0;
  uint32_t track_id = 0;
  uint16_t age_frames = 0;
  float box[4] = {0, 0, 0, 0};
  uint8_t flags = 0;               // ObjFlags
  double yaw = 0, elevation = 0;   // radians
  Vec3 robot;
  double distance = 0, range_std = 0;
  bool has_field = false;
  Vec3 field;
};

struct ObjectsResultData {
  bool valid = false;
  std::string camera;
  uint32_t seq = 0;
  int64_t capture_us = 0, capture_server_us = 0;
  bool time_synced = false;
  int width = 0, height = 0;
  double inference_ms = 0, latency_ms = 0;
  bool calibrated = false;
  std::vector<ObjectOut> objects;
};

/// docs/API.md ObjectDetectionStatus.
struct ObjectStatusData {
  std::string state = "off";
  std::string error;
  std::string model;
  std::string layout;
  int in_w = 0, in_h = 0;
  std::optional<bool> quantized;
  int num_classes = 0;
  std::string input;
  int workers = 0;
  std::vector<int> cores;
  double fps = 0;
  int objects = 0;
  double pre_ms = 0, infer_ms = 0, post_ms = 0, lat_ms = 0, lat_p99 = 0;
  uint64_t results = 0, stale = 0, errors = 0, restarts = 0;
  std::vector<std::string> warnings;
};

/// A frame handed over by the capture thread: the decoded gray image, or the camera's own bytes
/// (MJPEG / YUV) for colour models.
struct ObjectFrame {
  FrameRef gray;
  FrameRef raw;
  PixelFormat raw_format = PixelFormat::Unknown;
  int raw_stride = 0;
  int width = 0, height = 0;
  int64_t t_cap = 0;
  uint32_t seq = 0;
};

/// What the camera pipeline knows that object detection needs.
struct ObjectContext {
  ObjectDetectionCfg cfg;
  std::string nickname;
  int width = 0, height = 0;
  std::string format;                 // camera mode fourcc
  Pose3 r2c;                          // robot -> camera from the configuration
  std::optional<CameraModel> model;   // calibration for the current mode
};

class ObjectPipeline {
 public:
  struct Deps {
    OrionNt* nt = nullptr;
    ClockSync* clock = nullptr;
    ModelStore* models = nullptr;
    const NpuRuntime* runtime = nullptr;
    std::function<void()> on_result;   // after each published result (SSE wake-up)
  };
  ObjectPipeline(std::string camera_id, Deps deps);
  ~ObjectPipeline();
  ObjectPipeline(const ObjectPipeline&) = delete;
  ObjectPipeline& operator=(const ObjectPipeline&) = delete;

  /// Apply the configuration (live). Workers are restarted only when the model file, the number
  /// of instances, their NPU cores or the input kind changed.
  void configure(const ObjectContext& ctx);
  /// NPU cores (one model instance each) and CPUs for the worker threads, assigned by the app
  /// across cameras. Empty cores = none assigned yet.
  void set_resources(const std::vector<int>& npu_cores, const std::vector<int>& cpus);
  /// The model store changed (upload, edit, delete).
  void models_changed();
  void stop();

  enum class Want { None, Gray, Color };
  /// Capture thread, every frame: does a worker want a frame captured at `t_cap_us`, and in what
  /// form? Two atomic loads when the answer is no.
  Want wants(int64_t t_cap_us) const;
  void offer(ObjectFrame&& f);

  ObjectStatusData status() const;
  uint64_t latest(ObjectsResultData& out) const { return results_.read(out); }
  bool enabled() const { return running_.load(std::memory_order_relaxed); }

 private:
  struct Plan;
  struct Facts {
    bool known = false;
    std::string layout;
    int in_w = 0, in_h = 0, num_classes = 0;
    bool quantized = false;
    std::string core_warning;
  };
  void apply();
  void start_workers(const std::shared_ptr<const Plan>& plan);
  void stop_workers();
  void worker_loop(int index);
  void publish(const Plan& plan, const ObjectFrame& meta, std::vector<Detection>& dets, uint32_t infer_us,
               int64_t t_taken, int64_t t_pre, int64_t t_run, int64_t t_post);
  std::shared_ptr<const Plan> plan() const;
  void set_worker_error(int index, const std::string& e);

  const std::string id_;
  Deps deps_;

  std::mutex apply_mu_;               // serialises configure / set_resources / models_changed / stop
  ObjectContext ctx_;                 // guarded by apply_mu_
  std::vector<int> npu_cores_, cpus_; // guarded by apply_mu_
  bool have_ctx_ = false;

  mutable std::mutex plan_mu_;
  std::shared_ptr<const Plan> plan_;
  std::atomic<uint64_t> plan_gen_{0};

  std::vector<std::thread> threads_;
  std::atomic<bool> stop_{true};
  std::atomic<bool> running_{false};
  std::atomic<int> hungry_{0};
  std::atomic<int> want_mode_{0};     // Want
  std::atomic<bool> model_gray_{false};   // the loaded model has a one-channel input
  std::atomic<int64_t> min_period_us_{0};
  std::atomic<int64_t> last_offer_cap_{0};
  LatestSlot<ObjectFrame> slot_;

  // publish state (pub_mu_)
  std::mutex pub_mu_;
  int64_t last_pub_cap_ = 0;
  BoxTracker tracker_;
  std::vector<TrackAssignment> assign_;
  std::vector<ObjsObject> pkt_objs_;
  std::vector<ObjectOut> outs_;
  std::vector<uint8_t> pkt_, poses_buf_;
  NtBatch batch_;
  int64_t last_conv_pub_ = 0, last_slow_pub_ = 0, last_classes_pub_ = 0;
  uint64_t classes_rev_pub_ = 0;
  std::string topics_nick_;
  int t_objects_ = 0, t_classes_ = 0, t_poses_ = 0;
  uint64_t tracker_key_ = 0;
  Snapshot<ObjectsResultData> results_;

  // status
  mutable std::mutex st_mu_;
  std::string unavailable_;           // why it cannot run ("" = it can)
  std::vector<std::string> worker_errors_;
  std::vector<uint8_t> worker_loaded_;
  std::vector<uint8_t> worker_failed_;
  Facts facts_;
  RateMeter rate_;
  RollingStat st_pre_, st_infer_, st_post_, st_lat_;
  std::atomic<uint64_t> n_results_{0}, n_stale_{0}, n_errors_{0}, n_restarts_{0};
  std::atomic<int> n_objects_{0};
};

}  // namespace objdet
}  // namespace orion
