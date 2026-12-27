// The Orion NT schema (docs/NT_SCHEMA.md) on top of Nt4Client: per-camera publishers,
// status topics, struct schemas, and the robot -> coprocessor state (heading buffer etc.).
#pragma once

#include <array>
#include <map>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

#include "nt/devices.h"
#include "nt/nt4_client.h"
#include "pose/geometry.h"

namespace orion {

struct CamTopics {
  int obs = 0, pose = 0, tag_ids = 0, tag_poses = 0, fps = 0, latency = 0, connected = 0, rec_index = 0, rec_file = 0,
      tracking_mode = 0;
};

/// Object-detection topics of a camera (docs/NT_SCHEMA.md), announced only when it is enabled.
struct ObjTopics {
  int objects = 0, classes = 0, poses = 0;
};

/// The match label (e.g. "2027casj_qm42") from what WPILib's DriverStation publishes under /FMSInfo
/// (WPILib 2027: /DriverStation): event name, match type (0 none, 1 practice, 2 qualification, 3 elimination) and match number.
/// `year` prefixes the event when > 0. Empty when there is no event or match (no FMS).
std::string fms_match_label(const std::string& event, int64_t type, int64_t number, int year);

/// 1 s ring of robot headings in local time, interpolated at capture time.
class HeadingBuffer {
 public:
  void add(int64_t local_us, double yaw, double rate);
  /// Heading at `local_us`; extrapolates ≤ 50 ms past the newest sample using the yaw rate.
  std::optional<double> at(int64_t local_us) const;
  void clear();
  size_t size() const;

 private:
  struct S {
    int64_t t;
    double yaw, rate;
  };
  mutable std::mutex mu_;
  std::array<S, 256> ring_{};
  size_t n_ = 0, head_ = 0;
};

/// Planar robot pose (WPILib field frame) with field-relative velocity.
struct PlanarPose {
  double x = 0, y = 0, yaw = 0;
  double vx = 0, vy = 0, omega = 0;
};

/// 1 s ring of robot-published poses (/orion/robot/pose) in local time. Same rules as
/// HeadingBuffer: linear interpolation (yaw unwrapped) between samples at most 200 ms apart,
/// extrapolation at most 50 ms past the newest sample using its velocity, nothing older than 1 s.
class PoseBuffer {
 public:
  void add(int64_t local_us, const PlanarPose& p);
  std::optional<PlanarPose> at(int64_t local_us) const;
  void clear();
  size_t size() const;

 private:
  struct S {
    int64_t t;
    PlanarPose p;
  };
  mutable std::mutex mu_;
  std::array<S, 256> ring_{};
  size_t n_ = 0, head_ = 0;
};

/// What robot code asked of a camera (OrionCamera::SetFpsLimit / SetEnabled).
struct CameraRequest {
  double fps_limit = 0;   // 0 = no limit
  bool enabled = true;
};

/// What this device announces under /orion/devices/<id>/ once per second.
struct DeviceReport {
  std::string name;
  std::vector<std::string> cameras;    // nicknames of the enabled cameras
  std::vector<std::string> warnings;   // everything the dashboard warns about
  std::string field_layout;            // name of the active layout
};

class OrionNt {
 public:
  /// Version of what robot code and oriond agree on beyond the packet formats: the
  /// /orion/devices tree and the per-camera control topics. Published as `protocol`; the same
  /// number is kProtocolVersion in robotlib/include/orion/OrionVersion.h.
  static constexpr int kProtocolVersion = 1;

  OrionNt(Nt4Client& nt, ClockSync& clock);
  void setup(const std::string& version, const std::string& device_id);
  CamTopics camera(const std::string& nickname);
  ObjTopics object_topics(const std::string& nickname);

  HeadingBuffer& heading() { return heading_; }
  PoseBuffer& robot_pose() { return robot_pose_; }
  bool robot_enabled() const;
  bool record_requested() const;
  std::string match() const;
  std::string alliance() const;
  std::vector<int> allowed_tag_ids() const;
  /// /orion/robot/fms_attached; nullopt = never published or NT down.
  std::optional<bool> fms_attached() const;
  /// Convenience topics (pose, tag_ids, tag_poses, tracking_mode): 0 = every frame, -1 = off,
  /// else minimum interval in µs (Settings.network.ntConvenienceHz).
  void set_convenience_period_us(int64_t p) { conv_period_us_ = p; }
  int64_t convenience_period_us() const { return conv_period_us_.load(); }
  std::optional<Pose3> robot_to_camera_override(const std::string& nickname) const;
  /// Limits set by robot code; the defaults while it is not connected, so that a robot program
  /// that stops never leaves a camera off.
  CameraRequest camera_request(const std::string& nickname) const;
  /// /orion/robot/field_layout, empty when robot code does not publish it.
  std::vector<double> robot_field_layout() const;
  /// Other coprocessors on this robot that are alive now.
  std::vector<DeviceEntry> other_devices() const;
  const std::string& device_id() const { return device_id_; }

  /// Send a batch of values on the underlying client (false if not connected).
  bool send(const NtBatch& b) { return nt_.send(b); }
  bool connected() const { return nt_.connected(); }
  /// Called at 1 Hz from the status thread.
  void publish_status(double cpu_temp_c);
  /// Called at 1 Hz from the status thread.
  void publish_device(const DeviceReport& r);
  /// Announce that a camera stopped delivering frames (disabled, removed, shutdown).
  void publish_disconnected(const CamTopics& t);
  uint64_t heading_samples() const { return heading_samples_.load(); }
  uint64_t pose_samples() const { return pose_samples_.load(); }

 private:
  void on_value(const std::string& topic, const NtValue& v);
  void send_schemas();

  Nt4Client& nt_;
  ClockSync& clock_;
  HeadingBuffer heading_;
  PoseBuffer robot_pose_;
  void clear_robot_buffers();
  uint32_t buf_clock_steps_ = 0;   // ClockSync steps seen by the robot-state buffers (NT thread)
  mutable std::mutex mu_;
  std::map<std::string, CamTopics> cams_;
  std::map<std::string, ObjTopics> obj_cams_;
  std::map<std::string, Pose3> r2c_override_;
  bool enabled_ = false, record_ = false;
  std::string match_, alliance_;
  // What the robot's DriverStation publishes under /FMSInfo: the match label when robot code sets
  // none on /orion/robot/match.
  std::string fms_event_;
  int64_t fms_type_ = 0, fms_number_ = 0;
  std::vector<int> allowed_ids_;
  int t_version_ = 0, t_rtt_ = 0, t_temp_ = 0, t_heartbeat_ = 0;
  int d_name_ = 0, d_version_ = 0, d_protocol_ = 0, d_heartbeat_ = 0, d_cameras_ = 0, d_warnings_ = 0, d_layout_ = 0,
      d_synced_ = 0;
  int s_pose3d_ = 0, s_translation3d_ = 0, s_rotation3d_ = 0, s_quaternion_ = 0;
  std::string version_, device_id_;
  DeviceTable devices_;
  std::map<std::string, CameraRequest> requests_;   // by nickname, guarded by mu_
  std::vector<double> robot_layout_;                // guarded by mu_
  int64_t heartbeat_ = 0;
  std::atomic<uint64_t> heading_samples_{0}, pose_samples_{0};
  std::optional<bool> fms_;   // guarded by mu_
  std::atomic<int64_t> conv_period_us_{0};
};

}  // namespace orion
