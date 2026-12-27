#include "nt/orion_nt.h"

#include <algorithm>
#include <cctype>
#include <cmath>
#include <cstring>
#include <ctime>

#include "core/log.h"
#include "core/time.h"

namespace orion {

// ---- heading buffer ---------------------------------------------------------------------------

void HeadingBuffer::add(int64_t t, double yaw, double rate) {
  std::lock_guard lk(mu_);
  // Keep time order; drop out-of-order samples older than the newest.
  if (n_ > 0) {
    const S& last = ring_[(head_ + ring_.size() - 1) % ring_.size()];
    if (t <= last.t) return;
  }
  ring_[head_] = {t, yaw, rate};
  head_ = (head_ + 1) % ring_.size();
  n_ = std::min(n_ + 1, ring_.size());
}

void HeadingBuffer::clear() {
  std::lock_guard lk(mu_);
  n_ = head_ = 0;
}

size_t HeadingBuffer::size() const {
  std::lock_guard lk(mu_);
  return n_;
}

std::optional<double> HeadingBuffer::at(int64_t t) const {
  std::lock_guard lk(mu_);
  if (n_ == 0) return std::nullopt;
  auto get = [&](size_t i) -> const S& { return ring_[(head_ + ring_.size() - n_ + i) % ring_.size()]; };
  const S& newest = get(n_ - 1);
  if (t >= newest.t) {
    if (t - newest.t > 50000) return std::nullopt;   // too stale to extrapolate
    return wrap_angle(newest.yaw + newest.rate * double(t - newest.t) * 1e-6);
  }
  const S& oldest = get(0);
  if (t < oldest.t || newest.t - t > 1'000'000) return std::nullopt;
  // binary search for the bracketing pair
  size_t lo = 0, hi = n_ - 1;
  while (hi - lo > 1) {
    size_t mid = (lo + hi) / 2;
    if (get(mid).t <= t) lo = mid;
    else hi = mid;
  }
  const S& a = get(lo);
  const S& b = get(hi);
  if (b.t - a.t > 200000) return std::nullopt;   // gap in the data
  double f = double(t - a.t) / double(b.t - a.t);
  double d = wrap_angle(b.yaw - a.yaw);
  return wrap_angle(a.yaw + f * d);
}

// ---- robot pose buffer --------------------------------------------------------------------------

void PoseBuffer::add(int64_t t, const PlanarPose& p) {
  std::lock_guard lk(mu_);
  if (n_ > 0) {
    const S& last = ring_[(head_ + ring_.size() - 1) % ring_.size()];
    if (t <= last.t) return;
  }
  ring_[head_] = {t, p};
  head_ = (head_ + 1) % ring_.size();
  n_ = std::min(n_ + 1, ring_.size());
}

void PoseBuffer::clear() {
  std::lock_guard lk(mu_);
  n_ = head_ = 0;
}

size_t PoseBuffer::size() const {
  std::lock_guard lk(mu_);
  return n_;
}

std::optional<PlanarPose> PoseBuffer::at(int64_t t) const {
  std::lock_guard lk(mu_);
  if (n_ == 0) return std::nullopt;
  auto get = [&](size_t i) -> const S& { return ring_[(head_ + ring_.size() - n_ + i) % ring_.size()]; };
  const S& newest = get(n_ - 1);
  if (t >= newest.t) {
    if (t - newest.t > 50000) return std::nullopt;
    const double dt = double(t - newest.t) * 1e-6;
    PlanarPose p = newest.p;
    p.x += p.vx * dt;
    p.y += p.vy * dt;
    p.yaw = wrap_angle(p.yaw + p.omega * dt);
    return p;
  }
  const S& oldest = get(0);
  if (t < oldest.t || newest.t - t > 1'000'000) return std::nullopt;
  size_t lo = 0, hi = n_ - 1;
  while (hi - lo > 1) {
    size_t mid = (lo + hi) / 2;
    if (get(mid).t <= t) lo = mid;
    else hi = mid;
  }
  const S& a = get(lo);
  const S& b = get(hi);
  if (b.t - a.t > 200000) return std::nullopt;
  const double f = double(t - a.t) / double(b.t - a.t);
  PlanarPose p;
  p.x = a.p.x + f * (b.p.x - a.p.x);
  p.y = a.p.y + f * (b.p.y - a.p.y);
  p.yaw = wrap_angle(a.p.yaw + f * wrap_angle(b.p.yaw - a.p.yaw));
  p.vx = a.p.vx + f * (b.p.vx - a.p.vx);
  p.vy = a.p.vy + f * (b.p.vy - a.p.vy);
  p.omega = a.p.omega + f * (b.p.omega - a.p.omega);
  return p;
}

// ---- schema -----------------------------------------------------------------------------------

OrionNt::OrionNt(Nt4Client& nt, ClockSync& clock) : nt_(nt), clock_(clock) {}

void OrionNt::setup(const std::string& version, const std::string& device_id) {
  version_ = version;
  device_id_ = device_id;
  using nlohmann::json;
  json retained = {{"retained", true}};
  t_version_ = nt_.publish("/orion/status/version", "string", retained);
  t_rtt_ = nt_.publish("/orion/status/time_sync_rtt_us", "int");
  t_temp_ = nt_.publish("/orion/status/cpu_temp_c", "double");
  t_heartbeat_ = nt_.publish("/orion/status/heartbeat", "int");
  // Not retained: a coprocessor that leaves takes its entry with it.
  const std::string dev = DeviceTable::kPrefix + device_id + "/";
  d_name_ = nt_.publish(dev + "name", "string");
  d_version_ = nt_.publish(dev + "version", "string");
  d_protocol_ = nt_.publish(dev + "protocol", "int");
  d_heartbeat_ = nt_.publish(dev + "heartbeat", "int");
  d_cameras_ = nt_.publish(dev + "cameras", "string[]");
  d_warnings_ = nt_.publish(dev + "warnings", "string[]");
  d_layout_ = nt_.publish(dev + "field_layout", "string");
  d_synced_ = nt_.publish(dev + "time_synced", "boolean");
  nt_.subscribe({DeviceTable::kPrefix}, true, false,
                [this](const std::string& t, const NtValue& v) { devices_.on_value(t, v, mono_us()); });
  s_pose3d_ = nt_.publish("/.schema/struct:Pose3d", "structschema", retained);
  s_translation3d_ = nt_.publish("/.schema/struct:Translation3d", "structschema", retained);
  s_rotation3d_ = nt_.publish("/.schema/struct:Rotation3d", "structschema", retained);
  s_quaternion_ = nt_.publish("/.schema/struct:Quaternion", "structschema", retained);
  nt_.subscribe({"/orion/robot/", "/orion/control/"}, true, true,
                [this](const std::string& t, const NtValue& v) { on_value(t, v); });
  // Every WPILib robot publishes its match info here; it names recordings when robot code doesn't.
  // WPILib 2027 renamed the table from FMSInfo to DriverStation.
  nt_.subscribe({"/FMSInfo/EventName", "/FMSInfo/MatchType", "/FMSInfo/MatchNumber", "/DriverStation/EventName",
                 "/DriverStation/MatchType", "/DriverStation/MatchNumber"},
                false, false,
                [this](const std::string& t, const NtValue& v) { on_value(t, v); });
  nt_.on_connect([this] {
    // A new session may be a different robot / restarted clock: old robot state is void.
    clear_robot_buffers();
    {
      std::lock_guard lk(mu_);
      fms_event_.clear();
      fms_type_ = fms_number_ = 0;
      requests_.clear();
      robot_layout_.clear();
      enabled_ = record_ = false;
      fms_.reset();
      match_.clear();
      alliance_.clear();
      allowed_ids_.clear();
      r2c_override_.clear();
    }
    devices_.clear();
    send_schemas();
  });
}

void OrionNt::send_schemas() {
  NtBatch b;
  const int64_t ts = 0;   // 0 = server assigns its current time
  auto add = [&](int h, const char* s) { b.add_raw(h, ts, reinterpret_cast<const uint8_t*>(s), std::strlen(s)); };
  add(s_pose3d_, "Translation3d translation;Rotation3d rotation");
  add(s_translation3d_, "double x;double y;double z");
  add(s_rotation3d_, "Quaternion q");
  add(s_quaternion_, "double w;double x;double y;double z");
  b.add_string(t_version_, ts, version_);
  nt_.send(b, true);
}

CamTopics OrionNt::camera(const std::string& nick) {
  {
    std::lock_guard lk(mu_);
    auto it = cams_.find(nick);
    if (it != cams_.end()) return it->second;
  }
  using nlohmann::json;
  const std::string p = "/orion/" + nick + "/";
  CamTopics c;
  c.obs = nt_.publish(p + "observation", "orion.obs.v1");
  c.pose = nt_.publish(p + "pose", "struct:Pose3d");
  c.tag_ids = nt_.publish(p + "tag_ids", "int[]");
  c.tag_poses = nt_.publish(p + "tag_poses", "struct:Pose3d[]");
  c.fps = nt_.publish(p + "fps", "double");
  c.latency = nt_.publish(p + "latency_ms", "double");
  c.connected = nt_.publish(p + "connected", "boolean", json{{"retained", true}});
  c.rec_index = nt_.publish(p + "recording/frame_index", "int");
  c.tracking_mode = nt_.publish(p + "tracking_mode", "string");
  c.rec_file = nt_.publish(p + "recording/file", "string", json{{"retained", true}});
  // Exact-name subscription (a prefix subscription would echo our own high-rate topics back).
  nt_.subscribe({p + "robot_to_camera", p + "fps_limit", p + "enabled"}, false, false,
                [this](const std::string& t, const NtValue& v) { on_value(t, v); });
  std::lock_guard lk(mu_);
  cams_[nick] = c;
  return c;
}

ObjTopics OrionNt::object_topics(const std::string& nick) {
  {
    std::lock_guard lk(mu_);
    auto it = obj_cams_.find(nick);
    if (it != obj_cams_.end()) return it->second;
  }
  using nlohmann::json;
  const std::string p = "/orion/" + nick + "/";
  ObjTopics t;
  t.objects = nt_.publish(p + "objects", "orion.objects.v1");
  t.classes = nt_.publish(p + "object_classes", "string[]", json{{"retained", true}});
  t.poses = nt_.publish(p + "object_poses", "struct:Pose3d[]");
  std::lock_guard lk(mu_);
  obj_cams_[nick] = t;
  return t;
}

void OrionNt::clear_robot_buffers() {
  heading_.clear();
  robot_pose_.clear();
}

void OrionNt::on_value(const std::string& topic, const NtValue& v) {
  if (topic == "/orion/robot/heading" || topic == "/orion/robot/pose") {
    // Samples are placed in local time through the clock offset: after a clock step the stored
    // local times are off by the step, so both buffers start over.
    const uint32_t steps = clock_.state().steps;
    if (steps != buf_clock_steps_) {
      buf_clock_steps_ = steps;
      clear_robot_buffers();
    }
  }
  if (topic == "/orion/robot/pose") {
    if ((v.type != NtType::DoubleArray && v.type != NtType::FloatArray) || (v.da.size() != 3 && v.da.size() != 6))
      return;
    int64_t local;
    if (!clock_.to_local(v.server_ts, local)) return;
    PlanarPose p;
    p.x = v.da[0];
    p.y = v.da[1];
    p.yaw = v.da[2];
    if (v.da.size() == 6) {
      p.vx = v.da[3];
      p.vy = v.da[4];
      p.omega = v.da[5];
    }
    const double vals[6] = {p.x, p.y, p.yaw, p.vx, p.vy, p.omega};
    for (double d : vals)
      if (!std::isfinite(d) || std::fabs(d) > 1000) return;
    robot_pose_.add(local, p);
    pose_samples_.fetch_add(1);
    return;
  }
  if (topic == "/orion/robot/heading") {
    if ((v.type != NtType::DoubleArray && v.type != NtType::FloatArray) || v.da.empty()) return;
    int64_t local;
    if (!clock_.to_local(v.server_ts, local)) return;   // can't place it in time without sync
    double yaw = v.da[0], rate = v.da.size() > 1 ? v.da[1] : 0.0;
    if (!std::isfinite(yaw) || !std::isfinite(rate)) return;
    heading_.add(local, yaw, rate);
    heading_samples_.fetch_add(1);
    return;
  }
  std::lock_guard lk(mu_);
  if (topic == "/orion/robot/enabled" && v.type == NtType::Boolean) {
    enabled_ = v.b;
  } else if (topic == "/orion/control/record" && v.type == NtType::Boolean) {
    record_ = v.b;
  } else if (topic == "/orion/robot/fms_attached" && v.type == NtType::Boolean) {
    if (!fms_ || *fms_ != v.b) log::info("robot reports FMS {}", v.b ? "attached" : "not attached");
    fms_ = v.b;
  } else if (topic == "/orion/robot/match" && v.type == NtType::String) {
    match_ = v.s.substr(0, 64);
  } else if ((topic == "/FMSInfo/EventName" || topic == "/DriverStation/EventName") && v.type == NtType::String) {
    fms_event_ = v.s.substr(0, 32);
  } else if ((topic == "/FMSInfo/MatchType" || topic == "/FMSInfo/MatchNumber" || topic == "/DriverStation/MatchType" ||
              topic == "/DriverStation/MatchNumber") &&
             (v.type == NtType::Int || v.type == NtType::Double)) {
    int64_t n = v.type == NtType::Int ? v.i : int64_t(v.d);
    (topic.ends_with("/MatchType") ? fms_type_ : fms_number_) = n;
  } else if (topic == "/orion/robot/alliance" && v.type == NtType::String) {
    alliance_ = v.s.substr(0, 8);
  } else if (topic == "/orion/control/allowed_tag_ids" && v.type == NtType::IntArray) {
    allowed_ids_.clear();
    for (int64_t i : v.ia)
      if (i >= 0 && i < 4096) allowed_ids_.push_back(int(i));
  } else if (topic == "/orion/robot/field_layout" && v.type == NtType::DoubleArray) {
    robot_layout_ = v.da;
  } else if (topic.ends_with("/fps_limit") && (v.type == NtType::Double || v.type == NtType::Int)) {
    const double hz = v.type == NtType::Int ? double(v.i) : v.d;
    // Below 1 fps a camera could not be told from a dead one.
    requests_[topic.substr(7, topic.size() - 10 - 7)].fps_limit = std::isfinite(hz) && hz > 0 ? std::max(hz, 1.0) : 0;
  } else if (topic.ends_with("/enabled") && v.type == NtType::Boolean) {   // robot/enabled: handled above
    requests_[topic.substr(7, topic.size() - 8 - 7)].enabled = v.b;
  } else if (topic.size() > 16 && topic.compare(topic.size() - 16, 16, "/robot_to_camera") == 0 &&
             (v.type == NtType::DoubleArray || v.type == NtType::FloatArray)) {
    // 7 == strlen("/orion/")
    std::string nick = topic.substr(7, topic.size() - 16 - 7);
    if (v.da.size() == 7) {
      bool finite = true;
      for (double d : v.da) finite = finite && std::isfinite(d) && std::fabs(d) < 100;
      Quat q{v.da[3], v.da[4], v.da[5], v.da[6]};
      if (finite && (q.w * q.w + q.x * q.x + q.y * q.y + q.z * q.z) > 0.5) {
        r2c_override_[nick] = Pose3{rot_from_quat(q), {v.da[0], v.da[1], v.da[2]}};
        return;
      }
    }
    log::warn("nt: ignoring malformed {}", topic);
  }
}

std::optional<bool> OrionNt::fms_attached() const {
  std::lock_guard lk(mu_);
  if (!nt_.connected()) return std::nullopt;
  return fms_;
}

bool OrionNt::robot_enabled() const {
  std::lock_guard lk(mu_);
  return enabled_ && nt_.connected();
}
bool OrionNt::record_requested() const {
  std::lock_guard lk(mu_);
  return record_ && nt_.connected();
}
std::string OrionNt::match() const {
  std::lock_guard lk(mu_);
  if (!match_.empty()) return match_;
  std::time_t now = std::time(nullptr);
  std::tm tm{};
  gmtime_r(&now, &tm);
  int year = tm.tm_year + 1900;
  // An Orange Pi without a network time source may boot in 1970: leave the year out then.
  return fms_match_label(fms_event_, fms_type_, fms_number_, year >= 2020 ? year : 0);
}

std::string fms_match_label(const std::string& event, int64_t type, int64_t number, int year) {
  static const char* kinds[] = {"", "p", "qm", "e"};
  if (type < 1 || type > 3 || number <= 0) return "";
  std::string ev;
  for (char c : event)
    if (std::isalnum(static_cast<unsigned char>(c))) ev += char(std::tolower(static_cast<unsigned char>(c)));
  if (ev.empty()) return "";
  return (year > 0 ? std::to_string(year) : std::string()) + ev + "_" + kinds[type] + std::to_string(number);
}
std::string OrionNt::alliance() const {
  std::lock_guard lk(mu_);
  return alliance_;
}
std::vector<int> OrionNt::allowed_tag_ids() const {
  std::lock_guard lk(mu_);
  return allowed_ids_;
}
std::optional<Pose3> OrionNt::robot_to_camera_override(const std::string& nick) const {
  std::lock_guard lk(mu_);
  auto it = r2c_override_.find(nick);
  if (it == r2c_override_.end()) return std::nullopt;
  return it->second;
}

CameraRequest OrionNt::camera_request(const std::string& nick) const {
  if (!nt_.connected()) return {};
  std::lock_guard lk(mu_);
  auto it = requests_.find(nick);
  return it == requests_.end() ? CameraRequest{} : it->second;
}

std::vector<double> OrionNt::robot_field_layout() const {
  if (!nt_.connected()) return {};
  std::lock_guard lk(mu_);
  return robot_layout_;
}

std::vector<DeviceEntry> OrionNt::other_devices() const {
  if (!nt_.connected()) return {};
  return devices_.others(device_id_, mono_us());
}

void OrionNt::publish_device(const DeviceReport& r) {
  if (!nt_.connected()) return;
  NtBatch b;
  int64_t ts;
  const bool synced = clock_.to_server(mono_us(), ts);
  // Everything every second (a few hundred bytes): a robot program that restarts has it at once.
  b.add_string(d_name_, ts, r.name);
  b.add_string(d_version_, ts, version_);
  b.add_int(d_protocol_, ts, kProtocolVersion);
  b.add_string_array(d_cameras_, ts, r.cameras);
  b.add_string_array(d_warnings_, ts, r.warnings);
  b.add_string(d_layout_, ts, r.field_layout);
  b.add_bool(d_synced_, ts, synced);
  b.add_int(d_heartbeat_, ts, heartbeat_);
  nt_.send(b);
}

void OrionNt::publish_disconnected(const CamTopics& t) {
  if (!nt_.connected()) return;
  NtBatch b;
  int64_t ts;
  clock_.to_server(mono_us(), ts);
  b.add_bool(t.connected, ts, false);
  nt_.send(b);
}

void OrionNt::publish_status(double cpu_temp_c) {
  if (!nt_.connected()) return;
  NtBatch b;
  int64_t ts;
  clock_.to_server(mono_us(), ts);
  b.add_int(t_heartbeat_, ts, ++heartbeat_);
  b.add_int(t_rtt_, ts, clock_.state().rtt_us);
  if (std::isfinite(cpu_temp_c)) b.add_double(t_temp_, ts, cpu_temp_c);
  nt_.send(b);
}

}  // namespace orion
