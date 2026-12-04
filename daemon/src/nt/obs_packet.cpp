#include "nt/obs_packet.h"

#include <algorithm>
#include <cmath>
#include <bit>
#include <cstring>

namespace orion {

namespace {

struct Out {
  uint8_t* p;
  template <class T>
  void put(T v) {
    std::memcpy(p, &v, sizeof v);   // host is little-endian (x86-64 / aarch64)
    p += sizeof v;
  }
  void f32(double v) { put(std::isfinite(v) ? float(v) : 0.0f); }
  void f32_nan_ok(double v) { put(float(v)); }
  void f64(double v) { put(std::isfinite(v) ? v : 0.0); }
};

static_assert(std::endian::native == std::endian::little, "observation packet assumes a little-endian host");

}  // namespace

void build_obs_packet(const ObsHeader& h, const RobotPoseOut& robot, const TagIn* tags, const TagOut* to, int n,
                      std::vector<uint8_t>& out) {
  const size_t total = kObsHeaderBytes + kObsPoseBytes + kObsTagBytes * size_t(n);
  out.resize(total);
  Out o{out.data()};
  // Header (40)
  o.put<uint8_t>(1);
  o.put<uint8_t>(h.flags);
  o.put<uint16_t>(uint16_t(n));
  o.put<uint32_t>(h.frame_seq);
  o.put<int64_t>(h.capture_time_us);
  o.put<uint32_t>(h.latency_us);
  o.put<uint32_t>(h.exposure_us);
  o.put<uint16_t>(h.width);
  o.put<uint16_t>(h.height);
  o.put<float>(std::isfinite(h.fps) ? h.fps : 0.0f);
  // corr_xy, corr_xtheta, corr_ytheta (i16, x 32767) + u16 reserved; 0 unless COVARIANCE.
  const bool valid = (h.flags & kObsPoseValid) != 0;
  const bool cov = valid && (h.flags & kObsCovariance) != 0;
  auto corr = [&](double c) -> int16_t {
    if (!cov || !std::isfinite(c)) return 0;
    return int16_t(std::lround(std::clamp(c, -1.0, 1.0) * 32767.0));
  };
  o.put<int16_t>(corr(robot.corr_xy));
  o.put<int16_t>(corr(robot.corr_xt));
  o.put<int16_t>(corr(robot.corr_yt));
  o.put<uint16_t>(0);
  // Robot pose block (100)
  if (valid) {
    Quat q = quat_from_rot(robot.field_robot.R);
    o.f64(robot.field_robot.t.x);
    o.f64(robot.field_robot.t.y);
    o.f64(robot.field_robot.t.z);
    o.f64(q.w);
    o.f64(q.x);
    o.f64(q.y);
    o.f64(q.z);
    o.f32(robot.reproj_px);
    o.f32(robot.ambiguity);
    o.f32(robot.avg_distance_m);
    o.f32(robot.area_fraction);
    o.f32(robot.std_x);
    o.f32(robot.std_y);
    o.f32(robot.std_theta);
    const bool single = !robot.multi_tag && std::isfinite(robot.alt_x);
    o.f32_nan_ok(single ? robot.alt_x : NAN);
    o.f32_nan_ok(single ? robot.alt_y : NAN);
    o.f32_nan_ok(single ? robot.alt_yaw : NAN);
    o.put<uint16_t>(uint16_t(robot.tags_used));
  } else {
    for (int i = 0; i < 3; ++i) o.put<double>(0.0);
    o.put<double>(1.0);   // identity quaternion
    for (int i = 0; i < 3; ++i) o.put<double>(0.0);
    for (int i = 0; i < 7; ++i) o.put<float>(0.0f);
    for (int i = 0; i < 3; ++i) o.put<float>(NAN);
    o.put<uint16_t>(0);
  }
  o.put<uint16_t>(0);
  // Tags (112 each)
  for (int k = 0; k < n; ++k) {
    const TagIn& t = tags[k];
    const TagOut& r = to[k];
    o.put<int16_t>(int16_t(t.id));
    o.put<uint8_t>(uint8_t(t.hamming));
    o.put<uint8_t>(uint8_t((r.used ? 1 : 0) | (r.in_layout ? 2 : 0)));
    o.f32(t.decision_margin);
    for (int i = 0; i < 4; ++i) {
      o.f32(t.corners[i][0]);
      o.f32(t.corners[i][1]);
    }
    o.f32(r.area_px);
    o.f32(r.solved ? r.ambiguity : 0.0);
    auto pose = [&](const Pose3& p, double err) {
      if (!r.solved) {
        for (int i = 0; i < 3; ++i) o.put<float>(0.0f);
        o.put<float>(1.0f);
        for (int i = 0; i < 3; ++i) o.put<float>(0.0f);
        o.put<float>(0.0f);
        return;
      }
      Quat q = quat_from_rot(p.R);
      o.f32(p.t.x);
      o.f32(p.t.y);
      o.f32(p.t.z);
      o.f32(q.w);
      o.f32(q.x);
      o.f32(q.y);
      o.f32(q.z);
      o.f32(err);
    };
    pose(r.best, r.err_best_px);
    pose(r.alt, r.err_alt_px);
  }
}

void append_pose3d_struct(std::vector<uint8_t>& out, const Pose3& p) {
  Quat q = quat_from_rot(p.R);
  const double v[7] = {p.t.x, p.t.y, p.t.z, q.w, q.x, q.y, q.z};
  size_t off = out.size();
  out.resize(off + 56);
  std::memcpy(out.data() + off, v, 56);
}

}  // namespace orion
