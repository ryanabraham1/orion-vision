#include "doctest.h"

#include <cmath>
#include <cstring>

#include "nt/msgpack.h"
#include "nt/obs_packet.h"

using namespace orion;

namespace {
template <class T>
T rd(const std::vector<uint8_t>& b, size_t off) {
  T v;
  std::memcpy(&v, b.data() + off, sizeof v);
  return v;
}
}  // namespace

TEST_CASE("obs packet: layout matches docs/NT_SCHEMA.md byte for byte") {
  ObsHeader h;
  h.flags = kObsTimeSynced | kObsPoseValid | kObsCalibrated;
  h.frame_seq = 0x01020304;
  h.capture_time_us = 1234567890123ll;
  h.latency_us = 15000;
  h.exposure_us = 2000;
  h.width = 1600;
  h.height = 1200;
  h.fps = 59.5f;
  RobotPoseOut r;
  r.valid = true;
  r.field_robot.t = {1.5, 2.5, 0.0};
  r.reproj_px = 0.25;
  r.std_x = 0.1;
  r.tags_used = 2;
  TagIn tags[2];
  TagOut outs[2];
  tags[0].id = 3;
  tags[1].id = 9;
  tags[1].hamming = 1;
  tags[1].decision_margin = 77.5f;
  tags[1].corners[2][0] = 321.5;
  outs[1].used = true;
  outs[1].solved = true;
  outs[1].in_layout = true;
  outs[1].best.t = {1, 2, 3};
  outs[1].alt.t = {4, 5, 6};
  std::vector<uint8_t> b;
  build_obs_packet(h, r, tags, outs, 2, b);
  REQUIRE(b.size() == 40 + 100 + 2 * 112);
  CHECK(b[0] == 1);
  CHECK(b[1] == (kObsTimeSynced | kObsPoseValid | kObsCalibrated));
  CHECK(rd<uint16_t>(b, 2) == 2);
  CHECK(rd<uint32_t>(b, 4) == 0x01020304u);
  CHECK(rd<int64_t>(b, 8) == 1234567890123ll);
  CHECK(rd<uint32_t>(b, 16) == 15000u);
  CHECK(rd<uint32_t>(b, 20) == 2000u);
  CHECK(rd<uint16_t>(b, 24) == 1600);
  CHECK(rd<uint16_t>(b, 26) == 1200);
  CHECK(rd<float>(b, 28) == 59.5f);
  CHECK(rd<uint32_t>(b, 32) == 0u);
  CHECK(rd<uint32_t>(b, 36) == 0u);
  // pose block @40
  CHECK(rd<double>(b, 40) == 1.5);
  CHECK(rd<double>(b, 48) == 2.5);
  CHECK(rd<double>(b, 64) == 1.0);   // qw of identity
  CHECK(rd<float>(b, 96) == 0.25f);
  CHECK(rd<float>(b, 112) == doctest::Approx(0.1f));
  CHECK(rd<uint16_t>(b, 136) == 2);
  CHECK(rd<uint16_t>(b, 138) == 0);
  // tag 1 @ 40+100+112
  size_t t = 140 + 112;
  CHECK(rd<int16_t>(b, t) == 9);
  CHECK(b[t + 2] == 1);
  CHECK(b[t + 3] == 3);   // used | in layout
  CHECK(rd<float>(b, t + 4) == 77.5f);
  CHECK(rd<float>(b, t + 8 + 4 * 4) == 321.5f);   // corners[2].x
  CHECK(rd<float>(b, t + 48) == 1.0f);   // tx
  CHECK(rd<float>(b, t + 80) == 4.0f);   // alt_tx
}

TEST_CASE("obs packet: COVARIANCE flag carries the three i16 correlations in the former reserved bytes") {
  ObsHeader h;
  h.flags = kObsTimeSynced | kObsPoseValid | kObsCalibrated | kObsCovariance;
  RobotPoseOut r;
  r.valid = true;
  r.covariance_valid = true;
  r.std_x = 0.02;
  r.std_y = 0.03;
  r.std_theta = 0.01;
  r.corr_xy = 0.5;
  r.corr_xt = -1.7;   // clamped
  r.corr_yt = NAN;    // never written as garbage
  std::vector<uint8_t> b;
  build_obs_packet(h, r, nullptr, nullptr, 0, b);
  REQUIRE(b.size() == 140);
  CHECK(b[1] == (kObsTimeSynced | kObsPoseValid | kObsCalibrated | kObsCovariance));
  CHECK((b[1] & 0x20) != 0);
  CHECK(rd<int16_t>(b, 32) == 16384);    // round(0.5 * 32767)
  CHECK(rd<int16_t>(b, 34) == -32767);
  CHECK(rd<int16_t>(b, 36) == 0);
  CHECK(rd<uint16_t>(b, 38) == 0);
  // Reconstruct cov(x, y) as a reader would.
  const double cxy = rd<int16_t>(b, 32) / 32767.0 * rd<float>(b, 112) * rd<float>(b, 116);
  CHECK(cxy == doctest::Approx(0.5 * 0.02 * 0.03).epsilon(1e-3));
  // Without the flag (or without a valid pose) the bytes stay 0, as before 0.3.
  h.flags = kObsPoseValid;
  build_obs_packet(h, r, nullptr, nullptr, 0, b);
  CHECK(rd<uint32_t>(b, 32) == 0u);
  CHECK(rd<uint32_t>(b, 36) == 0u);
  h.flags = kObsCovariance;
  build_obs_packet(h, r, nullptr, nullptr, 0, b);
  CHECK(rd<uint32_t>(b, 32) == 0u);
}

TEST_CASE("obs packet: invalid pose block is zeroed, alt fields NaN, never inf") {
  ObsHeader h;
  RobotPoseOut r;
  r.valid = false;
  r.field_robot.t = {NAN, INFINITY, 1};
  std::vector<uint8_t> b;
  build_obs_packet(h, r, nullptr, nullptr, 0, b);
  REQUIRE(b.size() == 140);
  for (size_t off = 40; off < 64; off += 8) CHECK(rd<double>(b, off) == 0.0);
  CHECK(rd<double>(b, 64) == 1.0);   // identity quaternion, never NaN
  for (size_t off = 72; off < 96; off += 8) CHECK(rd<double>(b, off) == 0.0);
  CHECK(std::isnan(rd<float>(b, 124)));
  for (size_t off = 96; off < 124; off += 4) CHECK(std::isfinite(rd<float>(b, off)));
}

TEST_CASE("struct:Pose3d encoding is 7 little-endian doubles") {
  std::vector<uint8_t> b;
  Pose3 p;
  p.t = {1, 2, 3};
  append_pose3d_struct(b, p);
  REQUIRE(b.size() == 56);
  CHECK(rd<double>(b, 0) == 1);
  CHECK(rd<double>(b, 16) == 3);
  CHECK(rd<double>(b, 24) == 1);   // qw
}

TEST_CASE("msgpack round trip and malformed input") {
  std::vector<uint8_t> o;
  msgpack::Writer w(o);
  w.array(4);
  w.integer(-1);
  w.integer(123456789012345ll);
  w.integer(2);
  w.f64(3.25);
  msgpack::Reader r(o.data(), o.size());
  uint32_t n;
  int64_t a, b, c;
  double d;
  REQUIRE(r.read_array(n));
  CHECK(n == 4);
  CHECK(r.read_int(a));
  CHECK(r.read_int(b));
  CHECK(r.read_int(c));
  CHECK(r.read_double(d));
  CHECK(a == -1);
  CHECK(b == 123456789012345ll);
  CHECK(d == 3.25);
  // Truncations of a valid message must fail cleanly, never read past the end.
  for (size_t cut = 0; cut < o.size(); ++cut) {
    msgpack::Reader t(o.data(), cut);
    uint32_t m;
    int64_t x;
    bool ok = t.read_array(m) && t.read_int(x) && t.read_int(x) && t.read_int(x) && t.read_double(d);
    CHECK_FALSE(ok);
  }
  // Absurd lengths
  const uint8_t bad[] = {0xdd, 0xff, 0xff, 0xff, 0xff};
  msgpack::Reader t(bad, sizeof bad);
  CHECK((!t.read_array(n) || !t.skip()));
}
