// Tests for the vision simulator (orion/OrionSim.h). Included by test_robotlib.cpp; the tests
// that need no NetworkTables are also run alone by tests/run_sim_local.sh.
// Expects CHECK(c) and NEAR(a, b, e) to be defined.
#pragma once

#include <cmath>
#include <cstdio>
#include <map>
#include <random>
#include <vector>

#include "orion/OrionSim.h"

namespace simtest {

using orion::ObservationPacket;
using orion::SimCameraProperties;
using orion::SimFrame;
using orion::simdetail::Rt;
namespace geo = orion::geo;
namespace un = orion::un;

constexpr double kPi = 3.14159265358979323846;
inline double Deg(double d) { return d * kPi / 180; }

// A tag on the wall at x = 16, facing -x (toward the robot).
inline geo::Pose3d WallTag(double y, double z) {
  return geo::Pose3d{geo::Translation3d{un::meter_t{16.0}, un::meter_t{y}, un::meter_t{z}},
                     geo::Rotation3d{un::radian_t{0}, un::radian_t{0}, un::radian_t{kPi}}};
}
inline geo::Pose3d Robot(double x, double y, double yawDeg) {
  return geo::Pose3d{geo::Translation3d{un::meter_t{x}, un::meter_t{y}, un::meter_t{0}},
                     geo::Rotation3d{un::radian_t{0}, un::radian_t{0}, un::radian_t{Deg(yawDeg)}}};
}
// 0.3 m forward, 0.5 m up, pitched 10° up (WPILib: negative pitch = nose up).
inline geo::Transform3d Front() {
  return geo::Transform3d{geo::Translation3d{un::meter_t{0.3}, un::meter_t{0}, un::meter_t{0.5}},
                          geo::Rotation3d{un::radian_t{0}, un::radian_t{Deg(-10)}, un::radian_t{0}}};
}

struct Scene {
  std::map<int, Rt> tags;
  orion::simdetail::FrameInput in;
  orion::simdetail::PoseOptions opt;
  Scene(const geo::Pose3d& robot, std::vector<geo::Pose3d> poses) {
    for (size_t i = 0; i < poses.size(); ++i) tags[int(i) + 1] = Rt::Of(poses[i]);
    in.robotAtCapture = in.robotAtExposureStart = in.robotAtExposureEnd = Rt::Of(robot);
    in.robotToCamera = Rt::Of(Front());
    in.tags = &tags;
    in.field = {16.54, 8.07, false};
  }
  orion::simdetail::FrameOutput Run(const SimCameraProperties& p, uint64_t seed = 1) {
    std::mt19937_64 rng{seed};
    return orion::simdetail::Pipeline{p, opt}.Process(in, rng);
  }
};

inline void TestSimEncode() {
  ObservationPacket p;
  p.flags = 0x3F;
  p.frameSeq = 0xF0000001u;
  p.captureTimeUs = 123456789012LL;
  p.latencyUs = 9500;
  p.exposureUs = 800;
  p.imageWidth = 1600;
  p.imageHeight = 1304;
  p.fps = 59.9f;
  p.corrXY = 123;
  p.corrXTheta = -32767;
  p.robotPose[0] = 1.5;
  p.robotPose[3] = 1;
  p.altYaw = NAN;
  p.numTagsUsed = 1;
  orion::PacketTag t;
  t.id = 7;
  t.flags = 3;
  t.corners[7] = 108;
  t.best[3] = 1;
  t.altReprojErrorPx = 1.9f;
  p.tags.push_back(t);
  auto bytes = p.Encode();
  CHECK(bytes.size() == 40 + 100 + 112);
  auto d = ObservationPacket::Decode(bytes);
  CHECK(d.has_value());
  if (!d) return;
  CHECK(d->flags == 0x3F && d->frameSeq == 0xF0000001u && d->captureTimeUs == 123456789012LL);
  CHECK(d->latencyUs == 9500 && d->imageHeight == 1304 && d->corrXTheta == -32767);
  CHECK(d->robotPose[0] == 1.5 && std::isnan(d->altYaw));
  CHECK(d->tags[0].id == 7 && d->tags[0].corners[7] == 108 && d->tags[0].altReprojErrorPx == 1.9f);
  CHECK(d->Encode() == bytes);
}

inline void TestSimProjection() {
  auto p = SimCameraProperties::Perfect();
  auto uv = p.Project(2, 0.5, 0.25);  // ahead, left, up → left of and above the centre
  CHECK(uv.has_value());
  if (uv) {
    NEAR((*uv)[0], 800 - 1000 * 0.25, 1e-9);
    NEAR((*uv)[1], 652 - 1000 * 0.125, 1e-9);
  }
  CHECK(!p.Project(-1, 0, 0));
  NEAR(p.FovHorizontalDeg(), 77.3, 0.1);
  NEAR(SimCameraProperties{}.SetFovDiagonalDeg(90).fx, std::hypot(1600, 1304) / 2, 1e-9);
}

inline void TestSimPerfectPose() {
  const auto robot = Robot(12.0, 0.4, 10);
  Scene s{robot, {WallTag(0, 0.6), WallTag(1, 0.6), WallTag(-1, 1.2)}};
  auto out = s.Run(SimCameraProperties::Perfect());
  const auto& p = out.packet;
  CHECK(p.tags.size() == 3);
  CHECK(p.PoseValid() && p.MultiTag() && p.Covariance() && p.Calibrated());
  CHECK(p.numTagsUsed == 3);
  NEAR(p.robotPose[0], 12.0, 1e-6);
  NEAR(p.robotPose[1], 0.4, 1e-6);
  NEAR(p.robotPose[2], 0.0, 1e-6);
  NEAR(p.reprojErrorPx, 0.0, 1e-4);
  const auto cam = robot.TransformBy(Front());
  const geo::Transform3d truth{cam, WallTag(0, 0.6)};
  NEAR(p.tags[0].best[0], truth.X().value(), 1e-4);
  NEAR(p.tags[0].best[1], truth.Y().value(), 1e-4);
  NEAR(p.tags[0].best[2], truth.Z().value(), 1e-4);
  CHECK(p.stdX > 0.004 && p.stdX < 0.2);
  CHECK(p.stdTheta > 0 && p.stdTheta < 0.2);
  // Behind the origin is off a field measured from its corner, and on one measured from its centre.
  const auto tagAt = [](double y) {
    return geo::Pose3d{geo::Translation3d{un::meter_t{-2}, un::meter_t{y}, un::meter_t{0.6}},
                       geo::Rotation3d{un::radian_t{0}, un::radian_t{0}, un::radian_t{kPi}}};
  };
  Scene behind{Robot(-6, 0, 0), {tagAt(0), tagAt(1)}};
  CHECK(!behind.Run(SimCameraProperties::Perfect()).packet.PoseValid());
  behind.in.field.centered = true;
  CHECK(behind.Run(SimCameraProperties::Perfect()).packet.PoseValid());
  // Corner order: bottom-left, bottom-right, top-right, top-left in the image (v down).
  const float* c = p.tags[0].corners;
  CHECK(c[0] < c[2] && c[1] > c[5]);
  NEAR(c[1], c[3], 3);
  // The true camera pose is reported.
  NEAR(out.fieldToCamera.t[2], 0.5, 1e-9);
}

inline void TestSimVisibility() {
  Scene s{Robot(12, 0, 0),
          {WallTag(0, 0.6),                                                       // in view
           WallTag(9, 0.6),                                                       // outside the FOV
           geo::Pose3d{geo::Translation3d{un::meter_t{10}, un::meter_t{0}, un::meter_t{0.6}},
                       geo::Rotation3d{}},                                        // behind
           geo::Pose3d{geo::Translation3d{un::meter_t{16}, un::meter_t{0.5}, un::meter_t{0.6}},
                       geo::Rotation3d{}}}};                                      // facing away
  auto out = s.Run(SimCameraProperties::Perfect());
  CHECK(out.packet.tags.size() == 1 && out.packet.tags[0].id == 1);
  CHECK(!out.packet.MultiTag());

  Scene far{Robot(1, 0, 0), {WallTag(0, 0.6)}};
  auto p = SimCameraProperties::Perfect();
  p.minTagAreaPx = 2000;
  auto none = far.Run(p);
  CHECK(none.packet.tags.empty() && !none.packet.PoseValid());

  // Ground-truth visibility helper.
  orion::OrionVisionSim sim{std::nullopt};
  auto& cam = sim.AddCamera("front", Front(), SimCameraProperties::ThriftyCam());
  std::map<int, geo::Pose3d> tags{{1, WallTag(0, 0.6)}, {2, WallTag(9, 0.6)}};
  auto ids = cam.VisibleTags(Robot(12, 0, 0), tags);
  CHECK(ids.size() == 1 && ids[0] == 1);
}

inline void TestSimAmbiguity() {
  auto props = SimCameraProperties::ThriftyCam().SetCornerNoisePx(0.5);
  const auto level = geo::Transform3d{geo::Translation3d{un::meter_t{0.3}, un::meter_t{0}, un::meter_t{0.6}},
                                      geo::Rotation3d{}};
  int ambiguous = 0;
  const int n = 50;
  for (int i = 0; i < n; ++i) {
    Scene s{Robot(10, 0, 0), {WallTag(0, 0.6)}};
    s.in.robotToCamera = Rt::Of(level);
    auto out = s.Run(props, 100 + i);
    CHECK(out.packet.tags.size() == 1);
    if (!out.packet.PoseValid()) {
      ++ambiguous;
      CHECK(out.packet.ambiguity > 0.2f);
    }
  }
  if (!(ambiguous > n / 2)) std::printf("  head-on far single tag: %d/%d ambiguous\n", ambiguous, n);
  CHECK(ambiguous > n / 2);

  Scene near{Robot(14.3, -1.0, 30), {WallTag(0, 0.6)}};
  auto out = near.Run(props, 5);
  CHECK(out.packet.tags.size() == 1);
  if (!(out.packet.ambiguity < 0.2f)) std::printf("  near oblique ambiguity %f\n", out.packet.ambiguity);
  CHECK(out.packet.ambiguity < 0.2f);
  CHECK(out.packet.PoseValid());
  CHECK(!std::isnan(out.packet.altX));
}

inline void TestSimHeading() {
  Scene s{Robot(13, 0.2, -5), {WallTag(0, 0.6)}};
  s.in.headingYaw = Deg(-5);
  auto out = s.Run(SimCameraProperties::ThriftyCam(), 2);
  const auto& p = out.packet;
  CHECK(p.HeadingConstrained() && p.PoseValid());
  CHECK(p.stdTheta == 1000.0f && p.corrXTheta == 0 && p.corrYTheta == 0);
  NEAR(p.robotPose[0], 13.0, 0.1);
  NEAR(p.robotPose[1], 0.2, 0.1);
  // AUTO: two tags → multi-tag without the constraint; ALWAYS: constrained.
  Scene two{Robot(13, 0.2, -5), {WallTag(0, 0.6), WallTag(1, 0.6)}};
  two.in.headingYaw = Deg(-5);
  auto o2 = two.Run(SimCameraProperties::ThriftyCam(), 2);
  CHECK(!o2.packet.HeadingConstrained() && o2.packet.MultiTag());
  two.opt.heading = orion::simdetail::PoseOptions::Heading::kAlways;
  auto o3 = two.Run(SimCameraProperties::ThriftyCam(), 2);
  CHECK(o3.packet.HeadingConstrained() && o3.packet.MultiTag() && o3.packet.numTagsUsed == 2);
}

// The published std devs and correlations describe the actual error.
inline void TestSimConsistency() {
  auto props = SimCameraProperties::ThriftyCam().SetCornerNoisePx(0.6);
  const auto robot = Robot(11.5, 0.3, 8);
  const int n = 300;
  double se[3] = {}, sv[3] = {}, cs[3] = {}, cc[3] = {};
  for (int i = 0; i < n; ++i) {
    Scene s{robot, {WallTag(0, 0.6), WallTag(1.2, 0.6)}};
    auto p = s.Run(props, 1000 + i).packet;
    CHECK(p.PoseValid() && p.Covariance());
    const auto R = orion::simdetail::QuatToMat(p.robotPose[3], p.robotPose[4], p.robotPose[5], p.robotPose[6]);
    const double e[3] = {p.robotPose[0] - 11.5, p.robotPose[1] - 0.3,
                         std::remainder(std::atan2(R[3], R[0]) - Deg(8), 2 * kPi)};
    const double sd[3] = {p.stdX, p.stdY, p.stdTheta};
    for (int k = 0; k < 3; ++k) {
      se[k] += e[k] * e[k];
      sv[k] += sd[k] * sd[k];
    }
    cs[0] += e[0] * e[1];
    cs[1] += e[0] * e[2];
    cs[2] += e[1] * e[2];
    cc[0] += p.corrXY / 32767.0;
    cc[1] += p.corrXTheta / 32767.0;
    cc[2] += p.corrYTheta / 32767.0;
  }
  for (int k = 0; k < 3; ++k) {
    const double ratio = std::sqrt(se[k] / sv[k]);  // actual rms error / claimed std
    if (!(ratio > 0.7 && ratio < 1.4)) std::printf("  axis %d: error/std = %f\n", k, ratio);
    CHECK(ratio > 0.7 && ratio < 1.4);
  }
  const int pairs[3][2] = {{0, 1}, {0, 2}, {1, 2}};
  for (int k = 0; k < 3; ++k) {
    const double emp = cs[k] / std::sqrt(se[pairs[k][0]] * se[pairs[k][1]]);
    if (!(std::abs(emp - cc[k] / n) < 0.15)) std::printf("  corr %d: actual %f claimed %f\n", k, emp, cc[k] / n);
    CHECK(std::abs(emp - cc[k] / n) < 0.15);
  }
}

inline void TestSimTiming() {
  orion::OrionVisionSim sim{std::nullopt};
  sim.AddTag(1, WallTag(0, 0.6));
  sim.AddTag(2, WallTag(1, 0.6));
  sim.SetFieldSize(un::meter_t{16.54}, un::meter_t{8.07});
  auto& cam = sim.AddCamera("front", Front(), SimCameraProperties::ThriftyCam());
  cam.SetSeed(3);
  std::vector<SimFrame> frames;
  cam.AddFrameListener([&](const SimFrame& f) { frames.push_back(f); });
  const auto robot = Robot(12, 0.4, 0);
  const int64_t t0 = 10'000'000;
  for (int i = 0; i <= 50; ++i) sim.Update(robot, t0 + i * 20'000);  // 1 s of robot loops
  if (!(frames.size() >= 57 && frames.size() <= 61)) std::printf("  frames: %zu\n", frames.size());
  CHECK(frames.size() >= 57 && frames.size() <= 61);
  CHECK(cam.GetFramesDropped() == 0);
  const SimFrame* last = nullptr;
  for (const auto& f : frames) {
    auto p = ObservationPacket::Decode(f.bytes);
    CHECK(p.has_value());
    if (!p) continue;
    CHECK(p->TimeSynced() && p->PoseValid() && p->MultiTag());
    CHECK(f.tagIds.size() == 2);
    // ~14 ms capture → publish.
    CHECK(f.latency.value() > 0.008 && f.latency.value() < 0.025);
    CHECK(f.arrivalTime.value() >= f.captureTime.value() + f.latency.value() - 1e-9);
    NEAR(f.captureTime.value(), f.publishedCaptureTime.value(), 0.001);
    CHECK(f.estimatedRobotPose.has_value());
    // Within 5 sigma of the truth, by the std dev the packet itself claims.
    if (f.estimatedRobotPose) NEAR(f.estimatedRobotPose->X().value(), 12.0, 5 * p->stdX);
    if (last) {
      CHECK(f.frameSeq == last->frameSeq + 1);
      NEAR(f.captureTime.value() - last->captureTime.value(), 1.0 / 60, 1e-4);
    }
    last = &f;
  }
  if (last) CHECK(last->arrivalTime.value() <= (t0 + 50 * 20'000) * 1e-6 + 1e-9);

  // A pipeline slower than the frame period drops frames (frame_seq gaps) and never queues.
  orion::OrionVisionSim slow{std::nullopt};
  slow.AddTag(1, WallTag(0, 0.6));
  auto props = SimCameraProperties::ThriftyCam();
  props.detectMs = 25;
  props.detectStdMs = 0;
  auto& sc = slow.AddCamera("front", Front(), props);
  sc.SetSeed(3);   // about 35 frames fit in the second: without a seed the limit below failed now and then
  std::vector<SimFrame> sf;
  sc.AddFrameListener([&](const SimFrame& f) { sf.push_back(f); });
  for (int i = 0; i <= 50; ++i) slow.Update(robot, t0 + i * 20'000);
  if (!(sc.GetFramesDropped() > 20 && sf.size() < 35))
    std::printf("  slow: dropped %llu published %zu\n", (unsigned long long)sc.GetFramesDropped(), sf.size());
  CHECK(sc.GetFramesDropped() > 20);
  CHECK(sf.size() < 35);
  // Never queued: latency is at most one frame of waiting in the slot plus processing
  // (4.5 ms to memory + up to ~17 ms waiting + ~29 ms processing), and it does not grow.
  double maxLatency = 0;
  for (const auto& f : sf) maxLatency = std::max(maxLatency, f.latency.value());
  if (!(maxLatency < 0.055)) std::printf("  slow: max latency %f\n", maxLatency);
  CHECK(maxLatency < 0.055);
  if (sf.size() > 4) CHECK(sf.back().latency.value() < sf[1].latency.value() + 0.02);
}

inline void TestSimMoving() {
  orion::OrionVisionSim sim{std::nullopt};
  sim.AddTag(1, WallTag(0, 0.6));
  sim.AddTag(2, WallTag(1, 0.6));
  auto& cam = sim.AddCamera("front", Front(), SimCameraProperties::Perfect().SetFps(50));
  std::vector<SimFrame> frames;
  cam.AddFrameListener([&](const SimFrame& f) { frames.push_back(f); });
  for (int i = 0; i <= 50; ++i) sim.Update(Robot(11.0 + 0.04 * i, 0.3, 0), 1'000'000 + i * 20'000);  // 2 m/s
  CHECK(!frames.empty());
  for (const auto& f : frames) {
    const double expected = 11.0 + 2.0 * (f.captureTime.value() - 1.0);
    NEAR(f.trueRobotPose.X().value(), expected, 1e-9);
    CHECK(f.estimatedRobotPose.has_value());
    if (f.estimatedRobotPose) NEAR(f.estimatedRobotPose->X().value(), expected, 1e-4);
  }
  // Spinning fast blurs the tags away.
  orion::OrionVisionSim spin{std::nullopt};
  spin.AddTag(1, WallTag(0, 0.6));
  auto props = SimCameraProperties::ThriftyCam();
  props.exposureMs = 10;
  auto& sc = spin.AddCamera("front", Front(), props);
  int seen = 0;
  // (from the second robot loop on: the first frame has no pose history to blur against)
  sc.AddFrameListener([&](const SimFrame& f) { if (f.captureTime.value() > 1.03) seen += int(f.tagIds.size()); });
  for (int i = 0; i <= 25; ++i) spin.Update(Robot(13, 0, i * 14.4), 1'000'000 + i * 20'000);  // 720°/s
  if (seen != 0) std::printf("  spinning: %d tags seen\n", seen);
  CHECK(seen == 0);
}

inline void TestSimFlags() {
  orion::OrionVisionSim sim{std::nullopt};
  sim.AddTag(1, WallTag(0, 0.6));
  sim.SetTimeSynced(false);
  auto props = SimCameraProperties::ThriftyCam();
  props.calibrated = false;
  auto& cam = sim.AddCamera("front", Front(), props);
  std::vector<SimFrame> frames;
  cam.AddFrameListener([&](const SimFrame& f) { frames.push_back(f); });
  for (int i = 0; i <= 10; ++i) sim.Update(Robot(13, 0, 0), 1'000'000 + i * 20'000);
  CHECK(!frames.empty());
  if (!frames.empty()) CHECK(!frames[0].packet.TimeSynced() && !frames[0].packet.Calibrated());
  cam.SetEnabled(false);
  const size_t before = frames.size();
  for (int i = 11; i <= 20; ++i) sim.Update(Robot(13, 0, 0), 1'000'000 + i * 20'000);
  CHECK(frames.size() == before);
}

// A real wide-angle calibration: beyond about 60° off axis its polynomial turns around and maps a point back
// into the image. The lens does not see there, so no tag may be found.
inline void TestSimDistortionFold() {
  auto props = SimCameraProperties::Perfect().SetCalibration(1600, 1304, 900, 900, 800, 652, {-0.1, -0.01, 0, 0, 0});
  const auto level = geo::Transform3d{geo::Translation3d{un::meter_t{0}, un::meter_t{0}, un::meter_t{0.6}}, geo::Rotation3d{}};
  int phantom = 0, seen = 0;
  for (int deg = 0; deg <= 85; ++deg) {
    // A tag 2 m away, `deg` to the left of the optical axis, facing the camera.
    const double a = Deg(deg);
    Scene s{Robot(5, 4, 0), {geo::Pose3d{geo::Translation3d{un::meter_t{5 + 2 * std::cos(a)}, un::meter_t{4 + 2 * std::sin(a)}, un::meter_t{0.6}},
                                         geo::Rotation3d{un::radian_t{0}, un::radian_t{0}, un::radian_t{a + kPi}}}}};
    s.in.robotToCamera = Rt::Of(level);
    const auto n = s.Run(props).packet.tags.size();
    if (deg <= 40) seen += int(n);
    if (deg > 60) phantom += int(n);
  }
  CHECK(seen == 41);
  if (phantom) std::printf("  distortion: %d phantom tags beyond 60 deg\n", phantom);
  CHECK(phantom == 0);
}

// The simulated clock synchronises (again): capture times are right from the first synced frame on.
inline void TestSimResync() {
  orion::OrionVisionSim sim{std::nullopt};
  sim.AddTag(1, WallTag(0, 0.6));
  auto& cam = sim.AddCamera("front", Front(), SimCameraProperties::ThriftyCam());
  std::vector<SimFrame> frames;
  cam.AddFrameListener([&](const SimFrame& f) { frames.push_back(f); });
  int i = 0;
  const auto run = [&](bool synced) {
    sim.SetTimeSynced(synced);
    for (const int end = i + 25; i < end; ++i) sim.Update(Robot(13, 0, 0), 1'000'000 + i * 20'000);
  };
  run(false);
  run(true);
  run(false);
  run(true);
  int synced = 0, unsynced = 0;
  for (size_t k = 0; k < frames.size(); ++k) {
    const auto& f = frames[k];
    const double error = f.publishedCaptureTime.value() - f.captureTime.value();
    if (f.packet.TimeSynced()) {
      ++synced;
      NEAR(error, 0.0, 0.001);
    } else {
      ++unsynced;
      if (!synced) CHECK(std::abs(error) > 0.5);   // never synchronised: another time base
    }
    // NetworkTables drops a value older than the topic's newest one.
    if (k) CHECK(f.publishedCaptureTime.value() > frames[k - 1].publishedCaptureTime.value());
  }
  CHECK(synced > 40 && unsynced > 40);
}

// Camera placement is checked before the robot loop runs: the tag size must already count.
inline void TestSimTagSize() {
  orion::OrionVisionSim sim{std::nullopt};
  sim.AddTag(1, WallTag(0, 0.6));
  auto& before = sim.AddCamera("before", Front(), SimCameraProperties::ThriftyCam());
  sim.SetTagSize(un::meter_t{0.02});
  auto& after = sim.AddCamera("after", Front(), SimCameraProperties::ThriftyCam());
  CHECK(before.VisibleTags(Robot(11, 0, 0), sim.GetTags()).empty());
  CHECK(after.VisibleTags(Robot(11, 0, 0), sim.GetTags()).empty());
}

inline void RunOffline() {
  TestSimEncode();
  TestSimProjection();
  TestSimPerfectPose();
  TestSimVisibility();
  TestSimAmbiguity();
  TestSimHeading();
  TestSimConsistency();
  TestSimTiming();
  TestSimMoving();
  TestSimFlags();
  TestSimDistortionFold();
  TestSimResync();
  TestSimTagSize();
}

}  // namespace simtest
