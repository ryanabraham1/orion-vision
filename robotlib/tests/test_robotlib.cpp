// Tests for the C++ robot library against a real in-process ntcore server + client.
#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <algorithm>
#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <filesystem>
#include <fstream>
#include <map>
#include <numbers>
#include <sstream>
#include <string>
#include <thread>
#include <utility>
#include <vector>


#include "orion/Orion.h"

#if ORION_WPILIB_2027
#include <wpi/fields/fields.hpp>
#include <wpi/hal/DriverStationTypes.hpp>
#include <wpi/hal/HAL.h>
#include <wpi/simulation/DriverStationSim.hpp>
#else
#include <frc/simulation/DriverStationSim.h>
#include <hal/HALBase.h>
#endif

using namespace orion;
static int g_failures = 0;
static int g_checks = 0;
#define CHECK(c) \
  do { ++g_checks; if (!(c)) { std::printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #c); ++g_failures; } } while (0)
#define NEAR(a, b, e) CHECK(std::abs((a) - (b)) <= (e))

#include "sim_tests.h"

template <typename T>
static void Put(std::vector<uint8_t>& b, T v) {
  uint8_t t[sizeof(T)];
  std::memcpy(t, &v, sizeof(T));
  b.insert(b.end(), t, t + sizeof(T));
}

// Builds a packet field by field exactly as docs/NT_SCHEMA.md lays it out.
static std::vector<uint8_t> Build(int numTags, uint8_t flags, uint32_t seq, int64_t captureUs,
                                  int16_t cxy = 0, int16_t cxt = 0, int16_t cyt = 0) {
  std::vector<uint8_t> b;
  Put<uint8_t>(b, 1); Put<uint8_t>(b, flags); Put<uint16_t>(b, numTags);
  Put<uint32_t>(b, seq); Put<int64_t>(b, captureUs);
  Put<uint32_t>(b, 9500); Put<uint32_t>(b, 800);
  Put<uint16_t>(b, 1600); Put<uint16_t>(b, 1304);
  Put<float>(b, 59.94f);
  Put<int16_t>(b, cxy); Put<int16_t>(b, cxt); Put<int16_t>(b, cyt); Put<uint16_t>(b, 0);
  CHECK(b.size() == 40);
  Put<double>(b, 1.5); Put<double>(b, 2.5); Put<double>(b, 0.01);
  Put<double>(b, std::cos(0.25)); Put<double>(b, 0); Put<double>(b, 0); Put<double>(b, std::sin(0.25));
  Put<float>(b, 0.31f); Put<float>(b, 0.05f); Put<float>(b, 3.2f); Put<float>(b, 0.012f);
  Put<float>(b, 0.02f); Put<float>(b, 0.03f); Put<float>(b, 0.04f);
  Put<float>(b, 1.6f); Put<float>(b, 2.4f); Put<float>(b, 0.6f);
  Put<uint16_t>(b, numTags); Put<uint16_t>(b, 0);
  CHECK(b.size() == 140);
  for (int t = 0; t < numTags; ++t) {
    size_t start = b.size();
    Put<int16_t>(b, 7 + t); Put<uint8_t>(b, 1); Put<uint8_t>(b, 3);
    Put<float>(b, 88.5f);
    for (int i = 0; i < 8; ++i) Put<float>(b, 100.f + i + t);
    Put<float>(b, 4200.0f); Put<float>(b, 0.1f);
    Put<float>(b, 2.0f); Put<float>(b, -0.5f); Put<float>(b, 0.25f);
    Put<float>(b, 1.0f); Put<float>(b, 0.0f); Put<float>(b, 0.0f); Put<float>(b, 0.0f);
    Put<float>(b, 0.2f);
    Put<float>(b, 2.1f); Put<float>(b, -0.4f); Put<float>(b, 0.3f);
    Put<float>(b, 0.0f); Put<float>(b, 0.0f); Put<float>(b, 0.0f); Put<float>(b, 1.0f);
    Put<float>(b, 1.9f);
    CHECK(b.size() - start == 112);
  }
  return b;
}

static void TestDecode() {
  using P = orion::ObservationPacket;
  uint8_t flags = P::kFlagTimeSynced | P::kFlagPoseValid | P::kFlagMultiTag | P::kFlagCalibrated;
  auto bytes = Build(2, flags, 0xF0000001u, 123456789012LL);
  auto p = P::Decode(bytes);
  CHECK(p.has_value());
  CHECK(p->TimeSynced() && p->PoseValid() && p->MultiTag() && p->Calibrated());
  CHECK(!p->HeadingConstrained());
  CHECK(p->frameSeq == 0xF0000001u);
  CHECK(p->captureTimeUs == 123456789012LL);
  CHECK(p->latencyUs == 9500 && p->exposureUs == 800);
  CHECK(p->imageWidth == 1600 && p->imageHeight == 1304);
  CHECK(p->fps == 59.94f);
  CHECK(p->robotPose[0] == 1.5 && p->robotPose[1] == 2.5 && p->robotPose[6] == std::sin(0.25));
  CHECK(p->reprojErrorPx == 0.31f && p->stdTheta == 0.04f && p->altYaw == 0.6f);
  CHECK(p->numTagsUsed == 2 && p->tags.size() == 2);
  CHECK(p->tags[1].id == 8 && p->tags[1].hamming == 1 && p->tags[1].flags == 3);
  CHECK(p->tags[1].decisionMargin == 88.5f && p->tags[1].corners[7] == 108.0f);
  CHECK(p->tags[0].areaPx == 4200.0f && p->tags[0].best[1] == -0.5f && p->tags[0].best[3] == 1.0f);
  CHECK(p->tags[0].bestReprojErrorPx == 0.2f && p->tags[0].alt[6] == 1.0f);
  CHECK(p->tags[0].altReprojErrorPx == 1.9f);

  // Malformed payloads.
  CHECK(!P::Decode({}));
  std::vector<uint8_t> small(10);
  CHECK(!P::Decode(small));
  auto truncated = bytes; truncated.pop_back();
  CHECK(!P::Decode(truncated));
  auto extra = bytes; extra.push_back(0);
  CHECK(!P::Decode(extra));
  auto wrongVersion = bytes; wrongVersion[0] = 2;
  CHECK(!P::Decode(wrongVersion));
  CHECK(P::Decode(Build(0, 0, 1, 1)).has_value());

  auto o = orion::OrionObservation::From("front", *p, 5);
  NEAR(o.timestamp.value(), 123456.789012, 1e-9);
  NEAR(o.latency.value(), 0.0095, 1e-9);
  NEAR(o.robotPose.X().value(), 1.5, 1e-12);
  NEAR(o.robotPose.Rotation().Z().value(), 0.5, 1e-9);
  NEAR(o.RobotPose2d().Rotation().Radians().value(), 0.5, 1e-9);
  CHECK(o.altRobotPose2d.has_value());
  NEAR(o.altRobotPose2d->Rotation().Radians().value(), 0.6, 1e-6);
  NEAR(o.StdDevs()[1], 0.03, 1e-6);
  CHECK(o.tags[0].id == 7 && o.tags[0].usedInPose && o.tags[0].inFieldLayout);
  NEAR(o.tags[0].cameraToTag->X().value(), 2.0, 1e-6);
  NEAR(o.tags[0].Distance().value(), std::sqrt(4 + 0.25 + 0.0625), 1e-6);
  NEAR(o.tags[0].corners[3].Y().value(), 107.0, 1e-6);
}

// A tag oriond could not solve (no calibration for this mode, a degenerate quad) is sent with a zero translation
// and the identity rotation: robot code must not take that for a tag 0 m away.
static void TestUnsolvedTag() {
  auto bytes = Build(1, orion::ObservationPacket::kFlagTimeSynced, 1, 1000);
  // Per tag: id .. ambiguity = 48 bytes, then camera -> tag (7 floats), its error, the same for the alternative.
  for (int solution = 0; solution < 2; ++solution) {
    const float unsolved[8] = {0, 0, 0, 1, 0, 0, 0, 0};
    std::memcpy(bytes.data() + 140 + 48 + solution * 32, unsolved, sizeof unsolved);
  }
  auto p = orion::ObservationPacket::Decode(bytes);
  CHECK(p.has_value());
  if (!p) return;
  const auto o = orion::OrionObservation::From("front", *p, 0);
  CHECK(o.tags.size() == 1 && o.tags[0].id == 7);
  CHECK(!o.tags[0].cameraToTag && !o.tags[0].altCameraToTag);
  CHECK(std::isnan(o.tags[0].Distance().value()));
}

// Covariance fields (flag bit5 + correlations in the former reserved header bytes).
static void TestCovariance() {
  using P = orion::ObservationPacket;
  const uint8_t base = P::kFlagTimeSynced | P::kFlagPoseValid | P::kFlagCalibrated;
  // Old daemon: flag clear, bytes zero -> decodes exactly as before, diagonal covariance.
  auto old = P::Decode(Build(1, base, 5, 1000));
  CHECK(old.has_value());
  if (old) {
    CHECK(!old->Covariance());
    CHECK(old->corrXY == 0 && old->corrXTheta == 0 && old->corrYTheta == 0);
    auto o = orion::OrionObservation::From("front", *old, 0);
    CHECK(!o.covarianceValid);
    CHECK(o.corrXY == 0 && o.corrXTheta == 0 && o.corrYTheta == 0);
    auto c = o.Covariance();
    NEAR(c(0, 0), 0.02 * 0.02, 1e-9);
    NEAR(c(1, 1), 0.03 * 0.03, 1e-9);
    NEAR(c(2, 2), 0.04 * 0.04, 1e-9);
    CHECK(c(0, 1) == 0 && c(1, 0) == 0 && c(0, 2) == 0 && c(1, 2) == 0);
    NEAR(o.StdDevs()[0], 0.02, 1e-7);
  }
  // New daemon: flag set, correlations x 32767.
  auto pk = P::Decode(Build(1, base | P::kFlagCovariance, 6, 1000, 16384, -32767, 3277));
  CHECK(pk.has_value());
  if (pk) {
    CHECK(pk->Covariance());
    CHECK(pk->corrXY == 16384 && pk->corrXTheta == -32767 && pk->corrYTheta == 3277);
    auto o = orion::OrionObservation::From("front", *pk, 0);
    CHECK(o.covarianceValid);
    NEAR(o.corrXY, 16384 / 32767.0, 1e-12);
    NEAR(o.corrXTheta, -1.0, 1e-12);
    NEAR(o.corrYTheta, 0.1, 1e-4);
    auto c = o.Covariance();
    const double sx = 0.02f, sy = 0.03f, st = 0.04f;
    NEAR(c(0, 0), sx * sx, 1e-12);
    NEAR(c(0, 1), 16384 / 32767.0 * sx * sy, 1e-12);
    NEAR(c(1, 0), c(0, 1), 0);
    NEAR(c(0, 2), -sx * st, 1e-12);
    NEAR(c(2, 1), 3277 / 32767.0 * sy * st, 1e-12);
    // StdDevs() unchanged by the covariance.
    NEAR(o.StdDevs()[2], 0.04, 1e-7);
  }
  // -32768 is clamped to a correlation of -1.
  auto ext = P::Decode(Build(0, base | P::kFlagCovariance, 7, 1000, -32768, 0, 0));
  CHECK(ext.has_value());
  if (ext) CHECK(orion::OrionObservation::From("x", *ext, 0).corrXY == -1.0);
  // Correlations are ignored when the flag is clear (garbage in the formerly reserved bytes).
  auto junk = P::Decode(Build(0, base, 8, 1000, 1000, 2000, 3000));
  CHECK(junk.has_value());
  if (junk) {
    auto o = orion::OrionObservation::From("x", *junk, 0);
    CHECK(!o.covarianceValid && o.corrXY == 0 && o.Covariance()(0, 1) == 0);
  }
}

static void TestTimeServer() {
  orion::OrionTimeServer server{[] { return int64_t{987654321}; }, 0};
  CHECK(server.IsRunning());
  int fd = ::socket(AF_INET, SOCK_DGRAM, 0);
  timeval tv{0, 300000};
  ::setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
  sockaddr_in to{};
  to.sin_family = AF_INET;
  to.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  to.sin_port = htons(server.GetPort());
  uint8_t ping[16] = {'O', 'R', 'T', 'S', 1, 1, 0, 0};
  int64_t clientTime = 42000000123LL;
  std::memcpy(ping + 8, &clientTime, 8);
  ::sendto(fd, ping, 16, 0, reinterpret_cast<sockaddr*>(&to), sizeof(to));
  uint8_t buf[64];
  ssize_t n = ::recv(fd, buf, sizeof(buf), 0);
  CHECK(n == 32);
  CHECK(std::memcmp(buf, "ORTS", 4) == 0 && buf[4] == 1 && buf[5] == 2);
  int64_t echoed, serverTime; uint32_t epoch;
  std::memcpy(&echoed, buf + 8, 8); std::memcpy(&serverTime, buf + 16, 8); std::memcpy(&epoch, buf + 24, 4);
  CHECK(echoed == clientTime && serverTime == 987654321 && epoch == server.GetEpoch());
  // Garbage is ignored: wrong size, wrong magic, wrong type.
  ::sendto(fd, ping, 5, 0, reinterpret_cast<sockaddr*>(&to), sizeof(to));
  uint8_t bad[16]; std::memcpy(bad, ping, 16); bad[0] = 'X';
  ::sendto(fd, bad, 16, 0, reinterpret_cast<sockaddr*>(&to), sizeof(to));
  std::memcpy(bad, ping, 16); bad[5] = 2;
  ::sendto(fd, bad, 16, 0, reinterpret_cast<sockaddr*>(&to), sizeof(to));
  CHECK(::recv(fd, buf, sizeof(buf), 0) < 0);
  CHECK(server.GetPingCount() == 1);
  ::close(fd);
}

// The robot is the NT server; a fake coprocessor connects as a client and publishes packets
// with explicit capture timestamps, exactly as oriond does.
static void TestNetworkTables() {
  using namespace std::chrono_literals;
  auto robot = ntc::NetworkTableInstance::Create();
  auto copro = ntc::NetworkTableInstance::Create();
#if ORION_WPILIB_2027
  robot.StartServer("/tmp/orion-robotlib-test.json", "127.0.0.1", "", 57811);
#else
  robot.StartServer("/tmp/orion-robotlib-test.json", "127.0.0.1", 0, 57811);
#endif
  orion::OrionCamera camera{robot, "front"};
  orion::OrionRobotState state{robot, 0};
  CHECK(state.GetTimeServer() && state.GetTimeServer()->IsRunning());

  #if ORION_WPILIB_2027
  copro.StartClient("orion-test");
#else
  copro.StartClient4("orion-test");
#endif
  copro.SetServer("127.0.0.1", 57811);
  for (int i = 0; i < 200 && !copro.IsConnected(); ++i) std::this_thread::sleep_for(10ms);
  CHECK(copro.IsConnected());

  auto table = copro.GetTable("orion");
  auto pub = table->GetSubTable("front")->GetRawTopic("observation").Publish(
      "orion.obs.v1", {.periodic = 0.005, .sendAll = true, .keepDuplicates = true});
  auto headingSub = table->GetSubTable("robot")->GetDoubleArrayTopic("heading").Subscribe(
      {}, {.pollStorage = 20, .sendAll = true, .keepDuplicates = true});
  auto r2cSub = table->GetSubTable("front")->GetDoubleArrayTopic("robot_to_camera").Subscribe({});
  auto poseSub = table->GetSubTable("robot")->GetDoubleArrayTopic("pose").Subscribe(
      {}, {.pollStorage = 20, .sendAll = true, .keepDuplicates = true});
  std::this_thread::sleep_for(200ms);

  using P = orion::ObservationPacket;
  uint8_t good = P::kFlagTimeSynced | P::kFlagPoseValid | P::kFlagCalibrated;
  // Wait for the client's time sync, then stamp values in the server time base.
  std::this_thread::sleep_for(300ms);
  auto offset = copro.GetServerTimeOffset();
  if (offset) offset = orion::MicrosFromNt(*offset);
  CHECK(offset.has_value());
  int64_t base = orion::NowMicros() + offset.value_or(0) - 20000;  // "captured" 20 ms ago, server time
  // seq 1,2 good; 3 unsynced; 4 no pose; 7 good (two frames dropped); identical payload twice.
  struct { uint32_t seq; uint8_t flags; int tags; } frames[] = {
      {1, good, 1}, {2, good, 2}, {3, uint8_t(good & ~P::kFlagTimeSynced), 1},
      {4, P::kFlagTimeSynced, 0}, {7, good, 1}};
  int i = 0;
  for (auto& f : frames) {
    int64_t t = base + 1000 * i++;
    pub.Set(Build(f.tags, f.flags, f.seq, t), orion::NtFromMicros(t - offset.value_or(0)));  // Set() takes local time
    copro.Flush();
  }
  std::vector<uint8_t> junk(33, 1);
  pub.Set(junk);
  copro.Flush();
  std::this_thread::sleep_for(300ms);

  auto obs = camera.ReadObservations();
  CHECK(obs.size() == 3);
  if (obs.size() == 3) {
    CHECK(obs[0].frameSeq == 1 && obs[1].frameSeq == 2 && obs[2].frameSeq == 7);
    CHECK(obs[1].tags.size() == 2);
    // The test client's own NT offset estimate is re-measured between reading it and sending,
    // so allow for that jitter (worse on a loaded machine). End-to-end timestamp accuracy is
    // measured in daemon/tests/robot_e2e.
    NEAR(obs[0].timestamp.value(), base * 1e-6, 2e-4);
    // The NT timestamp the robot sees must equal the capture time (server time base).
    NEAR(obs[0].robotPose.Y().value(), 2.5, 1e-12);
  }
  CHECK(camera.GetDroppedFrames() == 2);
  CHECK(camera.GetMalformedPackets() == 1);
  CHECK(camera.GetLatest().has_value() && camera.GetLatest()->frameSeq == 7);
  CHECK(camera.ReadObservations().empty());

  // Robot → coprocessor topics.
  state.SetHeading(geo::Rotation2d{un::radian_t{1.25}}, un::radians_per_second_t{0.5});
  state.SetHeading(geo::Rotation2d{un::radian_t{1.26}}, un::radians_per_second_t{0.5});
  camera.SetRobotToCamera(geo::Transform3d{
      geo::Translation3d{un::meter_t{0.3}, un::meter_t{0.1}, un::meter_t{0.5}},
      geo::Rotation3d{un::radian_t{0}, un::radian_t{-0.3}, un::radian_t{0}}});
  robot.Flush();
  std::this_thread::sleep_for(300ms);
  auto headings = headingSub.ReadQueue();
  CHECK(headings.size() == 2);
  if (headings.size() == 2) {
    NEAR(headings[1].value[0], 1.26, 1e-12);
    NEAR(headings[1].value[1], 0.5, 1e-12);
    CHECK(headings[1].serverTime > headings[0].serverTime);
  }
  // Robot pose: {x, y, yaw, vx, vy, omega}, one value per call, explicit timestamps kept.
  state.SetPose(geo::Pose2d{un::meter_t{3.0}, un::meter_t{4.0}, geo::Rotation2d{un::radian_t{0.7}}},
                ChassisSpeeds{un::meters_per_second_t{1.5}, un::meters_per_second_t{-0.5},
                              un::radians_per_second_t{2.0}});
  state.SetPose(geo::Pose2d{un::meter_t{3.1}, un::meter_t{4.1}, geo::Rotation2d{un::radian_t{0.8}}});
  const int64_t poseTime = orion::NowMicros() + 2000;  // must not be older than the previous sample
  state.SetPose(geo::Pose2d{un::meter_t{3.2}, un::meter_t{4.2}, geo::Rotation2d{un::radian_t{0.9}}},
                ChassisSpeeds{un::meters_per_second_t{0.25}, un::meters_per_second_t{0},
                              un::radians_per_second_t{-1.0}},
                poseTime);
  std::this_thread::sleep_for(300ms);
  auto poses = poseSub.ReadQueue();
  CHECK(poses.size() == 3);
  if (poses.size() == 3) {
    CHECK(poses[0].value.size() == 6 && poses[1].value.size() == 6 && poses[2].value.size() == 6);
    if (poses[0].value.size() == 6) {
      NEAR(poses[0].value[0], 3.0, 1e-12);
      NEAR(poses[0].value[1], 4.0, 1e-12);
      NEAR(poses[0].value[2], 0.7, 1e-12);
      NEAR(poses[0].value[3], 1.5, 1e-12);
      NEAR(poses[0].value[4], -0.5, 1e-12);
      NEAR(poses[0].value[5], 2.0, 1e-12);
    }
    if (poses[1].value.size() == 6) {
      NEAR(poses[1].value[2], 0.8, 1e-12);
      CHECK(poses[1].value[3] == 0 && poses[1].value[4] == 0 && poses[1].value[5] == 0);
    }
    if (poses[2].value.size() == 6) {
      NEAR(poses[2].value[3], 0.25, 1e-12);
      NEAR(poses[2].value[5], -1.0, 1e-12);
    }
    // The explicit timestamp is carried through.
    CHECK(poses[2].time >= poses[1].time + orion::NtFromMicros(1500));
  }
  auto r2c = r2cSub.Get();
  CHECK(r2c.size() == 7);
  if (r2c.size() == 7) { NEAR(r2c[0], 0.3, 1e-12); NEAR(r2c[2], 0.5, 1e-12); }

  ntc::NetworkTableInstance::Destroy(copro);
  ntc::NetworkTableInstance::Destroy(robot);
}

// docs/NT_SCHEMA.md /orion/robot/match: "<year><event>_<type><number>", "" outside a match.
static void TestMatchLabel() {
  using T = ds::MatchType;
  CHECK(OrionRobotState::MatchLabel(2027, "CASJ", T::kQualification, 42) == "2027casj_qm42");
  CHECK(OrionRobotState::MatchLabel(2026, "casj", T::kPractice, 3) == "2026casj_p3");
  CHECK(OrionRobotState::MatchLabel(2026, "CASJ", T::kElimination, 13) == "2026casj_e13");
  CHECK(OrionRobotState::MatchLabel(2026, "CASJ", T::kNone, 5).empty());
  CHECK(OrionRobotState::MatchLabel(2026, "CASJ", T::kQualification, 0).empty());
  CHECK(OrionRobotState::MatchLabel(2026, "CASJ", T::kQualification, -1).empty());
  CHECK(OrionRobotState::MatchLabel(0, "CASJ", T::kQualification, 7) == "casj_qm7");  // clock unset
  CHECK(OrionRobotState::MatchLabel(2026, "", T::kQualification, 7) == "qm7");
  // Only [a-z0-9] of the event name: the label is a file-name component on the coprocessor.
  CHECK(OrionRobotState::MatchLabel(2026, " Ca-SJ/.. ", T::kQualification, 7) == "2026casj_qm7");
}

// UpdateFromDriverStation() against the real WPILib DriverStation, driven by the simulation HAL.
static void TestDriverStation() {
#if ORION_WPILIB_2027
  namespace sim = ::wpi::sim;
  using Station = ::wpi::hal::AllianceStationID;
  const auto kRed2 = Station::RED_2, kBlue1 = Station::BLUE_1, kUnknown = Station::UNKNOWN;
  const auto kQual = ::wpi::MatchType::QUALIFICATION, kElim = ::wpi::MatchType::ELIMINATION,
             kNoMatch = ::wpi::MatchType::NONE;
#else
  namespace sim = ::frc::sim;
  const auto kRed2 = HAL_AllianceStationID_kRed2, kBlue1 = HAL_AllianceStationID_kBlue1,
             kUnknown = HAL_AllianceStationID_kUnknown;
  const auto kQual = ::frc::DriverStation::kQualification,
             kElim = ::frc::DriverStation::kElimination, kNoMatch = ::frc::DriverStation::kNone;
#endif
#if ORION_WPILIB_2027
  CHECK(HAL_Initialize());
#else
  CHECK(HAL_Initialize(500, 0));
#endif
  auto inst = ntc::NetworkTableInstance::Create();
  OrionRobotState state{inst, -1};
  auto robot = inst.GetTable("orion")->GetSubTable("robot");
  auto enabled = robot->GetBooleanTopic("enabled").Subscribe(true);
  auto fms = robot->GetBooleanTopic("fms_attached").Subscribe(true);
  auto alliance = robot->GetStringTopic("alliance").Subscribe("?");
  auto match = robot->GetStringTopic("match").Subscribe("?");
  const std::string year =
      std::to_string(int(std::chrono::year_month_day{
          std::chrono::floor<std::chrono::days>(std::chrono::system_clock::now())}.year()));

  // In a qualification match on the field.
  sim::DriverStationSim::SetDsAttached(true);
  sim::DriverStationSim::SetEnabled(true);
  sim::DriverStationSim::SetFmsAttached(true);
  sim::DriverStationSim::SetAllianceStationId(kRed2);
  sim::DriverStationSim::SetEventName("CASJ");
  sim::DriverStationSim::SetMatchType(kQual);
  sim::DriverStationSim::SetMatchNumber(42);
  sim::DriverStationSim::NotifyNewData();
  state.UpdateFromDriverStation();
  CHECK(enabled.Get() && fms.Get());
  CHECK(alliance.Get() == "red");
  CHECK(match.Get() == year + "casj_qm42");

  // Unchanged DS state: same values. A manual SetMatch() is replaced on the next update.
  state.UpdateFromDriverStation();
  CHECK(match.Get() == year + "casj_qm42" && alliance.Get() == "red");
  state.SetMatch("manual");
  state.SetAlliance("blue");
  CHECK(match.Get() == "manual" && alliance.Get() == "blue");
  state.UpdateFromDriverStation();
  CHECK(match.Get() == year + "casj_qm42" && alliance.Get() == "red");

  // Next match: playoffs, blue alliance, disabled between matches.
  sim::DriverStationSim::SetEnabled(false);
  sim::DriverStationSim::SetAllianceStationId(kBlue1);
  sim::DriverStationSim::SetMatchType(kElim);
  sim::DriverStationSim::SetMatchNumber(5);
  sim::DriverStationSim::NotifyNewData();
  state.UpdateFromDriverStation();
  CHECK(!enabled.Get() && fms.Get());
  CHECK(alliance.Get() == "blue");
  CHECK(match.Get() == year + "casj_e5");

  // Off the field: no match, alliance unknown.
  sim::DriverStationSim::SetFmsAttached(false);
  sim::DriverStationSim::SetAllianceStationId(kUnknown);
  sim::DriverStationSim::SetEventName("");
  sim::DriverStationSim::SetMatchType(kNoMatch);
  sim::DriverStationSim::SetMatchNumber(0);
  sim::DriverStationSim::NotifyNewData();
  state.UpdateFromDriverStation();
  CHECK(!enabled.Get() && !fms.Get());
  CHECK(alliance.Get().empty());
  CHECK(match.Get().empty());

  ntc::NetworkTableInstance::Destroy(inst);
}

// ---------------------------------------------------------------------------------------------
// Object detection: orion.objects.v1, the 3D solve, the tracker.
// ---------------------------------------------------------------------------------------------

// Just enough JSON to read docs/testdata/objects_v1_golden.json (no JSON library in this build).
struct Json {
  enum Kind { kNull, kBool, kNumber, kString, kArray, kObject } kind = kNull;
  double number = 0;
  bool boolean = false;
  std::string string;
  std::vector<Json> array;
  std::vector<std::string> keys;  // of an object; `array` holds the values in the same order

  bool IsNull() const { return kind == kNull; }
  size_t Size() const { return array.size(); }
  const Json& operator[](int i) const { return array.at(static_cast<size_t>(i)); }
  const Json& operator[](const char* key) const {
    static const Json none;
    for (size_t i = 0; i < keys.size(); ++i) {
      if (keys[i] == key) return array[i];
    }
    return none;
  }

  static Json Parse(const std::string& text, bool* ok) {
    const char* p = text.c_str();
    *ok = true;
    Json v = Value(p, ok);
    Space(p);
    if (*p != 0) *ok = false;
    return v;
  }

 private:
  static void Space(const char*& p) {
    while (*p == ' ' || *p == '\n' || *p == '\r' || *p == '\t') ++p;
  }
  static std::string String(const char*& p, bool* ok) {
    std::string out;
    ++p;  // opening quote
    while (*p && *p != '"') {
      if (*p == '\\' && p[1]) {
        ++p;
        out += *p == 'n' ? '\n' : *p == 't' ? '\t' : *p;  // enough for this file
      } else {
        out += *p;
      }
      ++p;
    }
    if (*p == '"') ++p; else *ok = false;
    return out;
  }
  static Json Value(const char*& p, bool* ok) {
    Json v;
    Space(p);
    if (*p == '{') {
      v.kind = kObject;
      ++p;
      Space(p);
      while (*ok && *p != '}') {
        Space(p);
        if (*p != '"') { *ok = false; break; }
        std::string key = String(p, ok);
        Space(p);
        if (*p != ':') { *ok = false; break; }
        ++p;
        v.keys.push_back(std::move(key));
        v.array.push_back(Value(p, ok));
        Space(p);
        if (*p == ',') ++p; else if (*p != '}') *ok = false;
      }
      if (*p == '}') ++p;
    } else if (*p == '[') {
      v.kind = kArray;
      ++p;
      Space(p);
      while (*ok && *p != ']') {
        v.array.push_back(Value(p, ok));
        Space(p);
        if (*p == ',') ++p; else if (*p != ']') *ok = false;
      }
      if (*p == ']') ++p;
    } else if (*p == '"') {
      v.kind = kString;
      v.string = String(p, ok);
    } else if (std::strncmp(p, "null", 4) == 0) {
      p += 4;
    } else if (std::strncmp(p, "true", 4) == 0) {
      v.kind = kBool; v.boolean = true; p += 4;
    } else if (std::strncmp(p, "false", 5) == 0) {
      v.kind = kBool; p += 5;
    } else {
      char* end = nullptr;
      v.kind = kNumber;
      v.number = std::strtod(p, &end);
      if (end == p) *ok = false;
      p = end;
    }
    return v;
  }
};

static std::string g_repoRoot;

static Json LoadGolden() {
  const std::string path = g_repoRoot + "/docs/testdata/objects_v1_golden.json";
  std::ifstream in{path};
  std::stringstream text;
  text << in.rdbuf();
  bool ok = false;
  Json j = Json::Parse(text.str(), &ok);
  if (!in || !ok || j["cases"].Size() == 0) {
    std::printf("FAIL cannot read %s\n", path.c_str());
    ++g_failures;
    return {};
  }
  return j;
}

static std::vector<uint8_t> FromHex(const std::string& hex) {
  std::vector<uint8_t> out;
  for (size_t i = 0; i + 1 < hex.size(); i += 2) {
    out.push_back(static_cast<uint8_t>(std::stoi(hex.substr(i, 2), nullptr, 16)));
  }
  return out;
}

static std::optional<un::meter_t> OptMeters(const Json& v) {
  return v.IsNull() ? std::nullopt : std::optional<un::meter_t>{un::meter_t{v.number}};
}

static SolveMode ModeOf(const std::string& name) {
  if (name == "ground") return SolveMode::kGround;
  if (name == "size") return SolveMode::kSize;
  if (name == "off") return SolveMode::kOff;
  CHECK(name == "auto");
  return SolveMode::kAuto;
}

// value == expected within 1e-4, where a JSON null means "not valid" (NaN).
static bool Matches(double value, const Json& expected, double tol = 1e-4) {
  if (expected.IsNull()) return std::isnan(value);
  return std::abs(value - expected.number) <= tol;
}

// Every case of the golden file: the packet decodes to the stated header and objects, and a
// re-solve with the case's geometry and mode reproduces the reference implementation.
static void TestObjectsGolden() {
  using P = orion::ObjectsPacket;
  const Json golden = LoadGolden();
  const std::vector<std::string> classes = {"fuel"};
  int cases = 0, objects = 0, positions = 0;
  for (const Json& c : golden["cases"].array) {
    ++cases;
    const std::string name = c["name"].string;
    const std::vector<uint8_t> bytes = FromHex(c["packetHex"].string);
    auto p = P::Decode(bytes);
    CHECK(p.has_value());
    if (!p) continue;
    const Json& h = c["header"];
    CHECK(p->flags == h["flags"].number);
    CHECK(p->frameSeq == h["frameSeq"].number);
    CHECK(p->captureTimeUs == static_cast<int64_t>(h["captureTimeUs"].number));
    CHECK(p->latencyUs == h["latencyUs"].number && p->inferenceUs == h["inferenceUs"].number);
    CHECK(p->imageWidth == h["imageWidth"].number && p->imageHeight == h["imageHeight"].number);
    CHECK(p->fps == static_cast<float>(h["fps"].number));
    CHECK(p->focalPx == static_cast<float>(h["focalPx"].number));
    for (int i = 0; i < 7; ++i) {
      CHECK(p->robotToCamera[i] == static_cast<float>(h["r2c"][i].number));
    }
    CHECK(p->modelHash == h["modelHash"].number);
    CHECK(p->objects.size() == c["objects"].Size());
    if (p->objects.size() != c["objects"].Size()) continue;

    auto frame = orion::OrionObjectFrame::From("intake", *p, 5, classes);
    CHECK(frame.camera == "intake");
    NEAR(frame.timestamp.value(), h["captureTimeUs"].number * 1e-6, 1e-9);
    NEAR(frame.latency.value(), 0.03125, 1e-12);
    NEAR(frame.inferenceTime.value(), 0.0184, 1e-12);
    CHECK(frame.frameSeq == h["frameSeq"].number && frame.modelHash == h["modelHash"].number);
    CHECK(frame.timeSynced == p->TimeSynced() && frame.calibrated == p->Calibrated());
    CHECK(frame.calibrated == (name != "not_calibrated"));
    CHECK(frame.imageWidth == 1600 && frame.imageHeight == 1304);
    NEAR(frame.fps, 58.5, 1e-6);
    NEAR(frame.focalPx, h["focalPx"].number, 1e-6);
    NEAR(frame.robotToCamera.X().value(), h["r2c"][0].number, 1e-9);
    NEAR(frame.robotToCamera.Z().value(), h["r2c"][2].number, 1e-9);
    NEAR(frame.robotToCamera.Rotation().GetQuaternion().W(), h["r2c"][3].number, 1e-6);
    NEAR(frame.robotToCamera.Rotation().GetQuaternion().Z(), h["r2c"][6].number, 1e-6);
    CHECK(frame.HasObjects() == !frame.objects.empty());
    CHECK((frame.Best() == nullptr) == frame.objects.empty());

    const SolveMode mode = ModeOf(c["solve"].string);
    for (size_t i = 0; i < frame.objects.size(); ++i) {
      ++objects;
      const Json& e = c["objects"][i];
      const orion::PacketObject& po = p->objects[i];
      const orion::OrionObject& o = frame.objects[i];
      // Per-object fields.
      CHECK(o.classId == e["classId"].number && o.label == "fuel");
      CHECK(o.trackId == e["trackId"].number && o.ageFrames == e["ageFrames"].number);
      CHECK(po.confidence == static_cast<float>(e["confidence"].number));
      NEAR(o.confidence, e["confidence"].number, 1e-9);
      CHECK(po.x1 == static_cast<float>(e["box"][0].number));
      CHECK(po.y1 == static_cast<float>(e["box"][1].number));
      CHECK(po.x2 == static_cast<float>(e["box"][2].number));
      CHECK(po.y2 == static_cast<float>(e["box"][3].number));
      NEAR(o.Center().X().value(), (e["box"][0].number + e["box"][2].number) / 2, 1e-9);
      NEAR(o.AreaPx(), (o.x2 - o.x1) * (o.y2 - o.y1), 1e-9);
      // Fields that are not valid are NaN on the wire, and stay NaN.
      const int flags = static_cast<int>(e["flags"].number);
      CHECK(po.flags == flags);  // what oriond published == what the reference re-solves
      CHECK(std::isnan(po.ncx) == !(flags & P::kObjectFlagBearingValid));
      CHECK(std::isnan(po.ny2) == !(flags & P::kObjectFlagBearingValid));
      CHECK(std::isnan(po.rx) == !(flags & P::kObjectFlagPositionValid));
      CHECK(std::isnan(po.rangeStdM) == !(flags & P::kObjectFlagPositionValid));
      CHECK(o.BearingValid() == bool(flags & P::kObjectFlagBearingValid));
      CHECK(o.PositionValid() == bool(flags & P::kObjectFlagPositionValid));
      CHECK(o.Clipped() == bool(flags & P::kObjectFlagClipped));
      CHECK(o.UsedGroundPlane() == bool(flags & P::kObjectFlagGround));
      CHECK(o.UsedSize() == bool(flags & P::kObjectFlagSize));
      CHECK(o.FloorContact() == bool(flags & P::kObjectFlagFloorContact));
      // The published values (float32, solved by "oriond" from the exact inputs).
      CHECK(Matches(o.Yaw().value(), e["yawRad"], 1e-6));
      CHECK(Matches(o.Elevation().value(), e["elevationRad"], 1e-6));
      CHECK(std::isnan(o.AngularWidth().value()) == !o.BearingValid());
      CHECK(std::isnan(o.AngularHeight().value()) == !o.BearingValid());
      if (o.PositionValid()) {
        ++positions;
        NEAR(o.robotToObject.X().value(), e["robot"][0].number, 1e-3);
        NEAR(o.robotToObject.Y().value(), e["robot"][1].number, 1e-3);
        NEAR(o.robotToObject.Z().value(), e["robot"][2].number, 1e-3);
        NEAR(o.rangeStd.value(), e["rangeStdM"].number, 1e-3);
        NEAR(o.Distance().value(), e["distanceM"].number, 1e-3);
      } else {
        CHECK(std::isnan(o.robotToObject.X().value()) && std::isnan(o.rangeStd.value()));
        CHECK(std::isnan(o.Distance().value()));
      }

      // Re-solve from the packet with the case's geometry and mode.
      orion::ObjectGeometry g{OptMeters(e["geometry"]["widthM"]), OptMeters(e["geometry"]["heightM"]),
                              OptMeters(e["geometry"]["centerHeightM"])};
      const auto r = orion::OrionObjectSolver::Solve(o.SolverBox(), o.camera, g, mode);
      CHECK(r.flags == flags);
      CHECK(Matches(r.yaw, e["yawRad"]) && Matches(r.elevation, e["elevationRad"]));
      const bool hasPosition = !e["robot"].IsNull();
      CHECK(r.PositionValid() == hasPosition);
      for (int k = 0; k < 3; ++k) {
        CHECK(hasPosition ? Matches(r.position[k], e["robot"][k]) : std::isnan(r.position[k]));
      }
      CHECK(Matches(r.rangeStd, e["rangeStdM"]) && Matches(r.distance, e["distanceM"]));
      // The same through the object.
      const auto s = o.Solve(g, mode);
      CHECK(s.has_value() == hasPosition);
      if (s && hasPosition) {
        NEAR(s->robotToObject.X().value(), e["robot"][0].number, 1e-4);
        NEAR(s->robotToObject.Y().value(), e["robot"][1].number, 1e-4);
        NEAR(s->robotToObject.Z().value(), e["robot"][2].number, 1e-4);
        NEAR(s->rangeStd.value(), e["rangeStdM"].number, 1e-4);
        NEAR(s->distance.value(), e["distanceM"].number, 1e-4);
        CHECK(s->usedGroundPlane == bool(flags & P::kObjectFlagGround));
        CHECK(s->usedSize == bool(flags & P::kObjectFlagSize));
        CHECK(s->floorContact == bool(flags & P::kObjectFlagFloorContact));
        // The frame's Transform3d (quaternion normalized by WPILib) gives the same answer.
        const auto s2 = o.Solve(g, mode, frame.robotToCamera);
        CHECK(s2.has_value());
        if (s2) NEAR(s2->robotToObject.Distance(s->robotToObject).value(), 0, 1e-6);
      }
      // SolveMode::kOff never gives a position.
      CHECK(!o.Solve(g, SolveMode::kOff).has_value());
    }
  }
  CHECK(cases == 9 && objects == 12 && positions >= 9);

  // fieldTransform: field = robotPose ∘ position.
  const Json& ft = golden["fieldTransform"];
  if (!ft.IsNull()) {
    const geo::Pose2d pose{un::meter_t{ft["robotPose"][0].number}, un::meter_t{ft["robotPose"][1].number},
                           geo::Rotation2d{un::degree_t{ft["robotPose"][2].number}}};
    orion::OrionObject o;
    o.flags = P::kObjectFlagPositionValid;
    o.robotToObject = geo::Translation3d{un::meter_t{ft["robot"][0].number}, un::meter_t{ft["robot"][1].number},
                                         un::meter_t{ft["robot"][2].number}};
    const auto f2 = o.FieldPosition(pose);
    const auto f3 = o.FieldPosition(geo::Pose3d{pose});
    const double f[3] = {ft["field"][0].number, ft["field"][1].number, ft["field"][2].number};
    NEAR(f2.X().value(), f[0], 1e-9); NEAR(f2.Y().value(), f[1], 1e-9); NEAR(f2.Z().value(), f[2], 1e-9);
    NEAR(f3.X().value(), f[0], 1e-9); NEAR(f3.Y().value(), f[1], 1e-9); NEAR(f3.Z().value(), f[2], 1e-9);
    orion::OrionObjectFrame frame;
    frame.timestamp = un::second_t{12.5};
    frame.objects = {orion::OrionObject{}, o};  // the first has no position
    CHECK(frame.FieldPositions(pose).size() == 1);
    double asked = 0;
    auto viaLookup = frame.FieldPositions([&](un::second_t t) {
      asked = t.value();
      return std::optional<geo::Pose2d>{pose};
    });
    CHECK(asked == 12.5 && viaLookup.size() == 1);
    if (viaLookup.size() == 1) NEAR(viaLookup[0].X().value(), f[0], 1e-9);
    CHECK(frame.FieldPositions([](un::second_t) { return std::optional<geo::Pose2d>{}; }).empty());
  } else {
    CHECK(false);
  }
}

// Builds an objects packet field by field exactly as docs/NT_SCHEMA.md lays it out.
static std::vector<uint8_t> BuildObjects(int numObjects, uint8_t flags, uint32_t seq, int64_t captureUs) {
  const float nan = std::nanf("");
  std::vector<uint8_t> b;
  Put<uint8_t>(b, 1); Put<uint8_t>(b, flags); Put<uint16_t>(b, numObjects);
  Put<uint32_t>(b, seq); Put<int64_t>(b, captureUs);
  Put<uint32_t>(b, 4000000000u); Put<uint32_t>(b, 3000000000u);
  Put<uint16_t>(b, 65535); Put<uint16_t>(b, 40000);
  Put<float>(b, 29.5f); Put<float>(b, 900.0f);
  Put<float>(b, 0.25f); Put<float>(b, -0.125f); Put<float>(b, 0.75f);
  Put<float>(b, 1.0f); Put<float>(b, 0.0f); Put<float>(b, 0.0f); Put<float>(b, 0.0f);
  Put<uint32_t>(b, 0xDEADBEEFu); Put<uint32_t>(b, 0);
  CHECK(b.size() == 72);
  for (int i = 0; i < numObjects; ++i) {
    size_t start = b.size();
    const bool valid = i % 2 == 0;
    Put<uint16_t>(b, i == 0 ? 65535 : i); Put<uint8_t>(b, valid ? 0x1B : 0x04); Put<uint8_t>(b, 0);
    Put<uint32_t>(b, 0xF0000000u + i); Put<float>(b, 0.5f);
    Put<float>(b, 10.0f); Put<float>(b, 20.0f); Put<float>(b, 110.0f); Put<float>(b, 220.0f);
    for (float n : {0.1f, -0.2f, 0.05f, -0.3f, 0.15f, -0.1f}) Put<float>(b, valid ? n : nan);
    Put<float>(b, valid ? 2.0f : nan); Put<float>(b, valid ? -0.5f : nan); Put<float>(b, valid ? 0.25f : nan);
    Put<float>(b, valid ? 0.125f : nan);
    Put<uint16_t>(b, 65535); Put<uint16_t>(b, 0);
    CHECK(b.size() - start == 72);
  }
  return b;
}

static void TestObjectsDecode() {
  using P = orion::ObjectsPacket;
  auto bytes = BuildObjects(3, P::kFlagTimeSynced | P::kFlagCalibrated, 0xF0000001u, -5);
  auto p = P::Decode(bytes);
  CHECK(p.has_value());
  if (p) {
    CHECK(p->TimeSynced() && p->Calibrated());
    CHECK(p->frameSeq == 0xF0000001u && p->captureTimeUs == -5);
    CHECK(p->latencyUs == 4000000000u && p->inferenceUs == 3000000000u);
    CHECK(p->imageWidth == 65535 && p->imageHeight == 40000);
    CHECK(p->fps == 29.5f && p->focalPx == 900.0f);
    CHECK(p->robotToCamera[0] == 0.25f && p->robotToCamera[1] == -0.125f && p->robotToCamera[3] == 1.0f);
    CHECK(p->modelHash == 0xDEADBEEFu && p->objects.size() == 3);
    CHECK(p->objects[0].classId == 65535 && p->objects[1].classId == 1);
    CHECK(p->objects[0].flags == 0x1B && p->objects[1].flags == 0x04);
    CHECK(p->objects[2].trackId == 0xF0000002u && p->objects[2].ageFrames == 65535);
    CHECK(p->objects[0].x1 == 10.0f && p->objects[0].y2 == 220.0f);
    CHECK(p->objects[0].ncx == 0.1f && p->objects[0].ny2 == -0.1f);
    CHECK(p->objects[0].rx == 2.0f && p->objects[0].rz == 0.25f && p->objects[0].rangeStdM == 0.125f);
    CHECK(std::isnan(p->objects[1].ncx) && std::isnan(p->objects[1].rx) && std::isnan(p->objects[1].rangeStdM));
    // Labels: from the class list when it covers the id, "class N" otherwise.
    const std::vector<std::string> classes = {"fuel", "note"};
    auto f = orion::OrionObjectFrame::From("intake", *p, 0, classes);
    CHECK(f.objects[0].label == "class 65535" && f.objects[1].label == "note");
    CHECK(f.objects[2].label == "class 2");
    CHECK(f.Best() == &f.objects[0] && f.Best(1) == &f.objects[1] && f.Best("note") == &f.objects[1]);
    CHECK(f.Best(7) == nullptr && f.Best("fuel") == nullptr);
    CHECK(f.ObjectsOfClass(1).size() == 1 && f.ObjectsOfClass("note").size() == 1);
    CHECK(f.ObjectsOfClass("class 2").size() == 1 && f.ObjectsOfClass(9).empty());
    CHECK(f.objects[1].Clipped() && !f.objects[1].BearingValid() && std::isnan(f.objects[1].Yaw().value()));
    const double ncx = 0.1f, ncy = -0.2f;  // as decoded: float32 widened to double
    NEAR(f.objects[0].Yaw().value(), std::atan2(-ncx, 1.0), 1e-12);
    NEAR(f.objects[0].Elevation().value(), std::atan2(-ncy, std::sqrt(1.0 + ncx * ncx)), 1e-12);
    // A zero capture time falls back to the NetworkTables timestamp, as for observations.
    auto zero = P::Decode(BuildObjects(0, 0, 1, 0));
    CHECK(zero.has_value());
    if (zero) NEAR(orion::OrionObjectFrame::From("intake", *zero, 2500000, {}).timestamp.value(), 2.5, 1e-12);
  }

  // Malformed payloads: any other length or version is rejected.
  CHECK(!P::Decode({}));
  std::vector<uint8_t> small(71);
  small[0] = 1;
  CHECK(!P::Decode(small));
  auto truncated = bytes; truncated.pop_back();
  CHECK(!P::Decode(truncated));
  auto extra = bytes; extra.push_back(0);
  CHECK(!P::Decode(extra));
  auto oneShort = bytes; oneShort.resize(bytes.size() - 72);  // num_objects says 3, 2 present
  CHECK(!P::Decode(oneShort));
  auto wrongVersion = bytes; wrongVersion[0] = 2;
  CHECK(!P::Decode(wrongVersion));
  auto versionZero = bytes; versionZero[0] = 0;
  CHECK(!P::Decode(versionZero));
  CHECK(!P::Decode(Build(0, 0, 1, 1)));  // an observation packet is not an objects packet
  CHECK(P::Decode(BuildObjects(0, 0, 1, 1)).has_value());
  CHECK(P::Decode(BuildObjects(64, 0, 1, 1)).has_value());
}

// Solve() beyond the golden vectors: the overload with another mounting, and the limits.
static void TestObjectsSolve() {
  using S = orion::OrionObjectSolver;
  using P = orion::ObjectsPacket;
  const geo::Transform3d mount{
      geo::Translation3d{un::meter_t{0.3}, un::meter_t{0.0}, un::meter_t{0.5}},
      geo::Rotation3d{un::radian_t{0}, un::degree_t{20}, un::radian_t{0}}};  // pitched 20° down
  const S::Camera cam = S::Camera::From(1000.0, 1280, 800, mount);
  // An object straight ahead on the optical axis: the ray meets z = 0.1 at 0.4 / sin(20°).
  orion::OrionObject o;
  o.flags = P::kObjectFlagBearingValid;
  o.x1 = 600; o.x2 = 680; o.y1 = 360; o.y2 = 440;
  o.nx1 = -0.04; o.nx2 = 0.04; o.ny1 = -0.04; o.ny2 = 0.04;
  o.camera = cam;
  const double range = 0.4 / std::sin(20 * S::kDeg);
  auto g = o.Solve(orion::ObjectGeometry::AtHeight(un::meter_t{0.1}));
  CHECK(g.has_value());
  if (g) {
    NEAR(g->distance.value(), range, 1e-9);
    NEAR(g->robotToObject.X().value(), 0.3 + range * std::cos(20 * S::kDeg), 1e-9);
    NEAR(g->robotToObject.Y().value(), 0.0, 1e-9);
    NEAR(g->robotToObject.Z().value(), 0.1, 1e-9);
    CHECK(g->usedGroundPlane && !g->usedSize && !g->floorContact);
    const double thH = 2 * std::atan(0.04);
    const double sigPhi = std::sqrt(std::pow(std::max(1.5 / 1000.0, 0.03 * thH), 2) + std::pow(0.5 * S::kDeg, 2));
    NEAR(g->rangeStd.value(), range * std::cos(20 * S::kDeg) / std::sin(20 * S::kDeg) * sigPhi, 1e-9);
  }
  // The same box with the camera moved 0.5 m forward and 0.4 m up: twice the range.
  const geo::Transform3d higher{
      geo::Translation3d{un::meter_t{0.8}, un::meter_t{0.0}, un::meter_t{0.9}}, mount.Rotation()};
  auto g2 = o.Solve(orion::ObjectGeometry::AtHeight(un::meter_t{0.1}), SolveMode::kAuto, higher);
  CHECK(g2.has_value());
  if (g2) {
    NEAR(g2->distance.value(), 2 * range, 1e-9);
    NEAR(g2->robotToObject.X().value(), 0.8 + 2 * range * std::cos(20 * S::kDeg), 1e-9);
  }
  // Known size: a 0.2 m ball spanning 2·atan(0.04) is 0.2 / 0.08 = 2.5 m away, wherever it is.
  auto s = o.Solve(orion::ObjectGeometry::Sphere(un::meter_t{0.2}), SolveMode::kSize);
  CHECK(s.has_value());
  if (s) {
    NEAR(s->distance.value(), 2.5, 1e-9);
    NEAR(s->rangeStd.value(), 2.5 * 0.06, 1e-9);  // 2 / (1000 · 0.08) = 0.025 < 0.06
    CHECK(s->usedSize && !s->usedGroundPlane);
  }
  // Sphere(d) rests on the floor: width = height = d, centre at d / 2.
  const auto ball = orion::ObjectGeometry::Sphere(un::meter_t{0.2});
  CHECK(ball.width && ball.height && ball.centerHeight);
  CHECK(ball.width->value() == 0.2 && ball.height->value() == 0.2 && ball.centerHeight->value() == 0.1);
  // No geometry: floor contact through the bottom edge, flagged.
  auto fc = o.Solve(orion::ObjectGeometry::None());
  CHECK(fc.has_value() && fc->floorContact && fc->usedGroundPlane && !fc->usedSize);
  if (fc) NEAR(fc->robotToObject.Z().value(), 0.0, 1e-12);
  // ... but not in size mode, which has nothing to work with.
  CHECK(!o.Solve(orion::ObjectGeometry::None(), SolveMode::kSize).has_value());
  // A ray flatter than 2° gives no ground-plane distance; 2.1° does.
  auto flat = [&](double deg) {
    const geo::Transform3d m{mount.Translation(), geo::Rotation3d{un::radian_t{0}, un::degree_t{deg}, un::radian_t{0}}};
    return o.Solve(orion::ObjectGeometry::AtHeight(un::meter_t{0.1}), SolveMode::kGround, m);
  };
  CHECK(!flat(1.9).has_value() && flat(2.1).has_value());
  CHECK(!flat(-20).has_value());  // looking up: the plane is behind the ray
  // Further than 20 m is rejected (0.4 m below the camera at 1.1° would be 20.8 m anyway; use size).
  auto far = o;
  far.nx1 = -0.004; far.nx2 = 0.004; far.ny1 = -0.004; far.ny2 = 0.004;
  CHECK(!far.Solve(orion::ObjectGeometry::Sphere(un::meter_t{0.2}), SolveMode::kSize).has_value());  // 25 m
  far.nx1 = -0.0051; far.nx2 = 0.0051; far.ny1 = -0.0051; far.ny2 = 0.0051;
  CHECK(far.Solve(orion::ObjectGeometry::Sphere(un::meter_t{0.2}), SolveMode::kSize).has_value());  // 19.6 m
  // A box on the left border: the width is not used, the height still is.
  auto clipped = o;
  clipped.x1 = 0.5;
  auto cw = clipped.Solve({un::meter_t{0.2}, std::nullopt, std::nullopt}, SolveMode::kSize);
  CHECK(!cw.has_value());
  auto ch = clipped.Solve({un::meter_t{0.2}, un::meter_t{0.4}, std::nullopt}, SolveMode::kSize);
  CHECK(ch.has_value());
  if (ch) NEAR(ch->distance.value(), 5.0, 1e-9);
  // Not calibrated: nothing.
  auto uncal = o;
  uncal.camera.focalPx = 0;
  CHECK(!uncal.Solve(ball).has_value());
  CHECK(S::Solve(uncal.SolverBox(), uncal.camera, ball, SolveMode::kAuto).flags == 0);
}

static geo::Translation3d T3(double x, double y, double z) {
  return {un::meter_t{x}, un::meter_t{y}, un::meter_t{z}};
}
static geo::Pose2d P2(double x, double y, double deg) {
  return {un::meter_t{x}, un::meter_t{y}, geo::Rotation2d{un::degree_t{deg}}};
}
// Field → robot frame.
static geo::Translation3d ToRobot(const geo::Pose2d& pose, const geo::Translation3d& field) {
  const double c = pose.Rotation().Cos(), s = pose.Rotation().Sin();
  const double dx = field.X().value() - pose.X().value(), dy = field.Y().value() - pose.Y().value();
  return T3(c * dx + s * dy, -s * dx + c * dy, field.Z().value());
}

struct Seen {
  const char* label;
  int classId;
  geo::Translation3d field;
  double rangeStd = 0.05;
};

// A frame of a camera pitched 20° down at (0.3, 0, 0.5) on the robot (yawDeg about z), seeing the
// given objects at their true field positions.
static orion::OrionObjectFrame ObjFrame(const char* camera, double t, const geo::Pose2d& pose,
                                        std::vector<Seen> seen, double yawDeg = 0, uint32_t model = 42) {
  orion::OrionObjectFrame f;
  f.camera = camera;
  f.timestamp = un::second_t{t};
  f.timeSynced = true;
  f.calibrated = true;
  f.imageWidth = 1600;
  f.imageHeight = 1304;
  f.focalPx = 1150;
  f.robotToCamera = geo::Transform3d{
      T3(0.3, 0, 0.5), geo::Rotation3d{un::radian_t{0}, un::degree_t{20}, un::degree_t{yawDeg}}};
  f.modelHash = model;
  for (const Seen& s : seen) {
    orion::OrionObject o;
    o.classId = s.classId;
    o.label = s.label;
    o.confidence = 0.9;
    o.flags = orion::ObjectsPacket::kObjectFlagBearingValid | orion::ObjectsPacket::kObjectFlagPositionValid;
    o.robotToObject = ToRobot(pose, s.field);
    o.rangeStd = un::meter_t{s.rangeStd};
    o.camera = f.SolverCamera();
    f.objects.push_back(o);
  }
  return f;
}

static void TestObjectTracker() {
  using Tracker = orion::OrionObjectTracker;
  const geo::Translation3d fuel = T3(3.0, 1.5, 0.075);
  const geo::Pose2d pose = P2(1.0, 1.5, 0);  // the object is 2 m straight ahead

  // Association across frames while the robot moves and turns; noisy positions fuse to one track.
  {
    Tracker tracker;
    const double noise[5][2] = {{0.02, -0.01}, {-0.02, 0.02}, {0.01, 0.01}, {-0.01, -0.02}, {0.0, 0.0}};
    double firstStd = 0;
    for (int i = 0; i < 5; ++i) {
      const geo::Pose2d moving = P2(1.0 + 0.05 * i, 1.5 - 0.02 * i, 3.0 * i);
      const auto f = ObjFrame("intake", 10.0 + 0.02 * i, moving,
                              {{"fuel", 0, T3(3.0 + noise[i][0], 1.5 + noise[i][1], 0.075)}});
      CHECK(tracker.Update(f, moving));
      CHECK(tracker.Tracks().size() == 1);
      if (i == 0) firstStd = tracker.Tracks()[0].positionStd.value();
    }
    CHECK(tracker.Tracks().size() == 1);
    if (tracker.Tracks().size() == 1) {
      const auto& tr = tracker.Tracks()[0];
      CHECK(tr.id == 1 && tr.classId == 0 && tr.label == "fuel" && tr.hits == 5 && tr.misses == 0);
      NEAR(tr.position.X().value(), 3.0, 0.02);
      NEAR(tr.position.Y().value(), 1.5, 0.02);
      NEAR(tr.position.Z().value(), 0.075, 1e-9);
      NEAR(firstStd, 0.05, 1e-12);
      CHECK(tr.positionStd.value() < firstStd && tr.positionStd.value() > 0.01);
      NEAR(tr.firstSeen.value(), 10.0, 1e-12);
      NEAR(tr.lastSeen.value(), 10.08, 1e-12);
    }
    // Inverse-variance weighting: a precise detection outweighs a vague track.
    Tracker t2;
    t2.Update(ObjFrame("a", 1.0, pose, {{"fuel", 0, T3(3.0, 1.5, 0.0), 0.2}}), pose);
    t2.Update(ObjFrame("a", 1.0, pose, {{"fuel", 0, T3(3.3, 1.5, 0.3), 0.1}}), pose);
    CHECK(t2.Tracks().size() == 1);
    if (t2.Tracks().size() == 1) {
      NEAR(t2.Tracks()[0].position.X().value(), 3.0 + 0.3 * 0.8, 1e-9);  // weights 25 : 100
      NEAR(t2.Tracks()[0].position.Z().value(), 0.3 * 0.8, 1e-9);
      NEAR(t2.Tracks()[0].positionStd.value(), std::sqrt(1.0 / 125.0), 1e-9);
    }
    // The gate grows with the detection's rangeStd: 0.3 + 2·0.05 = 0.4 m.
    Tracker t3;
    t3.Update(ObjFrame("a", 1.0, pose, {{"fuel", 0, T3(3.0, 1.5, 0)}}), pose);
    t3.Update(ObjFrame("a", 1.0, pose, {{"fuel", 0, T3(3.39, 1.5, 0)}}), pose);
    CHECK(t3.Tracks().size() == 1);
    t3.Update(ObjFrame("a", 1.0, pose, {{"fuel", 0, T3(3.7, 1.5, 0)}}), pose);  // 0.5 m from the track
    CHECK(t3.Tracks().size() == 2);
  }

  // Two cameras (different mountings, different robot poses at their capture times) seeing the
  // same object fuse to one track.
  {
    Tracker tracker;
    const geo::Pose2d poseA = P2(1.0, 1.5, 10), poseB = P2(1.02, 1.5, 12);
    CHECK(tracker.Update(ObjFrame("left", 5.000, poseA, {{"fuel", 0, T3(3.02, 1.49, 0.075)}}, 15), poseA));
    CHECK(tracker.Update(ObjFrame("right", 5.004, poseB, {{"fuel", 0, T3(2.98, 1.51, 0.075)}}, -15), poseB));
    CHECK(tracker.Tracks().size() == 1);
    if (tracker.Tracks().size() == 1) {
      CHECK(tracker.Tracks()[0].hits == 2);
      NEAR(tracker.Tracks()[0].position.X().value(), 3.0, 0.005);
      NEAR(tracker.Tracks()[0].position.Y().value(), 1.5, 0.005);
    }
    // An older frame of the other camera arriving late is still fused, and time does not go back.
    CHECK(tracker.Update(ObjFrame("left", 5.002, poseA, {{"fuel", 0, fuel}}, 15), poseA));
    CHECK(tracker.Tracks().size() == 1 && tracker.Tracks()[0].hits == 3);
    NEAR(tracker.Tracks()[0].lastSeen.value(), 5.004, 1e-12);
  }

  // Expiry: a track not seen for maxAge (1 s) is dropped, by Update and by Prune.
  {
    Tracker tracker;
    const geo::Pose2d away = P2(1.0, 1.5, 180);  // looking the other way: no negative evidence
    tracker.Update(ObjFrame("intake", 20.0, pose, {{"fuel", 0, fuel}}), pose);
    tracker.Update(ObjFrame("intake", 20.9, away, {}), away);
    CHECK(tracker.Tracks().size() == 1 && tracker.Tracks()[0].misses == 0);
    tracker.Prune(un::second_t{21.0});
    CHECK(tracker.Tracks().size() == 1);
    tracker.Prune(un::second_t{21.01});
    CHECK(tracker.Tracks().empty());
    tracker.Update(ObjFrame("intake", 30.0, pose, {{"fuel", 0, fuel}}), pose);
    CHECK(tracker.Tracks().size() == 1 && tracker.Tracks()[0].id == 2);  // ids are not reused
    tracker.Update(ObjFrame("intake", 31.2, away, {}), away);
    CHECK(tracker.Tracks().empty());
    // A configurable age.
    Tracker::Config cfg;
    cfg.maxAge = un::second_t{0.2};
    Tracker quick{cfg};
    quick.Update(ObjFrame("intake", 1.0, pose, {{"fuel", 0, fuel}}), pose);
    quick.Prune(un::second_t{1.19});
    CHECK(quick.Tracks().size() == 1);
    quick.Prune(un::second_t{1.21});
    CHECK(quick.Tracks().empty());
  }

  // Negative evidence: the camera looks straight at the track and sees nothing, three times.
  {
    Tracker tracker;
    tracker.Update(ObjFrame("intake", 40.00, pose, {{"fuel", 0, fuel}}), pose);
    tracker.Update(ObjFrame("intake", 40.02, pose, {}), pose);
    tracker.Update(ObjFrame("intake", 40.04, pose, {}), pose);
    CHECK(tracker.Tracks().size() == 1 && tracker.Tracks()[0].misses == 2);
    // A detection resets the count.
    tracker.Update(ObjFrame("intake", 40.06, pose, {{"fuel", 0, fuel}}), pose);
    CHECK(tracker.Tracks().size() == 1 && tracker.Tracks()[0].misses == 0);
    tracker.Update(ObjFrame("intake", 40.08, pose, {}), pose);
    tracker.Update(ObjFrame("intake", 40.10, pose, {}), pose);
    CHECK(tracker.Tracks().size() == 1);
    tracker.Update(ObjFrame("intake", 40.12, pose, {}), pose);
    CHECK(tracker.Tracks().empty());  // gone after 0.06 s, long before maxAge

    // Frames that cannot show the object do not count: out of view, too far, another model, a
    // frame older than the last detection, a camera without calibration.
    tracker.Update(ObjFrame("intake", 50.0, pose, {{"fuel", 0, fuel}}), pose);
    const geo::Pose2d away = P2(1.0, 1.5, 90), farPose = P2(-1.5, 1.5, 0);
    for (int i = 1; i <= 4; ++i) {
      tracker.Update(ObjFrame("intake", 50.0 + 0.01 * i, away, {}), away);
      tracker.Update(ObjFrame("intake", 50.0 + 0.01 * i, farPose, {}), farPose);  // 4.5 m away
      tracker.Update(ObjFrame("other", 50.0 + 0.01 * i, pose, {}, 0, 7), pose);
      tracker.Update(ObjFrame("intake", 49.9, pose, {}), pose);
      auto uncal = ObjFrame("intake", 50.0 + 0.01 * i, pose, {});
      uncal.focalPx = 0;
      tracker.Update(uncal, pose);
    }
    CHECK(tracker.Tracks().size() == 1 && tracker.Tracks()[0].misses == 0);
    // A detection of another class in the frame does not stand in for the missing one.
    for (int i = 1; i <= 3; ++i) {
      tracker.Update(ObjFrame("intake", 50.1 + 0.01 * i, pose, {{"note", 1, T3(3.0, 1.55, 0.02)}}), pose);
    }
    CHECK(tracker.Tracks().size() == 1 && tracker.Tracks()[0].label == "note");
    // The miss count is configurable, and 0 turns negative evidence off.
    Tracker::Config cfg;
    cfg.maxMisses = 1;
    Tracker strict{cfg};
    strict.Update(ObjFrame("intake", 1.00, pose, {{"fuel", 0, fuel}}), pose);
    strict.Update(ObjFrame("intake", 1.02, pose, {}), pose);
    CHECK(strict.Tracks().empty());
    cfg.maxMisses = 0;
    Tracker lenient{cfg};
    lenient.Update(ObjFrame("intake", 1.00, pose, {{"fuel", 0, fuel}}), pose);
    for (int i = 1; i <= 10; ++i) lenient.Update(ObjFrame("intake", 1.0 + 0.02 * i, pose, {}), pose);
    CHECK(lenient.Tracks().size() == 1);
  }

  // Two close objects of different classes stay separate; two of the same class too, as long as
  // one frame shows both.
  {
    Tracker tracker;
    const geo::Translation3d note = T3(3.05, 1.5, 0.02), fuel2 = T3(3.0, 1.7, 0.075);
    for (int i = 0; i < 4; ++i) {
      tracker.Update(ObjFrame("intake", 60.0 + 0.02 * i, pose,
                              {{"fuel", 0, fuel}, {"note", 1, note}, {"fuel", 0, fuel2}}), pose);
    }
    CHECK(tracker.Tracks().size() == 3);
    if (tracker.Tracks().size() == 3) {
      const auto& tr = tracker.Tracks();
      CHECK(tr[0].label == "fuel" && tr[1].label == "note" && tr[2].label == "fuel");
      CHECK(tr[0].classId == 0 && tr[1].classId == 1);
      CHECK(tr[0].hits == 4 && tr[1].hits == 4 && tr[2].hits == 4);
      NEAR(tr[0].position.X().value(), 3.0, 1e-9);
      NEAR(tr[1].position.X().value(), 3.05, 1e-9);
      NEAR(tr[2].position.Y().value(), 1.7, 1e-9);
    }
    CHECK(tracker.Tracks("fuel").size() == 2 && tracker.Tracks("note").size() == 1);
    CHECK(tracker.Tracks("robot").empty());
    // Nearest to the robot, by class and overall.
    const geo::Pose2d here = P2(3.0, 2.5, 0);
    auto nearestFuel = tracker.Nearest(here, "fuel");
    CHECK(nearestFuel.has_value() && nearestFuel->id == 3);
    auto nearestNote = tracker.Nearest(here, "note");
    CHECK(nearestNote.has_value() && nearestNote->id == 2);
    CHECK(tracker.Nearest(here).has_value() && tracker.Nearest(here)->id == 3);
    CHECK(!tracker.Nearest(here, "robot").has_value());
    tracker.Clear();
    CHECK(tracker.Tracks().empty() && !tracker.Nearest(here).has_value());
  }

  // What is ignored: frames without time sync (unless opted in), objects without a position,
  // frames for which the pose history has no pose.
  {
    Tracker tracker;
    auto unsynced = ObjFrame("intake", 70.0, pose, {{"fuel", 0, fuel}});
    unsynced.timeSynced = false;
    CHECK(!tracker.Update(unsynced, pose));
    CHECK(tracker.Tracks().empty());
    Tracker::Config cfg;
    cfg.requireTimeSync = false;
    Tracker optIn{cfg};
    CHECK(optIn.Update(unsynced, pose) && optIn.Tracks().size() == 1);

    auto bearingOnly = ObjFrame("intake", 70.0, pose, {{"fuel", 0, fuel}});
    bearingOnly.objects[0].flags = orion::ObjectsPacket::kObjectFlagBearingValid;
    bearingOnly.objects[0].robotToObject = T3(std::nan(""), std::nan(""), std::nan(""));
    CHECK(tracker.Update(bearingOnly, pose));
    CHECK(tracker.Tracks().empty());

    double asked = 0;
    const auto f = ObjFrame("intake", 71.5, pose, {{"fuel", 0, fuel}});
    CHECK(!tracker.Update(f, [&](un::second_t t) { asked = t.value(); return std::optional<geo::Pose2d>{}; }));
    CHECK(asked == 71.5 && tracker.Tracks().empty());
    CHECK(tracker.Update(f, [&](un::second_t) { return std::optional<geo::Pose2d>{pose}; }));
    CHECK(tracker.Tracks().size() == 1);
    if (tracker.Tracks().size() == 1) NEAR(tracker.Tracks()[0].position.X().value(), 3.0, 1e-9);
  }

  // Deterministic: the same frames give the same tracks.
  {
    auto run = [&] {
      Tracker tracker;
      for (int i = 0; i < 20; ++i) {
        const geo::Pose2d moving = P2(1.0 + 0.01 * i, 1.5, 2.0 * i);
        std::vector<Seen> seen;
        for (int k = 0; k < 6; ++k) {
          if ((i + k) % 5 != 0) seen.push_back({"fuel", 0, T3(2.5 + 0.25 * k, 1.2 + 0.07 * ((i * 7 + k * 3) % 5), 0.075)});
        }
        tracker.Update(ObjFrame(i % 2 ? "left" : "right", 80.0 + 0.01 * i, moving, seen), moving);
      }
      return tracker.Tracks();
    };
    const auto a = run(), b = run();
    CHECK(a.size() == b.size() && !a.empty());
    for (size_t i = 0; i < a.size() && i < b.size(); ++i) {
      CHECK(a[i].id == b[i].id && a[i].hits == b[i].hits && a[i].position == b[i].position);
    }
  }
}

// Objects over NetworkTables: the fake coprocessor publishes orion.objects.v1 packets and the
// class labels; the camera subscribes on first use and delivers every frame, empty ones included.
static void TestObjectsNetworkTables() {
  using namespace std::chrono_literals;
  const Json golden = LoadGolden();
  if (golden["cases"].Size() != 9) return;
  const auto three = FromHex(golden["cases"][0]["packetHex"].string);  // frameSeq 1000
  const auto two = FromHex(golden["cases"][1]["packetHex"].string);  // frameSeq 1001
  const auto none = FromHex(golden["cases"][8]["packetHex"].string);  // frameSeq 1008

  auto robot = ntc::NetworkTableInstance::Create();
  auto copro = ntc::NetworkTableInstance::Create();
#if ORION_WPILIB_2027
  robot.StartServer("/tmp/orion-robotlib-test-objects.json", "127.0.0.1", "", 57812);
  copro.StartClient("orion-test");
#else
  robot.StartServer("/tmp/orion-robotlib-test-objects.json", "127.0.0.1", 0, 57812);
  copro.StartClient4("orion-test");
#endif
  orion::OrionCamera camera{robot, "intake"};
  copro.SetServer("127.0.0.1", 57812);
  for (int i = 0; i < 200 && !copro.IsConnected(); ++i) std::this_thread::sleep_for(10ms);
  CHECK(copro.IsConnected());

  auto table = copro.GetTable("orion")->GetSubTable("intake");
  auto pub = table->GetRawTopic("objects").Publish(
      "orion.objects.v1", {.periodic = 0.005, .sendAll = true, .keepDuplicates = true});
  auto classesPub = table->GetStringArrayTopic("object_classes").Publish();

  // Nothing is subscribed until the first read, which returns nothing.
  CHECK(!camera.GetLatestObjectFrame().has_value());
  CHECK(camera.ReadObjectFrames().empty());
  std::this_thread::sleep_for(200ms);

  // Before the labels are known: "class N".
  pub.Set(three);
  copro.Flush();
  std::this_thread::sleep_for(300ms);
  auto frames = camera.ReadObjectFrames();
  CHECK(frames.size() == 1);
  if (frames.size() == 1) {
    CHECK(frames[0].frameSeq == 1000 && frames[0].objects.size() == 3);
    CHECK(frames[0].objects[0].label == "class 0");
  }
  CHECK(camera.GetObjectClasses().empty());

  // With labels; several frames between two robot loops, an empty one, the same payload twice,
  // and a malformed one.
  classesPub.Set(std::vector<std::string>{"fuel", "note"});
  copro.Flush();
  std::this_thread::sleep_for(200ms);
  const std::vector<uint8_t> junk(73, 1);
  for (const std::vector<uint8_t>* packet : {&two, &none, &none, &junk, &three}) {
    pub.Set(*packet);
    copro.Flush();
  }
  std::this_thread::sleep_for(300ms);
  frames = camera.ReadObjectFrames();
  CHECK(frames.size() == 4);
  if (frames.size() == 4) {
    CHECK(frames[0].frameSeq == 1001 && frames[1].frameSeq == 1008 && frames[2].frameSeq == 1008);
    CHECK(frames[3].frameSeq == 1000);
    CHECK(frames[0].objects.size() == 2 && frames[1].objects.empty() && frames[3].objects.size() == 3);
    CHECK(frames[0].camera == "intake" && frames[0].objects[0].label == "fuel");
    CHECK(frames[0].timeSynced && frames[0].calibrated);
    NEAR(frames[0].timestamp.value(), 123456.805679, 1e-9);  // the capture time in the packet
    CHECK(frames[3].objects[0].PositionValid());
    NEAR(frames[3].objects[0].robotToObject.X().value(), 2.0016, 1e-3);
  }
  CHECK(camera.GetMalformedObjectPackets() == 1);
  CHECK(camera.GetLatestObjectFrame().has_value() && camera.GetLatestObjectFrame()->frameSeq == 1000);
  CHECK(camera.GetObjectClasses() == (std::vector<std::string>{"fuel", "note"}));
  CHECK(camera.ReadObjectFrames().empty());
  // The observation API is untouched by all this.
  CHECK(camera.ReadAll().empty() && camera.GetMalformedPackets() == 0 && camera.GetDroppedFrames() == 0);
  CHECK(!camera.GetLatest().has_value());

  // A frame into the tracker, end to end.
  orion::OrionObjectTracker tracker;
  if (!frames.empty()) {
    CHECK(tracker.Update(frames.back(), [](un::second_t) { return std::optional<geo::Pose2d>{geo::Pose2d{}}; }));
    CHECK(tracker.Tracks().size() == 3 && tracker.Tracks("fuel").size() == 3);
  }

  ntc::NetworkTableInstance::Destroy(copro);
  ntc::NetworkTableInstance::Destroy(robot);
}

// The simulator publishes what oriond publishes; robot code's OrionCamera reads it unchanged.
static void TestSimNetworkTables() {
  using simtest::Front, simtest::Robot, simtest::WallTag;
  auto inst = ntc::NetworkTableInstance::Create();
  {
    OrionCamera cam{inst, "front"};
    OrionVisionSim sim{inst};
    sim.AddTag(1, WallTag(0, 0.6));
    sim.AddTag(2, WallTag(1, 0.6));
    sim.SetFieldSize(un::meter_t{16.54}, un::meter_t{8.07});
    auto& camSim = sim.AddCamera("front", Front(), SimCameraProperties::ThriftyCam());
    camSim.SetSeed(7);
    std::map<uint32_t, double> trueCapture;
    camSim.AddFrameListener([&](const SimFrame& f) { trueCapture[f.frameSeq] = f.captureTime.value(); });
    auto camPoseSub = inst.GetStructTopic<geo::Pose3d>("/orion/front/camera_pose").Subscribe({});
    auto infoSub = inst.GetDoubleArrayTopic("/orion/front/camera_info").Subscribe({});
    auto mountSub = inst.GetDoubleArrayTopic("/orion/front/sim/robot_to_camera").Subscribe({});
    auto tagIdsSub = inst.GetIntegerArrayTopic("/orion/front/tag_ids").Subscribe({});
    auto activeSub = inst.GetBooleanTopic("/orion/sim/active").Subscribe(false);

    const int64_t t0 = orion::NowMicros();
    std::vector<OrionObservation> obs;
    for (int i = 0; i <= 25; ++i) {  // 0.5 s of robot loops
      sim.Update(Robot(12, 0.4, 0), t0 + i * 20'000);
      for (auto& o : cam.ReadObservations()) obs.push_back(std::move(o));
    }
    if (!(obs.size() >= 25 && obs.size() <= 31)) std::printf("  sim NT: %zu observations\n", obs.size());
    CHECK(obs.size() >= 25 && obs.size() <= 31);
    for (const auto& o : obs) {
      CHECK(o.poseValid && o.timeSynced && o.calibrated && o.multiTag && o.covarianceValid);
      CHECK(o.tags.size() == 2);
      NEAR(o.robotPose.X().value(), 12.0, 5 * o.stdX);
      NEAR(o.latency.value(), 0.0145, 0.006);
      CHECK(trueCapture.count(o.frameSeq) == 1);
      if (trueCapture.count(o.frameSeq)) NEAR(o.timestamp.value(), trueCapture[o.frameSeq], 0.001);
    }
    CHECK(cam.GetDroppedFrames() == 0 && cam.GetMalformedPackets() == 0);
    CHECK(cam.IsConnected());
    NEAR(cam.GetFps(), 60.0, 3.0);
    NEAR(cam.GetLatency().value(), 14.5, 6.0);
    NEAR(camPoseSub.Get().Z().value(), 0.5, 1e-6);
    NEAR(camPoseSub.Get().X().value(), 12.3, 1e-6);
    const auto info = infoSub.Get();
    CHECK(info.size() == 11 && info[0] == 1600 && info[1] == 1304 && info[2] == 1000);
    const auto mount = mountSub.Get();
    CHECK(mount.size() == 7);
    if (mount.size() == 7) NEAR(mount[2], 0.5, 1e-12);
    CHECK(tagIdsSub.Get().size() == 2);
    CHECK(activeSub.Get());

    // Adding it again moves it; it stays plugged in.
    CHECK(&sim.AddCamera("front", Front()) == &camSim);
    sim.Update(Robot(12, 0.4, 0), t0 + 26 * 20'000);
    CHECK(cam.IsConnected());
    cam.ReadAll();

    // Unplugging the camera: connected goes false, frames stop.
    camSim.SetEnabled(false);
    for (int i = 27; i <= 31; ++i) sim.Update(Robot(12, 0.4, 0), t0 + i * 20'000);
    CHECK(!cam.IsConnected());
    CHECK(cam.ReadObservations().empty());
  }
  {
    // Heading published by robot code → the simulated coprocessor constrains single-tag poses.
    OrionCamera cam{inst, "solo"};
    OrionVisionSim sim{inst};
    sim.AddTag(1, WallTag(0, 0.6));
    sim.AddCamera("solo", Front(), SimCameraProperties::ThriftyCam()).SetSeed(9);
    // Same options as OrionRobotState: without keepDuplicates ntcore drops the repeated value.
    auto headingPub = inst.GetDoubleArrayTopic("/orion/robot/heading")
                          .Publish({.periodic = 0.005, .sendAll = true, .keepDuplicates = true});
    const int64_t t0 = orion::NowMicros() + 5'000'000;
    int constrained = 0, total = 0;
    for (int i = 0; i <= 25; ++i) {
      const int64_t t = t0 + i * 20'000;
      const double hv[2] = {simtest::Deg(-5), 0.0};
      headingPub.Set(hv, orion::NtFromMicros(t));
      sim.Update(Robot(13, 0.2, -5), t);
      for (const auto& o : cam.ReadAll()) {
        ++total;
        if (o.headingConstrained) {
          ++constrained;
          CHECK(o.poseValid && o.stdTheta == 1000.0);
          NEAR(o.robotPose.Y().value(), 0.2, 0.1);
        }
      }
    }
    CHECK(total > 20);
    if (constrained != total) std::printf("  heading: %d of %d constrained\n", constrained, total);
    CHECK(constrained == total);
  }
  ntc::NetworkTableInstance::Destroy(inst);
}

// The library and the daemon must agree on the protocol number (the files are never compiled together).
static void TestProtocolVersion() {
  std::ifstream f{std::filesystem::path{g_repoRoot} / "daemon/src/nt/orion_nt.h"};
  std::stringstream s;
  s << f.rdbuf();
  CHECK(s.str().find("kProtocolVersion = " + std::to_string(kProtocolVersion) + ";") != std::string::npos);
}

static bool Has(const std::vector<std::string>& v, std::string_view text) {
  return std::any_of(v.begin(), v.end(), [&](const auto& s) { return s.find(text) != std::string::npos; });
}

// Coprocessors that disappear, robot code's controls, and what the drivers are told.
static void TestReliability() {
  using namespace std::chrono_literals;
  using P = ObservationPacket;
  auto inst = ntc::NetworkTableInstance::Create();
  {
    OrionCamera front{inst, "front"}, typo{inst, "frnt"};
    OrionAlerts alerts{inst, {&front}};
    auto errors = inst.GetStringArrayTopic("/SmartDashboard/Orion/errors").Subscribe({});
    auto type = inst.GetStringTopic("/SmartDashboard/Orion/.type").Subscribe("");
    int64_t now = orion::NowMicros();
    // Runs the check for `seconds` of robot time.
    auto run = [&](double seconds) {
      for (int i = 0; i <= int(seconds * 4); ++i) alerts.Update(now += 250'000);
    };
    alerts.Update(now);
    CHECK(alerts.GetErrors().empty());   // not before it lasted a second
    run(1.5);
    CHECK(Has(alerts.GetErrors(), "No Orion coprocessor"));
    CHECK(Has(errors.Get(), "No Orion coprocessor"));
    CHECK(type.Get() == "Alerts");

    auto obs = inst.GetRawTopic("/orion/front/observation")
                   .Publish("orion.obs.v1", {.sendAll = true, .keepDuplicates = true});
    auto connected = inst.GetBooleanTopic("/orion/front/connected").Publish();
    auto dev = inst.GetTable("orion/devices/aabbcc");
    auto name = dev->GetStringTopic("name").Publish();
    auto version = dev->GetStringTopic("version").Publish();
    auto protocol = dev->GetIntegerTopic("protocol").Publish();
    auto beat = dev->GetIntegerTopic("heartbeat").Publish();
    auto cameras = dev->GetStringArrayTopic("cameras").Publish();
    auto warnings = dev->GetStringArrayTopic("warnings").Publish();
    name.Set("orion-left");
    version.Set("9.9");
    protocol.Set(kProtocolVersion);
    cameras.Set(std::vector<std::string>{"front", "rear"});
    int64_t beats = 0;
    auto live = [&](double seconds) {
      for (int i = 0; i <= int(seconds); ++i) {
        beat.Set(++beats);
        run(0.75);
      }
    };
    uint32_t seq = 0;
    auto frame = [&](uint8_t flags, int64_t ageUs = 0) {
      const int64_t t = orion::NowMicros() - ageUs;
      obs.Set(Build(1, flags, ++seq, t), orion::NtFromMicros(t));
    };
    const uint8_t good = P::kFlagTimeSynced | P::kFlagPoseValid | P::kFlagCalibrated;

    // "connected" alone is not enough: the coprocessor may have lost power since.
    connected.Set(true);
    CHECK(!front.IsConnected());
    frame(good, 700'000);
    CHECK(!front.IsConnected());
    live(2);
    CHECK(Has(alerts.GetErrors(), "'front' is not delivering frames"));
    CHECK(alerts.GetErrors().size() == 1);
    frame(good);
    CHECK(front.IsConnected() && front.IsTimeSynced());
    alerts.Update(now += 250'000);
    CHECK(alerts.GetErrors().empty());
    // A slow camera on purpose: three frame times.
    front.SetFpsLimit(2);
    std::this_thread::sleep_for(600ms);
    CHECK(front.IsConnected());
    front.SetFpsLimit(0);
    CHECK(!front.IsConnected());
    // Not synchronised: the age is unknown, but new frames are seen to arrive.
    connected.Set(true);
    obs.Set(Build(1, P::kFlagPoseValid, ++seq, 5), ntc::Now());
    CHECK(front.IsConnected() && !front.IsTimeSynced());
    std::this_thread::sleep_for(600ms);
    CHECK(!front.IsConnected());
    obs.Set(Build(1, P::kFlagPoseValid, ++seq, 5), ntc::Now());
    CHECK(front.IsConnected());
    connected.Set(false);
    CHECK(!front.IsConnected());
    connected.Set(true);

    // Frames skipped on request are not dropped ones, frames missing otherwise are.
    front.ReadAll();
    const auto dropped = front.GetDroppedFrames();
    auto limit = inst.GetDoubleTopic("/orion/front/fps_limit").Subscribe(-1);
    auto enabled = inst.GetBooleanTopic("/orion/front/enabled").Subscribe(true);
    front.SetFpsLimit(20);
    CHECK(limit.Get() == 20);
    seq += 5;
    frame(good);
    front.ReadAll();
    CHECK(front.GetDroppedFrames() == dropped);
    front.SetFpsLimit(-3);
    CHECK(limit.Get() == 0 && front.GetFpsLimit() == 0);
    std::this_thread::sleep_for(510ms);
    seq += 5;
    frame(good);
    front.ReadAll();
    CHECK(front.GetDroppedFrames() == dropped + 5);

    // Paused by robot code: not connected, and not an error.
    front.SetEnabled(false);
    CHECK(!enabled.Get() && !front.IsConnected());
    live(3);
    CHECK(alerts.GetErrors().empty());
    front.SetEnabled(true);
    CHECK(enabled.Get());

    // The coprocessor's own warnings, a wrong name, the wrong version.
    warnings.Set(std::vector<std::string>{"front: not calibrated"});
    alerts.AddCamera(typo);
    live(2);
    CHECK(Has(alerts.GetWarnings(), "orion-left: front: not calibrated"));
    CHECK(Has(alerts.GetErrors(), "No camera is named 'frnt' (found: front, rear)"));
    CHECK(alerts.GetDevices().size() == 1 && alerts.GetDevices()[0].id == "aabbcc");
    protocol.Set(kProtocolVersion + 1);
    live(2);
    CHECK(Has(alerts.GetErrors(), "update the library"));
    protocol.Set(0);
    live(2);
    CHECK(Has(alerts.GetErrors(), "update the coprocessor"));
    // A warning with a counter in it is one lasting problem, not a new one every second.
    for (int i = 1; i <= 5; ++i) {
      warnings.Set(std::vector<std::string>{"front: corrupt frames received (" + std::to_string(i * 37) + " total)"});
      live(0);
      if (i > 2) CHECK(Has(alerts.GetWarnings(), "(" + std::to_string(i * 37) + " total)"));
    }
    // Two cameras whose names differ only in a digit are two problems: each must last a second.
    warnings.Set(std::vector<std::string>{"cam1: no signal"});
    live(2);
    CHECK(Has(alerts.GetWarnings(), "cam1: no signal"));
    warnings.Set(std::vector<std::string>{"cam1: no signal", "cam2: no signal"});
    beat.Set(++beats);
    alerts.Update(now += 250'000);
    CHECK(Has(alerts.GetWarnings(), "cam1: no signal") && !Has(alerts.GetWarnings(), "cam2: no signal"));
    live(2);
    CHECK(Has(alerts.GetWarnings(), "cam2: no signal"));
    // No time sync for longer than it normally takes.
    for (int i = 0; i < 8; ++i) {
      obs.Set(Build(1, P::kFlagPoseValid, ++seq, 5), ntc::Now());
      live(0);
    }
    CHECK(Has(alerts.GetWarnings(), "'front': clock not synchronised"));
    // It loses power: everything about it goes, one clear message stays.
    std::this_thread::sleep_for(510ms);
    run(6);
    CHECK(alerts.GetDevices().empty() && alerts.GetWarnings().empty());
    CHECK(alerts.GetErrors().size() == 1 && Has(alerts.GetErrors(), "No Orion coprocessor"));
  }
  ntc::NetworkTableInstance::Destroy(inst);

  // The simulator describes itself like a coprocessor: no alerts, but a typo is found.
  inst = ntc::NetworkTableInstance::Create();
  {
    OrionCamera front{inst, "front"}, typo{inst, "frnt"};
    OrionAlerts alerts{inst, {&front, &typo}};
    OrionVisionSim sim{inst};
    sim.AddCamera("front", simtest::Front());
    const int64_t t0 = orion::NowMicros();
    for (int i = 0; i <= 150; ++i) {
      sim.Update(simtest::Robot(12, 0.4, 0), t0 + i * 20'000);
      alerts.Update(t0 + i * 20'000);
    }
    CHECK(alerts.GetErrors().size() == 1 && Has(alerts.GetErrors(), "No camera is named 'frnt' (found: front)"));
    CHECK(alerts.GetWarnings().empty());
  }
  ntc::NetworkTableInstance::Destroy(inst);
}

// The field layout robot code uses, as the coprocessor compares it.
static void TestFieldLayout() {
  struct Tag {
    int ID;
    geo::Pose3d pose;
  };
  struct Layout {
    std::vector<Tag> tags;
    const std::vector<Tag>& GetTags() const { return tags; }
    un::meter_t GetFieldLength() const { return un::meter_t{16.5}; }
    un::meter_t GetFieldWidth() const { return un::meter_t{8.0}; }
  };
  auto inst = ntc::NetworkTableInstance::Create();
  {
    OrionRobotState state{inst, -1};
    auto sub = inst.GetDoubleArrayTopic("/orion/robot/field_layout").Subscribe({});
    state.SetFieldLayout(Layout{{{7, geo::Pose3d{geo::Translation3d{un::meter_t{1}, un::meter_t{2}, un::meter_t{3}},
                                                 geo::Rotation3d{un::radian_t{0}, un::radian_t{0}, un::radian_t{std::numbers::pi}}}}}});
    const auto v = sub.Get();
    CHECK(v.size() == 10);
    if (v.size() == 10) {
      CHECK(v[0] == 16.5 && v[1] == 8.0 && v[2] == 7 && v[3] == 1 && v[4] == 2 && v[5] == 3);
      NEAR(v[6], 0, 1e-9);
      NEAR(std::abs(v[9]), 1, 1e-9);
    }
#if ORION_WPILIB_2027
    // WPILib's own field: the centre is the origin until robot code moves it to a corner.
    using Field = ::wpi::fields::Field;
    auto field = ::wpi::fields::GetField(::wpi::fields::FieldId::FRC_2026_REBUILT_WELDED);
    CHECK(ExtentOf(field).centered);
    state.SetFieldLayout(field);
    const auto center = sub.Get();
    field.SetOrigin(Field::OriginPosition::BLUE_ALLIANCE_WALL_RIGHT_SIDE);
    CHECK(!ExtentOf(field).centered);
    state.SetFieldLayout(field);
    const auto corner = sub.Get();
    CHECK(center.size() == 2 + 32 * 8 && corner.size() == center.size());
    for (size_t i = 2; i + 8 <= std::min(center.size(), corner.size()); i += 8) {
      NEAR(corner[i + 1], center[0] / 2 - center[i + 1], 1e-9);
      NEAR(corner[i + 2], center[1] / 2 - center[i + 2], 1e-9);
      CHECK(corner[i + 1] > 0 && corner[i + 2] > 0);
    }
#endif
  }
  ntc::NetworkTableInstance::Destroy(inst);
}

int main(int argc, char** argv) {
  // The golden vectors live in docs/testdata; this file is <root>/robotlib/tests/test_robotlib.cpp.
  if (argc > 1) {
    g_repoRoot = argv[1];
  } else if (const char* env = std::getenv("ORION_REPO_ROOT")) {
    g_repoRoot = env;
  } else {
    g_repoRoot = std::filesystem::path{__FILE__}.parent_path().parent_path().parent_path().string();
  }
  TestDecode();
  TestUnsolvedTag();
  TestCovariance();
  TestObjectsDecode();
  TestObjectsGolden();
  TestObjectsSolve();
  TestObjectTracker();
  TestTimeServer();
  TestNetworkTables();
  TestObjectsNetworkTables();
  simtest::RunOffline();
  TestSimNetworkTables();
  TestProtocolVersion();
  TestFieldLayout();
  TestReliability();
  TestMatchLabel();
  TestDriverStation();
  std::printf(g_failures ? "%d FAILURES\n" : "robotlib: all tests passed\n", g_failures);
  std::printf("robotlib: %d checks, %d failed\n", g_checks, g_failures);
  return g_failures ? 1 : 0;
}
