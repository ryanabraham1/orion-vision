// Tests for the C++ robot library against a real in-process ntcore server + client.
#include <arpa/inet.h>
#include <netinet/in.h>
#include <sys/socket.h>
#include <unistd.h>

#include <chrono>
#include <cmath>
#include <cstdio>
#include <cstring>
#include <thread>
#include <vector>


#include "orion/Orion.h"

#if ORION_WPILIB_2027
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
  CHECK(offset.has_value());
  int64_t base = ntc::Now() + offset.value_or(0) - 20000;  // "captured" 20 ms ago, server time
  // seq 1,2 good; 3 unsynced; 4 no pose; 7 good (two frames dropped); identical payload twice.
  struct { uint32_t seq; uint8_t flags; int tags; } frames[] = {
      {1, good, 1}, {2, good, 2}, {3, uint8_t(good & ~P::kFlagTimeSynced), 1},
      {4, P::kFlagTimeSynced, 0}, {7, good, 1}};
  int i = 0;
  for (auto& f : frames) {
    int64_t t = base + 1000 * i++;
    pub.Set(Build(f.tags, f.flags, f.seq, t), t - offset.value_or(0));  // Set() takes local time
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
  const int64_t poseTime = ntc::Now() + 2000;  // must not be older than the previous sample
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
    CHECK(poses[2].time >= poses[1].time + 1500);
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
  const auto kRed2 = HAL_ALLIANCE_STATION_RED_2, kBlue1 = HAL_ALLIANCE_STATION_BLUE_1,
             kUnknown = HAL_ALLIANCE_STATION_UNKNOWN;
  const auto kQual = ::wpi::MatchType::QUALIFICATION, kElim = ::wpi::MatchType::ELIMINATION,
             kNoMatch = ::wpi::MatchType::NONE;
#else
  namespace sim = ::frc::sim;
  const auto kRed2 = HAL_AllianceStationID_kRed2, kBlue1 = HAL_AllianceStationID_kBlue1,
             kUnknown = HAL_AllianceStationID_kUnknown;
  const auto kQual = ::frc::DriverStation::kQualification,
             kElim = ::frc::DriverStation::kElimination, kNoMatch = ::frc::DriverStation::kNone;
#endif
  CHECK(HAL_Initialize(500, 0));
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

int main() {
  TestDecode();
  TestCovariance();
  TestTimeServer();
  TestNetworkTables();
  TestMatchLabel();
  TestDriverStation();
  std::printf(g_failures ? "%d FAILURES\n" : "robotlib: all tests passed\n", g_failures);
  std::printf("robotlib: %d checks, %d failed\n", g_checks, g_failures);
  return g_failures ? 1 : 0;
}
