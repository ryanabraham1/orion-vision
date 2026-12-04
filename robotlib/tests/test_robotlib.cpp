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


#include "hyperion/Hyperion.h"

using namespace hyperion;
static int g_failures = 0;
#define CHECK(c) \
  do { if (!(c)) { std::printf("FAIL %s:%d  %s\n", __FILE__, __LINE__, #c); ++g_failures; } } while (0)
#define NEAR(a, b, e) CHECK(std::abs((a) - (b)) <= (e))

template <typename T>
static void Put(std::vector<uint8_t>& b, T v) {
  uint8_t t[sizeof(T)];
  std::memcpy(t, &v, sizeof(T));
  b.insert(b.end(), t, t + sizeof(T));
}

// Builds a packet field by field exactly as docs/NT_SCHEMA.md lays it out.
static std::vector<uint8_t> Build(int numTags, uint8_t flags, uint32_t seq, int64_t captureUs) {
  std::vector<uint8_t> b;
  Put<uint8_t>(b, 1); Put<uint8_t>(b, flags); Put<uint16_t>(b, numTags);
  Put<uint32_t>(b, seq); Put<int64_t>(b, captureUs);
  Put<uint32_t>(b, 9500); Put<uint32_t>(b, 800);
  Put<uint16_t>(b, 1600); Put<uint16_t>(b, 1304);
  Put<float>(b, 59.94f); Put<uint32_t>(b, 0); Put<uint32_t>(b, 0);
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
  using P = hyperion::ObservationPacket;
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

  auto o = hyperion::HyperionObservation::From("front", *p, 5);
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

static void TestTimeServer() {
  hyperion::HyperionTimeServer server{[] { return int64_t{987654321}; }, 0};
  CHECK(server.IsRunning());
  int fd = ::socket(AF_INET, SOCK_DGRAM, 0);
  timeval tv{0, 300000};
  ::setsockopt(fd, SOL_SOCKET, SO_RCVTIMEO, &tv, sizeof(tv));
  sockaddr_in to{};
  to.sin_family = AF_INET;
  to.sin_addr.s_addr = htonl(INADDR_LOOPBACK);
  to.sin_port = htons(server.GetPort());
  uint8_t ping[16] = {'H', 'Y', 'T', 'S', 1, 1, 0, 0};
  int64_t clientTime = 42000000123LL;
  std::memcpy(ping + 8, &clientTime, 8);
  ::sendto(fd, ping, 16, 0, reinterpret_cast<sockaddr*>(&to), sizeof(to));
  uint8_t buf[64];
  ssize_t n = ::recv(fd, buf, sizeof(buf), 0);
  CHECK(n == 32);
  CHECK(std::memcmp(buf, "HYTS", 4) == 0 && buf[4] == 1 && buf[5] == 2);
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
// with explicit capture timestamps, exactly as hyperiond does.
static void TestNetworkTables() {
  using namespace std::chrono_literals;
  auto robot = ntc::NetworkTableInstance::Create();
  auto copro = ntc::NetworkTableInstance::Create();
#if HYPERION_WPILIB_2027
  robot.StartServer("/tmp/hyperion-robotlib-test.json", "127.0.0.1", "", 57811);
#else
  robot.StartServer("/tmp/hyperion-robotlib-test.json", "127.0.0.1", 0, 57811);
#endif
  hyperion::HyperionCamera camera{robot, "front"};
  hyperion::HyperionRobotState state{robot, 0};
  CHECK(state.GetTimeServer() && state.GetTimeServer()->IsRunning());

  #if HYPERION_WPILIB_2027
  copro.StartClient("hyperion-test");
#else
  copro.StartClient4("hyperion-test");
#endif
  copro.SetServer("127.0.0.1", 57811);
  for (int i = 0; i < 200 && !copro.IsConnected(); ++i) std::this_thread::sleep_for(10ms);
  CHECK(copro.IsConnected());

  auto table = copro.GetTable("hyperion");
  auto pub = table->GetSubTable("front")->GetRawTopic("observation").Publish(
      "hyperion.obs.v1", {.periodic = 0.005, .sendAll = true, .keepDuplicates = true});
  auto headingSub = table->GetSubTable("robot")->GetDoubleArrayTopic("heading").Subscribe(
      {}, {.pollStorage = 20, .sendAll = true, .keepDuplicates = true});
  auto r2cSub = table->GetSubTable("front")->GetDoubleArrayTopic("robot_to_camera").Subscribe({});
  std::this_thread::sleep_for(200ms);

  using P = hyperion::ObservationPacket;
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
  auto r2c = r2cSub.Get();
  CHECK(r2c.size() == 7);
  if (r2c.size() == 7) { NEAR(r2c[0], 0.3, 1e-12); NEAR(r2c[2], 0.5, 1e-12); }

  ntc::NetworkTableInstance::Destroy(copro);
  ntc::NetworkTableInstance::Destroy(robot);
}

int main() {
  TestDecode();
  TestTimeServer();
  TestNetworkTables();
  std::printf(g_failures ? "%d FAILURES\n" : "robotlib: all tests passed\n", g_failures);
  return g_failures ? 1 : 0;
}
