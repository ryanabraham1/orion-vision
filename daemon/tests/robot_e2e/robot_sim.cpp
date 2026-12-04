// Simulated robot program for the robot end-to-end test (daemon/tests/robot_e2e/run.py).
//
// It is what a team's robot code does with robotlib: it runs the NT server (as the roboRIO /
// SystemCore does), creates HyperionRobotState (which starts the UDP time server) and a
// HyperionCamera, publishes the gyro heading, enabled state, match name and robot-to-camera
// transform, and reads observations every 20 ms loop. Built against real WPILib 2026 and 2027.
//
//   robot_sim <nt-port> <camera-nickname>
//
// stdin, one command per line (driven by run.py):
//   heading <yaw rad> <yaw rate rad/s>   SetHeading(), stamped ntc::Now() like a real robot loop
//   flush 0|1                            also NetworkTableInstance::Flush() after each SetHeading
//                                        (ntcore's server otherwise sends to clients every 100 ms)
//   enabled 0|1                          SetEnabled()
//   match <name>                         SetMatch()
//   r2c x y z qw qx qy qz                HyperionCamera::SetRobotToCamera()
//   offset                               prints ntc::Now() - CLOCK_MONOTONIC (µs, bracketed)
//   quit
// stdout, JSON lines:
//   {"hello":1,"udpPort":…,"epoch":…}
//   {"offset":…,"spread":…}
//   {"obs":{…}}   one per frame from HyperionCamera::ReadAll(), plus "accepted" = DefaultFilter
//   {"stats":{…}} once per second: pings answered, dropped / malformed packets, connected, fps
#include <time.h>
#include <unistd.h>

#include <atomic>
#include <cstdint>
#include <cstdlib>
#include <chrono>
#include <cstdio>
#include <iostream>
#include <mutex>
#include <sstream>
#include <string>
#include <thread>

#include "hyperion/Hyperion.h"

namespace un = hyperion::un;

namespace {

std::mutex g_out;

void emit(const std::string& s) {
  std::lock_guard lk{g_out};
  std::fwrite(s.data(), 1, s.size(), stdout);
  std::fputc('\n', stdout);
  std::fflush(stdout);
}

int64_t mono_us() {
  timespec ts{};
  clock_gettime(CLOCK_MONOTONIC, &ts);
  return int64_t{ts.tv_sec} * 1'000'000 + ts.tv_nsec / 1000;
}

std::string obs_json(const hyperion::HyperionObservation& o) {
  char buf[1024];
  const auto& p = o.robotPose;
  const auto& q = p.Rotation().GetQuaternion();
  std::snprintf(buf, sizeof buf,
                "{\"obs\":{\"camera\":\"%s\",\"tsUs\":%.0f,\"seq\":%u,\"latencyUs\":%.0f,"
                "\"timeSynced\":%d,\"poseValid\":%d,\"multiTag\":%d,\"headingConstrained\":%d,"
                "\"calibrated\":%d,\"accepted\":%d,\"x\":%.6f,\"y\":%.6f,\"z\":%.6f,"
                "\"qw\":%.9f,\"qx\":%.9f,\"qy\":%.9f,\"qz\":%.9f,\"yaw\":%.9f,\"tagsUsed\":%d,"
                "\"tags\":%zu,\"std\":[%g,%g,%g]}}",
                o.camera.c_str(), un::microsecond_t{o.timestamp}.value(), o.frameSeq,
                un::microsecond_t{o.latency}.value(), o.timeSynced, o.poseValid, o.multiTag,
                o.headingConstrained, o.calibrated,
                hyperion::HyperionCamera::DefaultFilter(o), p.X().value(), p.Y().value(),
                p.Z().value(), q.W(), q.X(), q.Y(), q.Z(), p.Rotation().Z().value(), o.tagsUsed,
                o.tags.size(), o.stdX, o.stdY, o.stdTheta);
  return buf;
}

}  // namespace

int main(int argc, char** argv) {
  if (argc != 3) {
    std::fprintf(stderr, "usage: %s <nt-port> <camera-nickname>\n", argv[0]);
    return 2;
  }
  const int ntPort = std::atoi(argv[1]);
  const std::string nick = argv[2];
  namespace ntc = hyperion::ntc;
  namespace geo = hyperion::geo;

  auto inst = ntc::NetworkTableInstance::Create();
  std::string persist = "/tmp/hyperion-robot-sim-" + std::to_string(::getpid()) + ".json";
#if HYPERION_WPILIB_2027
  inst.StartServer(persist, "127.0.0.1", "", ntPort);
#else
  inst.StartServer(persist, "127.0.0.1", 0, ntPort);
#endif
  {
    // Time server on a free port (a real robot uses 5809); the daemon is pointed at it with
    // HYPERION_TIMESYNC_PORT.
    hyperion::HyperionRobotState robot{inst, 0};
    hyperion::HyperionCamera camera{inst, nick};
    const auto* ts = robot.GetTimeServer();
    if (!ts || !ts->IsRunning()) {
      std::fprintf(stderr, "time server did not start\n");
      return 1;
    }
    emit("{\"hello\":1,\"udpPort\":" + std::to_string(ts->GetPort()) +
         ",\"epoch\":" + std::to_string(ts->GetEpoch()) + ",\"wpilib\":" +
         (HYPERION_WPILIB_2027 ? "2027" : "2026") + "}");

    std::atomic<bool> stop{false};
    int flushHeading = 0;
    std::mutex mu;  // robot code is single-threaded; the stdin reader takes this lock
    std::thread loop{[&] {
      auto next = std::chrono::steady_clock::now();
      int tick = 0;
      while (!stop) {
        next += std::chrono::milliseconds(20);
        std::this_thread::sleep_until(next);
        std::lock_guard lk{mu};
        for (const auto& o : camera.ReadAll()) emit(obs_json(o));
        if (++tick % 50 == 0) {
          char buf[256];
          std::snprintf(buf, sizeof buf,
                        "{\"stats\":{\"pings\":%llu,\"dropped\":%llu,\"malformed\":%llu,"
                        "\"connected\":%d,\"fps\":%.1f,\"latencyMs\":%.2f}}",
                        static_cast<unsigned long long>(ts->GetPingCount()),
                        static_cast<unsigned long long>(camera.GetDroppedFrames()),
                        static_cast<unsigned long long>(camera.GetMalformedPackets()),
                        camera.IsConnected(), camera.GetFps(), camera.GetLatency().value());
          emit(buf);
        }
      }
    }};

    std::string line;
    while (std::getline(std::cin, line)) {
      std::istringstream in{line};
      std::string cmd;
      in >> cmd;
      if (cmd == "quit") break;
      std::lock_guard lk{mu};
      if (cmd == "heading") {
        double yaw = 0, rate = 0;
        in >> yaw >> rate;
        robot.SetHeading(geo::Rotation2d{un::radian_t{yaw}}, un::radians_per_second_t{rate});
        if (flushHeading) inst.Flush();
      } else if (cmd == "flush") {
        in >> flushHeading;
      } else if (cmd == "enabled") {
        int e = 0;
        in >> e;
        robot.SetEnabled(e != 0);
      } else if (cmd == "match") {
        std::string m;
        in >> m;
        robot.SetMatch(m);
      } else if (cmd == "r2c") {
        double x, y, z, qw, qx, qy, qz;
        in >> x >> y >> z >> qw >> qx >> qy >> qz;
        camera.SetRobotToCamera(geo::Transform3d{
            geo::Translation3d{un::meter_t{x}, un::meter_t{y}, un::meter_t{z}},
            geo::Rotation3d{geo::Quaternion{qw, qx, qy, qz}}});
      } else if (cmd == "offset") {
        int64_t best = INT64_MAX, off = 0;
        for (int i = 0; i < 200; ++i) {
          int64_t a = mono_us();
          int64_t n = ntc::Now();
          int64_t b = mono_us();
          if (b - a < best) {
            best = b - a;
            off = n - (a + b) / 2;
          }
        }
        emit("{\"offset\":" + std::to_string(off) + ",\"spread\":" + std::to_string(best) + "}");
      }
    }
    stop = true;
    loop.join();
  }
  inst.StopServer();
  ntc::NetworkTableInstance::Destroy(inst);
  std::remove(persist.c_str());
  return 0;
}
