// hyperiond — Hyperion Vision coprocessor daemon.
#include <signal.h>
#include <unistd.h>

#include <cstdio>
#include <cstdlib>
#include <cstring>
#include <string>
#include <vector>

#include <opencv2/core.hpp>

#include "app/app.h"
#include "camera/fault.h"
#include "core/log.h"
#include "core/time.h"
#include "decode/yuv.h"
#include "http/assets.h"
#include "http/http_server.h"
#include "hyperion/detector.h"
#include "hyperion_version.h"

using namespace hyperion;

static void usage() {
  std::printf(
      "Usage: hyperiond [options]\n"
      "  --data-dir DIR             data directory (default ./run; production /var/lib/hyperion)\n"
      "  --http-port N              HTTP API / dashboard port (default 5800)\n"
      "  --bind ADDR                listen address (default 0.0.0.0)\n"
      "  --log-level LEVEL          debug | info | warn | error (default info)\n"
      "  --enable-fault-injection   TEST ONLY: enable the fault: source wrapper and /api/v1/debug/fault\n"
      "  --version                  print version and exit\n"
      "  --help                     this text\n");
}

int main(int argc, char** argv) {
  AppOptions opt;
  for (int i = 0; i < argc; ++i) opt.argv.emplace_back(argv[i]);
  for (int i = 1; i < argc; ++i) {
    std::string a = argv[i];
    auto need = [&](const char* what) -> std::string {
      if (i + 1 >= argc) {
        std::fprintf(stderr, "hyperiond: %s needs a value\n", what);
        std::exit(2);
      }
      return argv[++i];
    };
    auto eq = a.find('=');
    std::string key = eq == std::string::npos ? a : a.substr(0, eq);
    auto value = [&](const char* what) { return eq == std::string::npos ? need(what) : a.substr(eq + 1); };
    if (key == "--data-dir") {
      opt.data_dir = value("--data-dir");
    } else if (key == "--http-port") {
      std::string v = value("--http-port");
      char* end = nullptr;
      long p = std::strtol(v.c_str(), &end, 10);
      if (v.empty() || *end || p < 0 || p > 65535) {
        std::fprintf(stderr, "hyperiond: invalid port '%s'\n", v.c_str());
        return 2;
      }
      opt.http_port = int(p);
    } else if (key == "--bind") {
      opt.bind = value("--bind");
    } else if (key == "--log-level") {
      LogLevel l;
      std::string v = value("--log-level");
      if (!parse_log_level(v, l)) {
        std::fprintf(stderr, "hyperiond: invalid log level '%s'\n", v.c_str());
        return 2;
      }
      log::set_level(l);
    } else if (key == "--enable-fault-injection") {
      opt.fault_injection = true;
    } else if (key == "--version") {
      std::printf("hyperiond %s (%s) detector-simd=%s yuv=%s dashboard=%s\n", HYPERION_VERSION, HYPERION_GIT_SHA,
                  Detector::simd_backend(), yuv_backend(), assets::kDashboardSource);
      return 0;
    } else if (key == "--help" || key == "-h") {
      usage();
      return 0;
    } else {
      std::fprintf(stderr, "hyperiond: unknown option '%s'\n", a.c_str());
      usage();
      return 2;
    }
  }

  // Signals are handled synchronously by the main thread only.
  sigset_t set;
  sigemptyset(&set);
  sigaddset(&set, SIGINT);
  sigaddset(&set, SIGTERM);
  sigaddset(&set, SIGHUP);
  pthread_sigmask(SIG_BLOCK, &set, nullptr);
  signal(SIGPIPE, SIG_IGN);

  cv::setNumThreads(0);   // OpenCV must never spawn its own pool on the pipeline cores
  if (opt.fault_injection) {
    FaultRegistry::instance().enable(true);
    log::warn("FAULT INJECTION ENABLED (--enable-fault-injection): test builds only");
  }

  App app(opt);
  std::string err;
  if (!app.start(err)) {
    log::error("startup failed: {}", err);
    return 1;
  }
  HttpServer http(app);
  if (!http.start(opt.bind, opt.http_port, err)) {
    log::error("{}", err);
    app.stop();
    return 1;
  }

  while (!app.shutdown_requested()) {
    timespec ts{0, 100'000'000};
    int sig = sigtimedwait(&set, nullptr, &ts);
    if (sig == SIGINT || sig == SIGTERM) {
      log::info("signal {} received, shutting down", sig == SIGINT ? "SIGINT" : "SIGTERM");
      break;
    }
    if (sig == SIGHUP) log::info("SIGHUP ignored (use the API to reload)");
  }
  const bool restart = app.restart_requested();
  if (restart) usleep(300'000);   // let the 202 response go out
  http.stop();
  app.stop();
  log::info("hyperiond stopped");
  if (restart) {
    std::vector<char*> args;
    for (auto& a : opt.argv) args.push_back(a.data());
    args.push_back(nullptr);
    pthread_sigmask(SIG_UNBLOCK, &set, nullptr);
    ::execv("/proc/self/exe", args.data());
    log::error("restart failed: execv: {}", std::strerror(errno));
    return 1;
  }
  return 0;
}
