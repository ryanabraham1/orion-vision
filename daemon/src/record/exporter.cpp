#include "record/exporter.h"

#include <fcntl.h>
#include <poll.h>
#include <pthread.h>
#include <sched.h>
#include <signal.h>
#include <spawn.h>
#include <sys/stat.h>
#include <sys/wait.h>
#include <unistd.h>

#include <algorithm>
#include <chrono>
#include <cstdlib>
#include <cstring>
#include <optional>
#include <sstream>

#include "core/fs.h"
#include "core/log.h"
#include "core/threads.h"
#include "core/time.h"

extern char** environ;

namespace orion {

namespace {

constexpr const char* kTmpSuffix = ".tmp.export";

std::string find_on_path(const std::string& name) {
  if (name.find('/') != std::string::npos) return ::access(name.c_str(), X_OK) == 0 ? name : "";
  const char* p = std::getenv("PATH");
  std::string path = p && *p ? p : "/usr/local/bin:/usr/bin:/bin";
  std::stringstream ss(path);
  std::string dir;
  while (std::getline(ss, dir, ':')) {
    if (dir.empty()) continue;
    std::string full = dir + "/" + name;
    struct stat st;
    if (::stat(full.c_str(), &st) == 0 && S_ISREG(st.st_mode) && ::access(full.c_str(), X_OK) == 0) return full;
  }
  return "";
}

/// Spawn `argv` with stdin from /dev/null and stdout/stderr on pipes. The daemon blocks some
/// signals in its threads and ignores SIGPIPE; the child gets an empty mask and default handlers
/// so SIGTERM ends it. Scheduling policy, CPU affinity and nice value are those of the calling
/// thread (Linux: inherited across clone/fork).
bool spawn(const std::vector<std::string>& argv, pid_t& pid, int& out_fd, int& err_fd, std::string& err) {
  int po[2], pe[2];
  if (::pipe2(po, O_CLOEXEC) != 0) {
    err = std::string("pipe: ") + std::strerror(errno);
    return false;
  }
  if (::pipe2(pe, O_CLOEXEC) != 0) {
    err = std::string("pipe: ") + std::strerror(errno);
    ::close(po[0]);
    ::close(po[1]);
    return false;
  }
  posix_spawn_file_actions_t fa;
  posix_spawn_file_actions_init(&fa);
  posix_spawn_file_actions_addopen(&fa, 0, "/dev/null", O_RDONLY, 0);
  posix_spawn_file_actions_adddup2(&fa, po[1], 1);
  posix_spawn_file_actions_adddup2(&fa, pe[1], 2);
  posix_spawnattr_t at;
  posix_spawnattr_init(&at);
  sigset_t none, defs;
  sigemptyset(&none);
  sigemptyset(&defs);
  for (int s : {SIGPIPE, SIGTERM, SIGINT, SIGHUP, SIGQUIT, SIGCHLD}) sigaddset(&defs, s);
  posix_spawnattr_setsigmask(&at, &none);
  posix_spawnattr_setsigdefault(&at, &defs);
  posix_spawnattr_setflags(&at, POSIX_SPAWN_SETSIGMASK | POSIX_SPAWN_SETSIGDEF);
  std::vector<char*> av;
  for (const auto& a : argv) av.push_back(const_cast<char*>(a.c_str()));
  av.push_back(nullptr);
  int rc = ::posix_spawn(&pid, av[0], &fa, &at, av.data(), environ);
  posix_spawn_file_actions_destroy(&fa);
  posix_spawnattr_destroy(&at);
  ::close(po[1]);
  ::close(pe[1]);
  if (rc != 0) {
    err = "cannot run " + argv[0] + ": " + std::strerror(rc);
    ::close(po[0]);
    ::close(pe[0]);
    return false;
  }
  out_fd = po[0];
  err_fd = pe[0];
  return true;
}

/// Run `argv` to completion (at most `timeout_ms`) and return its stdout; nullopt on failure.
std::optional<std::string> run_capture(const std::vector<std::string>& argv, int timeout_ms) {
  pid_t pid;
  int out, errfd;
  std::string err;
  if (!spawn(argv, pid, out, errfd, err)) return std::nullopt;
  std::string text;
  const int64_t deadline = mono_us() + int64_t(timeout_ms) * 1000;
  bool out_open = true, err_open = true;
  char buf[4096];
  while ((out_open || err_open) && mono_us() < deadline) {
    pollfd p[2] = {{out_open ? out : -1, POLLIN, 0}, {err_open ? errfd : -1, POLLIN, 0}};
    if (::poll(p, 2, 200) < 0 && errno != EINTR) break;
    if (out_open && (p[0].revents & (POLLIN | POLLHUP | POLLERR))) {
      ssize_t n = ::read(out, buf, sizeof buf);
      if (n > 0 && text.size() < (1u << 20)) text.append(buf, size_t(n));
      else if (n <= 0) out_open = false;
    }
    if (err_open && (p[1].revents & (POLLIN | POLLHUP | POLLERR))) {
      if (::read(errfd, buf, sizeof buf) <= 0) err_open = false;
    }
  }
  if (out_open || err_open) ::kill(pid, SIGKILL);
  ::close(out);
  ::close(errfd);
  int status = 0;
  while (::waitpid(pid, &status, 0) < 0 && errno == EINTR) {
  }
  if (!WIFEXITED(status) || WEXITSTATUS(status) != 0) return std::nullopt;
  return text;
}

std::string last_line(std::string s) {
  while (!s.empty() && (s.back() == '\n' || s.back() == '\r' || s.back() == ' ')) s.pop_back();
  auto p = s.find_last_of('\n');
  return p == std::string::npos ? s : s.substr(p + 1);
}

}  // namespace

std::string export_output_name(const std::string& video) {
  std::string stem = video.ends_with(".mkv") ? video.substr(0, video.size() - 4) : video;
  return stem + ".mp4";
}

std::vector<std::string> parse_h264_encoders(const std::string& out) {
  // Lines look like " V....D libx264              libx264 H.264 / AVC / MPEG-4 AVC ... (codec h264)".
  // Preference: the RK3588 hardware encoder (ffmpeg-rockchip builds), then x264, then OpenH264.
  static const char* kPreferred[] = {"h264_rkmpp", "libx264", "libopenh264"};
  std::vector<std::string> found;
  std::stringstream ss(out);
  std::string line;
  std::vector<std::string> names;
  while (std::getline(ss, line)) {
    std::stringstream ls(line);
    std::string flags, name;
    if (!(ls >> flags >> name)) continue;
    if (flags.size() != 6 || flags[0] != 'V') continue;
    names.push_back(name);
  }
  for (const char* want : kPreferred)
    if (std::find(names.begin(), names.end(), want) != names.end()) found.push_back(want);
  return found;
}

std::vector<std::string> export_ffmpeg_args(const std::string& ffmpeg, const std::string& in, const std::string& out,
                                            const std::string& encoder, int width, int height) {
  // H.264 needs even dimensions; pad by one pixel if needed. yuv420p (nv12 for the Rockchip
  // encoder) is what every player decodes; gray recordings come out as gray video.
  const bool rk = encoder == "h264_rkmpp";
  std::string vf = "pad=ceil(iw/2)*2:ceil(ih/2)*2,format=";
  vf += rk ? "nv12" : "yuv420p";
  std::vector<std::string> a = {ffmpeg, "-nostdin", "-hide_banner", "-loglevel", "error", "-nostats", "-y",
                                "-i", in, "-map", "0:v:0", "-an", "-sn", "-dn", "-vf", vf,
                                // keep every frame at its recorded time: no duplicated or dropped frames, and
                                // not rounded to 1/fps, the encoder's default time base
                                "-fps_mode", "passthrough", "-enc_time_base", "1:1000000", "-c:v", encoder};
  if (encoder == "libx264") {
    a.insert(a.end(), {"-preset", "veryfast", "-crf", "20", "-profile:v", "high"});
  } else {
    // ~0.1 bit per pixel at 30 fps: 1600x1304 -> 6.3 Mbit/s
    const double px = double(std::max(width, 64)) * double(std::max(height, 64));
    const int64_t bps = std::clamp(int64_t(px * 30 * 0.1), int64_t(2'000'000), int64_t(20'000'000));
    a.insert(a.end(), {"-b:v", std::to_string(bps)});
  }
  a.insert(a.end(), {"-f", "mp4", "-progress", "pipe:1", out});
  return a;
}

nlohmann::json export_state_json(const ExportState& s, const ExportSupport& sup) {
  return {{"state", s.state},
          {"recording", s.recording.empty() ? nlohmann::json(nullptr) : nlohmann::json(s.recording)},
          {"video", s.video.empty() ? nlohmann::json(nullptr) : nlohmann::json(s.video)},
          {"outputs", s.outputs},
          {"index", s.index},
          {"count", s.count},
          {"frame", s.frame},
          {"frames", s.frames},
          {"encoder", s.encoder.empty() ? nlohmann::json(nullptr) : nlohmann::json(s.encoder)},
          {"error", s.error.empty() ? nlohmann::json(nullptr) : nlohmann::json(s.error)},
          {"available", sup.available},
          {"unavailableReason", sup.available ? nlohmann::json(nullptr) : nlohmann::json(sup.reason)}};
}

VideoExporter::VideoExporter(std::string recordings_dir, std::function<bool()> paused_while)
    : dir_(std::move(recordings_dir)), paused_while_(std::move(paused_while)) {
  const char* env = std::getenv("ORION_FFMPEG");
  ffmpeg_ = env && *env ? env : "ffmpeg";
  // Partial outputs of an export cut by a crash or power loss.
  for (const auto& rec : fs::list_dir(dir_)) {
    const std::string d = dir_ + "/" + rec;
    if (!fs::is_dir(d)) continue;
    for (const auto& n : fs::list_dir(d))
      if (n.ends_with(kTmpSuffix)) ::unlink((d + "/" + n).c_str());
  }
}

VideoExporter::~VideoExporter() { stop(); }

void VideoExporter::set_ffmpeg(const std::string& path) {
  std::lock_guard lk(probe_mu_);
  ffmpeg_ = path;
  probed_ = false;
}

ExportSupport VideoExporter::support() {
  std::lock_guard lk(probe_mu_);
  return support_locked();
}

ExportSupport VideoExporter::support_locked() {
  if (probed_) return support_;
  probed_ = true;
  support_ = {};
  const std::string exe = find_on_path(ffmpeg_);
  if (exe.empty()) {
    support_.reason = "ffmpeg is not installed on the coprocessor (sudo apt install ffmpeg)";
    return support_;
  }
  support_.ffmpeg = exe;
  auto out = run_capture({exe, "-hide_banner", "-encoders"}, 10'000);
  if (!out) {
    support_.reason = "ffmpeg (" + exe + ") does not run";
    return support_;
  }
  support_.encoders = parse_h264_encoders(*out);
  if (support_.encoders.empty()) {
    support_.reason = "ffmpeg (" + exe + ") has no H.264 encoder (libx264, libopenh264 or h264_rkmpp)";
    return support_;
  }
  support_.available = true;
  std::string list;
  for (const auto& e : support_.encoders) list += (list.empty() ? "" : ", ") + e;
  log::info("mp4 export: {} ({})", exe, list);
  return support_;
}

bool VideoExporter::busy() const { return running_.load(); }

ExportState VideoExporter::state() const {
  std::lock_guard lk(mu_);
  return st_;
}

void VideoExporter::set(const std::function<void(ExportState&)>& f) {
  std::lock_guard lk(mu_);
  f(st_);
}

bool VideoExporter::start(const std::string& id, std::vector<ExportItem> items, std::string& err, int& http_code) {
  std::lock_guard op(op_mu_);
  if (running_.load()) {
    err = "an export is already running";
    http_code = 409;
    return false;
  }
  if (items.empty()) {
    err = "nothing to export";
    http_code = 400;
    return false;
  }
  ExportSupport sup = support();
  if (!sup.available) {
    err = sup.reason;
    http_code = 503;
    return false;
  }
  const std::string d = dir_ + "/" + id;
  // H.264 at ~6 Mbit/s is several times smaller than the Motion JPEG it comes from.
  int64_t estimate = 0;
  for (const auto& it : items) estimate += std::max<int64_t>(fs::file_size(d + "/" + it.video), 0) / 3;
  const int64_t free_b = fs::disk_space(d).free_bytes;
  const int64_t reserve_b = int64_t(reserve_mb_.load() * 1e6);
  if (free_b - estimate < reserve_b) {
    err = "not enough free disk space for the MP4 (needs about " + std::to_string(estimate / 1'000'000) +
          " MB above the recording reserve)";
    http_code = 507;
    return false;
  }
  if (th_.joinable()) th_.join();   // previous job, already finished
  cancel_ = false;
  running_ = true;
  set([&](ExportState& s) {
    s = {};
    s.state = "running";
    s.recording = id;
    s.count = int(items.size());
    s.video = items.front().video;
    s.frames = items.front().frames;
  });
  th_ = std::thread([this, id, items = std::move(items)]() mutable { job_loop(id, std::move(items)); });
  return true;
}

bool VideoExporter::cancel(const std::string& id) {
  if (!running_.load()) return false;
  if (!id.empty() && state().recording != id) return false;
  cancel_ = true;
  // Wait for the job to clean up (the child gets SIGTERM, then SIGKILL after 3 s).
  for (int i = 0; i < 100 && running_.load(); ++i) std::this_thread::sleep_for(std::chrono::milliseconds(50));
  return true;
}

void VideoExporter::stop() {
  std::lock_guard op(op_mu_);
  cancel_ = true;
  if (th_.joinable()) th_.join();
}

void VideoExporter::job_loop(std::string id, std::vector<ExportItem> items) {
  set_thread_name("export");
  // Never in the way of the vision pipeline: background cores, idle-only scheduling, nice 19.
  // ffmpeg inherits all three.
  pin_current_thread(background_cpus(available_cpus()));
  sched_param sp{};
  pthread_setschedparam(pthread_self(), SCHED_IDLE, &sp);
  set_background_priority(19);

  const std::string d = dir_ + "/" + id;
  const ExportSupport sup = support();
  std::vector<std::string> done;
  for (size_t i = 0; i < items.size(); ++i) {
    const ExportItem& it = items[i];
    set([&](ExportState& s) {
      s.index = int(i);
      s.video = it.video;
      s.frame = 0;
      s.frames = it.frames;
    });
    Run r = Run::Failed;
    std::string err;
    for (const auto& enc : sup.encoders) {
      set([&](ExportState& s) {
        s.encoder = enc;
        s.frame = 0;
      });
      std::string e;
      r = convert(d, it, enc, e);
      if (r == Run::Ok || r == Run::Canceled || r == Run::Fatal) {
        err = e;
        break;
      }
      log::warn("mp4 export {}/{} with {} failed: {}", id, it.video, enc, e);
      err = e;
    }
    if (r == Run::Canceled) {
      log::info("mp4 export {} cancelled", id);
      set([&](ExportState& s) {
        s.state = "canceled";
        s.outputs = done;
      });
      running_ = false;
      return;
    }
    if (r != Run::Ok) {
      log::error("mp4 export {}/{} failed: {}", id, it.video, err);
      set([&](ExportState& s) {
        s.state = "failed";
        s.error = err.empty() ? "ffmpeg failed" : err;
        s.outputs = done;
      });
      running_ = false;
      return;
    }
    done.push_back(it.output);
    log::info("mp4 export {}/{} -> {}", id, it.video, it.output);
    set([&](ExportState& s) { s.outputs = done; });
  }
  set([&](ExportState& s) {
    s.state = "done";
    s.frame = s.frames;
  });
  running_ = false;
}

VideoExporter::Run VideoExporter::convert(const std::string& d, const ExportItem& it, const std::string& encoder,
                                          std::string& err) {
  const std::string in = d + "/" + it.video, final_path = d + "/" + it.output, tmp = final_path + kTmpSuffix;
  if (!fs::exists(in)) {
    err = "video file is missing";
    return Run::Fatal;
  }
  const ExportSupport sup = support();
  pid_t pid;
  int out, errfd;
  if (!spawn(export_ffmpeg_args(sup.ffmpeg, in, tmp, encoder, it.width, it.height), pid, out, errfd, err)) {
    return Run::Fatal;
  }
  child_ = pid;
  std::string line_buf, err_tail;
  bool out_open = true, err_open = true, paused = false, term_sent = false, disk_full = false;
  int64_t term_at = 0, last_disk = 0;
  char buf[4096];
  while (out_open || err_open) {
    pollfd p[2] = {{out_open ? out : -1, POLLIN, 0}, {err_open ? errfd : -1, POLLIN, 0}};
    if (::poll(p, 2, 200) < 0 && errno != EINTR) break;
    if (out_open && (p[0].revents & (POLLIN | POLLHUP | POLLERR))) {
      ssize_t n = ::read(out, buf, sizeof buf);
      if (n <= 0) {
        out_open = false;
      } else {
        line_buf.append(buf, size_t(n));
        size_t nl;
        while ((nl = line_buf.find('\n')) != std::string::npos) {
          std::string line = line_buf.substr(0, nl);
          line_buf.erase(0, nl + 1);
          if (line.rfind("frame=", 0) == 0) {
            const int64_t f = std::atoll(line.c_str() + 6);
            set([&](ExportState& s) { s.frame = f; });
          }
        }
      }
    }
    if (err_open && (p[1].revents & (POLLIN | POLLHUP | POLLERR))) {
      ssize_t n = ::read(errfd, buf, sizeof buf);
      if (n <= 0) {
        err_open = false;
      } else {
        err_tail.append(buf, size_t(n));
        if (err_tail.size() > 4096) err_tail.erase(0, err_tail.size() - 4096);
      }
    }
    const int64_t now = mono_us();
    if ((cancel_.load() || disk_full) && !term_sent) {
      ::kill(pid, SIGCONT);
      ::kill(pid, SIGTERM);
      term_sent = true;
      term_at = now;
    } else if (term_sent && now - term_at > 3'000'000) {
      ::kill(pid, SIGKILL);
    }
    if (!term_sent) {
      const bool want_pause = paused_while_ && paused_while_();
      if (want_pause != paused) {
        ::kill(pid, want_pause ? SIGSTOP : SIGCONT);
        paused = want_pause;
        log::info("mp4 export {} while a recording runs", paused ? "paused" : "resumed");
        set([&](ExportState& s) { s.state = paused ? "paused" : "running"; });
      }
      if (!paused && now - last_disk > 1'000'000) {
        last_disk = now;
        if (fs::disk_space(d).free_bytes < int64_t(reserve_mb_.load() * 1e6)) disk_full = true;
      }
    }
  }
  ::close(out);
  ::close(errfd);
  if (paused) ::kill(pid, SIGCONT);
  int status = 0;
  while (::waitpid(pid, &status, 0) < 0 && errno == EINTR) {
  }
  child_ = -1;
  if (paused) set([&](ExportState& s) { s.state = "running"; });
  const bool ok = !term_sent && WIFEXITED(status) && WEXITSTATUS(status) == 0 && fs::file_size(tmp) > 0;
  if (!ok) {
    ::unlink(tmp.c_str());
    if (cancel_.load()) return Run::Canceled;
    if (disk_full) {
      err = "stopped: free disk space fell below the recording reserve";
      return Run::Fatal;
    }
    err = last_line(err_tail);
    if (err.empty())
      err = WIFSIGNALED(status) ? "ffmpeg was killed (signal " + std::to_string(WTERMSIG(status)) + ")"
                                : "ffmpeg exited with status " + std::to_string(WEXITSTATUS(status));
    return Run::Failed;
  }
  if (::rename(tmp.c_str(), final_path.c_str()) != 0) {
    err = std::string("cannot rename the MP4: ") + std::strerror(errno);
    ::unlink(tmp.c_str());
    return Run::Fatal;
  }
  return Run::Ok;
}

}  // namespace orion
