#include "core/subprocess.h"

#include <fcntl.h>
#include <poll.h>
#include <signal.h>
#include <spawn.h>
#include <sys/wait.h>
#include <unistd.h>

#include <algorithm>
#include <cstring>

#include "core/time.h"

extern char** environ;

namespace orion {

RunResult run_command(const std::vector<std::string>& argv, int timeout_ms, size_t max_output) {
  RunResult r;
  if (argv.empty()) {
    r.error = "no command";
    return r;
  }
  int pipe_fd[2];
  if (::pipe2(pipe_fd, O_CLOEXEC) != 0) {
    r.error = std::string("pipe: ") + std::strerror(errno);
    return r;
  }
  posix_spawn_file_actions_t fa;
  posix_spawn_file_actions_init(&fa);
  posix_spawn_file_actions_addopen(&fa, 0, "/dev/null", O_RDONLY, 0);
  posix_spawn_file_actions_adddup2(&fa, pipe_fd[1], 1);
  posix_spawn_file_actions_adddup2(&fa, pipe_fd[1], 2);
  // The daemon blocks signals and ignores SIGPIPE: give the child a clean slate, and its own
  // process group so that a timeout also kills what it started.
  posix_spawnattr_t at;
  posix_spawnattr_init(&at);
  sigset_t none, defs;
  sigemptyset(&none);
  sigemptyset(&defs);
  for (int s : {SIGPIPE, SIGTERM, SIGINT, SIGHUP, SIGQUIT, SIGCHLD}) sigaddset(&defs, s);
  posix_spawnattr_setsigmask(&at, &none);
  posix_spawnattr_setsigdefault(&at, &defs);
  posix_spawnattr_setpgroup(&at, 0);
  posix_spawnattr_setflags(&at, POSIX_SPAWN_SETSIGMASK | POSIX_SPAWN_SETSIGDEF | POSIX_SPAWN_SETPGROUP);
  std::vector<char*> args;
  for (const auto& a : argv) args.push_back(const_cast<char*>(a.c_str()));
  args.push_back(nullptr);
  pid_t pid = -1;
  const int rc = ::posix_spawnp(&pid, args[0], &fa, &at, args.data(), environ);
  posix_spawn_file_actions_destroy(&fa);
  posix_spawnattr_destroy(&at);
  ::close(pipe_fd[1]);
  if (rc != 0) {
    ::close(pipe_fd[0]);
    r.error = "cannot run " + argv[0] + ": " + std::strerror(rc);
    return r;
  }
  const int64_t deadline = mono_us() + int64_t(timeout_ms) * 1000;
  char buf[16384];
  for (;;) {
    const int64_t left = deadline - mono_us();
    if (left <= 0) {
      r.timed_out = true;
      break;
    }
    pollfd p{pipe_fd[0], POLLIN, 0};
    if (::poll(&p, 1, int(std::min<int64_t>(left / 1000 + 1, 1000))) <= 0) continue;
    const ssize_t n = ::read(pipe_fd[0], buf, sizeof buf);
    if (n < 0 && errno == EINTR) continue;
    if (n <= 0) break;   // every writer is gone
    if (r.output.size() < max_output) r.output.append(buf, std::min(size_t(n), max_output - r.output.size()));
  }
  ::close(pipe_fd[0]);
  int status = 0;
  // The output ended; the process itself normally follows at once.
  while (!r.timed_out) {
    const pid_t w = ::waitpid(pid, &status, WNOHANG);
    if (w == pid) break;
    if (w < 0 && errno != EINTR) break;
    if (mono_us() > deadline) r.timed_out = true;
    else ::usleep(2000);
  }
  if (r.timed_out) {
    ::kill(-pid, SIGKILL);
    ::waitpid(pid, &status, 0);
    r.error = argv[0] + " did not finish in " + std::to_string(timeout_ms / 1000) + " s";
  } else if (WIFEXITED(status)) {
    r.exit_code = WEXITSTATUS(status);
  } else {
    r.error = argv[0] + " was killed by signal " + std::to_string(WIFSIGNALED(status) ? WTERMSIG(status) : 0);
  }
  return r;
}

}  // namespace orion
