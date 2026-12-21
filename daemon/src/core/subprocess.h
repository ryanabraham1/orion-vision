// Runs a system command (tar, journalctl, orion-set-ip ...) and collects its output. For HTTP
// threads only: never call it from a camera pipeline.
#pragma once

#include <string>
#include <vector>

namespace orion {

struct RunResult {
  int exit_code = -1;      // -1: not started, killed by a signal or timed out
  bool timed_out = false;
  std::string output;      // stdout + stderr, the first `max_output` bytes
  std::string error;       // why there is no exit code
  bool ok() const { return exit_code == 0; }
};

/// `argv[0]` is looked up in PATH. No shell is involved. The child is killed after `timeout_ms`.
RunResult run_command(const std::vector<std::string>& argv, int timeout_ms, size_t max_output = 1u << 20);

}  // namespace orion
