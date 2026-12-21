#include "core/threads.h"

#include <pthread.h>
#include <sched.h>
#include <sys/resource.h>
#include <sys/syscall.h>
#include <unistd.h>

#include <algorithm>

namespace orion {

std::vector<int> available_cpus() {
  // The process's CPU set, not the calling thread's: camera pipelines are (re)started from the
  // HTTP and status threads, which are pinned to the background (A55) cores. Asking with pid 0
  // would return that narrowed set, plan_cpus() would see "fewer than 8 CPUs" and skip pinning,
  // and the new pipeline threads would stay on the little cores they inherited. getpid() is the
  // main thread's id, and the main thread is never pinned.
  std::vector<int> out;
  cpu_set_t set;
  CPU_ZERO(&set);
  if (sched_getaffinity(getpid(), sizeof set, &set) == 0) {
    for (int i = 0; i < CPU_SETSIZE; ++i)
      if (CPU_ISSET(i, &set)) out.push_back(i);
  }
  if (out.empty()) {
    long n = sysconf(_SC_NPROCESSORS_ONLN);
    for (int i = 0; i < n; ++i) out.push_back(i);
  }
  return out;
}

int free_pipeline_index(const std::vector<int>& used) {
  int i = 0;
  while (std::find(used.begin(), used.end(), i) != used.end()) ++i;
  return i;
}

static std::vector<int> keep_existing(const std::vector<int>& want, const std::vector<int>& avail) {
  std::vector<int> out;
  for (int c : want)
    if (std::find(avail.begin(), avail.end(), c) != avail.end()) out.push_back(c);
  return out;
}

std::vector<int> background_cpus(const std::vector<int>& available) {
  if (available.size() < 8) return {};
  return keep_existing({0, 1, 2, 3}, available);
}

CpuPlan plan_cpus(int camera_index, const std::vector<int>& available,
                  const std::vector<int>& override_cpus) {
  CpuPlan p;
  p.background = background_cpus(available);
  if (!override_cpus.empty()) {
    p.pipeline = keep_existing(override_cpus, available);
    return p;
  }
  if (available.size() < 8) return p;   // small machine: let the scheduler decide
  std::vector<int> want;
  if (camera_index == 0) want = {4, 5};
  else if (camera_index == 1) want = {6, 7};
  else want = {4, 5, 6, 7};             // third+ camera shares the big cores
  p.pipeline = keep_existing(want, available);
  return p;
}

bool pin_current_thread(const std::vector<int>& cpus) {
  if (cpus.empty()) return false;
  cpu_set_t set;
  CPU_ZERO(&set);
  for (int c : cpus)
    if (c >= 0 && c < CPU_SETSIZE) CPU_SET(c, &set);
  return pthread_setaffinity_np(pthread_self(), sizeof set, &set) == 0;
}

bool try_set_fifo(int priority) {
  sched_param sp{};
  sp.sched_priority = priority;
  return pthread_setschedparam(pthread_self(), SCHED_FIFO, &sp) == 0;
}

void set_background_priority(int nice_inc) {
  // Linux: setpriority on a TID affects just that thread.
  pid_t tid = pid_t(syscall(SYS_gettid));
  int cur = getpriority(PRIO_PROCESS, id_t(tid));
  setpriority(PRIO_PROCESS, id_t(tid), std::min(19, cur + nice_inc));
}

void set_thread_name(const std::string& name) {
  pthread_setname_np(pthread_self(), name.substr(0, 15).c_str());
}

}  // namespace orion
