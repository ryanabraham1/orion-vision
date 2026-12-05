// Thread placement: CPU affinity plan, SCHED_FIFO when permitted, low-priority background threads.
#pragma once

#include <string>
#include <vector>

namespace orion {

/// CPUs this process may run on (the main thread's affinity), sorted. Independent of the calling
/// thread's own pinning, so it is safe to call from a thread pinned to the background cores.
std::vector<int> available_cpus();

/// CPU-plan slot for a camera pipeline being created: the lowest index no running pipeline uses
/// (slot 0 -> CPUs 4,5, slot 1 -> 6,7 on an RK3588). Slots must not follow the sorted order of
/// camera ids: a camera added while others run would otherwise share a running camera's cores.
int free_pipeline_index(const std::vector<int>& used);

struct CpuPlan {
  std::vector<int> pipeline;     // camera capture/decode/detect/pose/publish threads
  std::vector<int> background;   // HTTP, preview, recording, NT I/O
};

/// Default plan from docs/ARCHITECTURE.md: camera 0 -> CPUs 4,5; camera 1 -> 6,7; everything else
/// -> 0-3. Degrades gracefully: CPUs that do not exist are dropped; with fewer than 8 CPUs no
/// pinning is done at all (empty sets mean "don't pin"). `override_cpus` (from the camera
/// config) wins when non-empty.
CpuPlan plan_cpus(int camera_index, const std::vector<int>& available,
                  const std::vector<int>& override_cpus = {});
std::vector<int> background_cpus(const std::vector<int>& available);

/// Pin the calling thread. Returns false (and leaves affinity unchanged) if none of the CPUs exist.
bool pin_current_thread(const std::vector<int>& cpus);
/// Try SCHED_FIFO at `priority` for the calling thread. Returns false if not permitted.
bool try_set_fifo(int priority);
/// Lower the calling thread's priority (nice +n) for background work.
void set_background_priority(int nice_inc = 10);
void set_thread_name(const std::string& name);

}  // namespace orion
