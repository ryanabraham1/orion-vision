// Test-only storage fault hooks (set through /api/v1/debug/fault when the daemon runs with
// --enable-fault-injection). They let the fault suite exercise ENOSPC / near-full-disk paths
// without root (no loop-mounted tiny filesystem). Default: inactive, zero cost (one relaxed load).
#pragma once

#include <atomic>
#include <cstdint>

namespace orion::fault_hooks {

/// When true, file writes in the data dir (atomic_write, recording writes) fail with ENOSPC.
inline std::atomic<bool> enospc{false};
/// When >= 0, disk_space() reports this many free MB instead of the real value.
inline std::atomic<int64_t> disk_free_mb{-1};
/// When >= 0, disk_space(path) pretends to be a disk of this many MB that holds only `path`, so that
/// deleting files there frees space (unit tests).
inline std::atomic<int64_t> disk_size_mb{-1};

}  // namespace orion::fault_hooks
