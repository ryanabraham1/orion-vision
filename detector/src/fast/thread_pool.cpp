#include "fast/thread_pool.h"

#include <chrono>

#if defined(__linux__)
#include <pthread.h>
#include <sched.h>
#endif

namespace hyperion::detail {

ThreadPool::~ThreadPool() { shutdown(); }

void ThreadPool::shutdown() {
  {
    std::lock_guard<std::mutex> lk(mu_);
    stop_ = true;
    generation_.fetch_add(1, std::memory_order_release);
  }
  cv_.notify_all();
  for (auto& t : threads_) t.join();
  threads_.clear();
  stop_ = false;
}

void ThreadPool::configure(int nthreads, const std::vector<int>& cpus) {
  shutdown();
  nthreads_ = nthreads < 1 ? 1 : (nthreads > 64 ? 64 : nthreads);
  // New workers must only react to generations published after they exist. (Starting them at
  // 0 made a re-created pool's workers run a stale "generation" at once: they read the previous
  // run's task state and decremented pending_workers_, racing with the next run_impl(); found
  // by ThreadSanitizer in tests/test_robust_api.cpp, set_config() changing the thread count.)
  const uint64_t g0 = generation_.load(std::memory_order_acquire);
  for (int i = 1; i < nthreads_; ++i) {
    threads_.emplace_back([this, i, g0] { worker_main(i, g0); });
#if defined(__linux__)
    if (!cpus.empty()) {
      cpu_set_t set;
      CPU_ZERO(&set);
      const int cpu = cpus[static_cast<size_t>(i) % cpus.size()];
      if (cpu >= 0 && cpu < CPU_SETSIZE) {
        CPU_SET(cpu, &set);
        pthread_setaffinity_np(threads_.back().native_handle(), sizeof(set), &set);  // best effort
      }
    }
#else
    (void)cpus;
#endif
  }
}

void ThreadPool::work(int worker) {
  for (;;) {
    const int t = next_task_.fetch_add(1, std::memory_order_relaxed);
    if (t >= ntasks_) break;
    fn_(ctx_, t, worker);
  }
}

void ThreadPool::worker_main(int idx, uint64_t seen) {
  for (;;) {
    // Spin briefly (frames arrive every ~16 ms but phases within a frame are back to back), then
    // sleep on the condition variable.
    uint64_t g = generation_.load(std::memory_order_acquire);
    const auto spin_until = std::chrono::steady_clock::now() + std::chrono::microseconds(200);
    while (g == seen && std::chrono::steady_clock::now() < spin_until) {
#if defined(__x86_64__)
      __builtin_ia32_pause();
#elif defined(__aarch64__)
      asm volatile("yield");
#endif
      g = generation_.load(std::memory_order_acquire);
    }
    if (g == seen) {
      std::unique_lock<std::mutex> lk(mu_);
      cv_.wait(lk, [&] { return generation_.load(std::memory_order_acquire) != seen; });
      g = generation_.load(std::memory_order_acquire);
    }
    seen = g;
    {
      std::lock_guard<std::mutex> lk(mu_);
      if (stop_) return;
    }
    work(idx);
    pending_workers_.fetch_sub(1, std::memory_order_acq_rel);
  }
}

void ThreadPool::run_impl(int ntasks, Fn fn, void* ctx) {
  {
    std::lock_guard<std::mutex> lk(mu_);
    fn_ = fn;
    ctx_ = ctx;
    ntasks_ = ntasks;
    next_task_.store(0, std::memory_order_relaxed);
    pending_workers_.store(nthreads_ - 1, std::memory_order_relaxed);
    generation_.fetch_add(1, std::memory_order_release);
  }
  cv_.notify_all();
  work(0);
  while (pending_workers_.load(std::memory_order_acquire) != 0) {
#if defined(__x86_64__)
    __builtin_ia32_pause();
#elif defined(__aarch64__)
    asm volatile("yield");
#endif
  }
}

}  // namespace hyperion::detail
