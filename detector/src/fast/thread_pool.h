// Persistent worker pool for one detector. Threads are created once (configure), never per frame.
// run() executes `ntasks` tasks with dynamic scheduling on the caller + workers and returns when
// all are done. No heap allocation per run().
#pragma once

#include <atomic>
#include <condition_variable>
#include <cstdint>
#include <mutex>
#include <thread>
#include <vector>

namespace hyperion::detail {

class ThreadPool {
 public:
  ThreadPool() = default;
  ~ThreadPool();
  ThreadPool(const ThreadPool&) = delete;
  ThreadPool& operator=(const ThreadPool&) = delete;

  /// (Re)create with `nthreads` total participants (caller included). cpus: optional pinning,
  /// cpus[i % size] for participant i (the caller is pinned too while inside run()? no — the
  /// caller's affinity is left alone; only workers are pinned).
  void configure(int nthreads, const std::vector<int>& cpus);
  int size() const { return nthreads_; }

  template <class F>
  void run(int ntasks, F&& f) {
    if (ntasks <= 0) return;
    if (nthreads_ <= 1 || ntasks == 1) {
      for (int i = 0; i < ntasks; ++i) f(i, 0);
      return;
    }
    run_impl(ntasks, &invoke<F>, &f);
  }

 private:
  using Fn = void (*)(void* ctx, int task, int worker);
  template <class F>
  static void invoke(void* ctx, int task, int worker) {
    (*static_cast<F*>(ctx))(task, worker);
  }
  void run_impl(int ntasks, Fn fn, void* ctx);
  void worker_main(int idx, uint64_t first_generation);
  void work(int worker);
  void shutdown();

  int nthreads_ = 1;
  std::vector<std::thread> threads_;
  std::mutex mu_;
  std::condition_variable cv_;
  std::atomic<uint64_t> generation_{0};
  std::atomic<int> next_task_{0};
  std::atomic<int> pending_workers_{0};
  int ntasks_ = 0;
  Fn fn_ = nullptr;
  void* ctx_ = nullptr;
  bool stop_ = false;
};

}  // namespace hyperion::detail
