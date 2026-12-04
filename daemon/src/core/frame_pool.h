// Fixed pool of reference-counted image buffers. Allocated once per stream; acquire/release
// never touch the heap, so the steady-state pipeline performs no allocation.
#pragma once

#include <atomic>
#include <cstdint>
#include <cstdlib>
#include <cstring>
#include <memory>
#include <vector>

namespace hyperion {

enum class PixelFormat : uint8_t { Unknown, GREY, YUYV, UYVY, NV12, MJPG };

/// Metadata carried with every frame through the pipeline. All times CLOCK_MONOTONIC µs.
struct FrameMeta {
  uint32_t seq = 0;             // camera frame sequence (gaps = dropped by driver/source)
  int width = 0, height = 0, stride = 0;
  PixelFormat format = PixelFormat::GREY;
  int64_t t_kernel_us = 0;      // driver buffer timestamp (or fallback)
  int64_t t_dequeue_us = 0;     // when userspace got the buffer
  int64_t t_capture_us = 0;     // mid-exposure capture instant (see ARCHITECTURE)
  int64_t t_decoded_us = 0;
  int32_t exposure_us = 0;
  bool kernel_timestamp = true;
  uint32_t decode_us = 0;
  size_t bytes = 0;             // used bytes (compressed size for MJPG)
};

class FramePool;

struct FrameBuf {
  FramePool* pool = nullptr;
  uint8_t* data = nullptr;
  size_t capacity = 0;
  FrameMeta meta;
  // Optional external memory (e.g. a V4L2 mmap buffer used zero-copy).
  const uint8_t* ext_data = nullptr;
  void (*ext_release)(void* ctx, int index) = nullptr;
  void* ext_ctx = nullptr;
  int ext_index = -1;
  std::atomic<int> refs{0};

  const uint8_t* pixels() const { return ext_data ? ext_data : data; }
};

/// Intrusive smart handle; copying increments the refcount (no allocation).
class FrameRef {
 public:
  FrameRef() = default;
  explicit FrameRef(FrameBuf* b) : b_(b) {}   // adopts one reference
  FrameRef(const FrameRef& o) : b_(o.b_) {
    if (b_) b_->refs.fetch_add(1, std::memory_order_relaxed);
  }
  FrameRef(FrameRef&& o) noexcept : b_(o.b_) { o.b_ = nullptr; }
  FrameRef& operator=(const FrameRef& o) {
    if (this != &o) {
      FrameRef tmp(o);
      std::swap(b_, tmp.b_);
    }
    return *this;
  }
  FrameRef& operator=(FrameRef&& o) noexcept {
    if (this != &o) {
      reset();
      b_ = o.b_;
      o.b_ = nullptr;
    }
    return *this;
  }
  ~FrameRef() { reset(); }
  void reset();
  explicit operator bool() const { return b_ != nullptr; }
  FrameBuf* operator->() const { return b_; }
  FrameBuf* get() const { return b_; }

 private:
  FrameBuf* b_ = nullptr;
};

class FramePool {
 public:
  FramePool() = default;
  FramePool(const FramePool&) = delete;
  FramePool& operator=(const FramePool&) = delete;

  /// Allocate `count` buffers of `bytes` each (+64 bytes SIMD over-read padding, 64-byte aligned).
  void init(size_t count, size_t bytes) {
    free_all();
    bufs_ = std::make_unique<FrameBuf[]>(count);
    count_ = count;
    for (size_t i = 0; i < count; ++i) {
      size_t cap = (bytes + 64 + 63) & ~size_t(63);
      bufs_[i].data = static_cast<uint8_t*>(std::aligned_alloc(64, cap));
      std::memset(bufs_[i].data, 0, cap);
      bufs_[i].capacity = bytes;
      bufs_[i].pool = this;
    }
  }
  ~FramePool() { free_all(); }

  /// Returns an empty ref if every buffer is in use (caller drops the frame).
  FrameRef acquire() {
    for (size_t k = 0; k < count_; ++k) {
      size_t i = (next_ + k) % count_;
      int expected = 0;
      if (bufs_[i].refs.compare_exchange_strong(expected, 1, std::memory_order_acquire)) {
        next_ = (i + 1) % count_;
        FrameBuf& b = bufs_[i];
        b.ext_data = nullptr;
        b.ext_release = nullptr;
        b.ext_ctx = nullptr;
        b.ext_index = -1;
        b.meta = FrameMeta{};
        return FrameRef(&b);
      }
    }
    exhausted_.fetch_add(1, std::memory_order_relaxed);
    return FrameRef();
  }
  size_t size() const { return count_; }
  size_t buffer_bytes() const { return count_ ? bufs_[0].capacity : 0; }
  uint64_t exhausted() const { return exhausted_.load(); }
  size_t in_use() const {
    size_t n = 0;
    for (size_t i = 0; i < count_; ++i) n += bufs_[i].refs.load() != 0;
    return n;
  }

 private:
  void free_all() {
    for (size_t i = 0; i < count_; ++i) std::free(bufs_[i].data);
    bufs_.reset();
    count_ = 0;
  }
  std::unique_ptr<FrameBuf[]> bufs_;
  size_t count_ = 0;
  size_t next_ = 0;
  std::atomic<uint64_t> exhausted_{0};
};

inline void FrameRef::reset() {
  if (!b_) return;
  // The count must not reach 0 before the external buffer is released: at 0 the pool may hand
  // the FrameBuf to the capture thread, which rewrites ext_* (TSan-found race). A holder that
  // sees 1 is the sole owner (new references come only from existing ones, or from acquire()
  // at 0), so it cleans up and then publishes the buffer as free.
  int r = b_->refs.load(std::memory_order_acquire);
  for (;;) {
    if (r == 1) {
      if (b_->ext_release) {
        auto fn = b_->ext_release;
        b_->ext_release = nullptr;
        fn(b_->ext_ctx, b_->ext_index);
      }
      b_->refs.store(0, std::memory_order_release);
      break;
    }
    if (b_->refs.compare_exchange_weak(r, r - 1, std::memory_order_acq_rel, std::memory_order_acquire)) break;
  }
  b_ = nullptr;
}

}  // namespace hyperion
