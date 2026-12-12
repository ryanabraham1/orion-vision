// Client side of the orion-npu worker protocol (npu/include/orion/npu_protocol.h).
//
// oriond is a static musl binary and cannot load Rockchip's glibc runtime library itself, so each
// model instance runs in a small worker process. NpuWorker starts one, talks to it over a
// SOCK_SEQPACKET pair and shares the input image and the output tensors with it through a memfd.
#pragma once

#include <sys/types.h>

#include <cstdint>
#include <mutex>
#include <optional>
#include <string>
#include <vector>

namespace orion::objdet {

enum class TensorType : int { Float32 = 0, Float16 = 1, Int8 = 2, UInt8 = 3 };
enum class TensorFormat : int { NCHW = 0, NHWC = 1, Other = 2 };

/// One output tensor as the worker delivers it on every run.
struct NpuTensor {
  std::string name;
  std::vector<int> dims;                // as the runtime reports them
  TensorFormat fmt = TensorFormat::NCHW;
  TensorType type = TensorType::Int8;   // element type of `data`
  bool quantized = false;               // affine: real = (q - zp) * scale
  int zp = 0;
  float scale = 1.0f;
  const uint8_t* data = nullptr;        // in the shared memory; rewritten by every run()
  size_t bytes = 0;
  size_t elems = 0;
};

struct NpuModelInfo {
  int in_w = 0, in_h = 0, in_c = 0;     // input is always uint8 NHWC
  size_t input_bytes = 0;
  std::vector<NpuTensor> outputs;
  std::string api_version, drv_version;
  std::string warning;                  // e.g. the core mask could not be set
};

/// Where the pieces object detection needs are on this machine (docs/API.md NpuStatus).
struct NpuRuntime {
  std::string worker;        // orion-npu ("" = not found)
  std::string library;       // librknnrt.so ("" = not found)
  bool device = false;       // the kernel has an NPU (or the library is the test runtime)
  bool mock = false;         // library is the test runtime
  int cores = 3;
  std::string reason;        // why object detection cannot run ("" = it can)
  bool available() const { return reason.empty(); }
};

/// Look for the worker, the runtime library and the NPU device.
///   worker:  $ORION_NPU_WORKER, then next to oriond, /opt/orion/bin
///   library: $ORION_RKNN_LIB, then <oriond dir>/../lib, /opt/orion/lib, /usr/lib, /usr/local/lib
NpuRuntime discover_runtime();

/// Per-core NPU load in percent from the kernel driver; nullopt when it cannot be read.
std::optional<std::vector<int>> read_npu_load();
/// Parses the driver's "NPU load:  Core0:  5%, Core1:  0%, Core2:  0%," (or "NPU load: 12%").
std::optional<std::vector<int>> parse_npu_load(const std::string& text);

/// Runtime / driver versions reported by the last successful model load (process-wide).
void note_runtime_versions(const std::string& api, const std::string& drv);
void runtime_versions(std::string& api, std::string& drv);

class NpuWorker {
 public:
  NpuWorker() = default;
  ~NpuWorker();
  NpuWorker(const NpuWorker&) = delete;
  NpuWorker& operator=(const NpuWorker&) = delete;

  /// Start the worker process and wait for its hello. The calling thread must stay alive for as
  /// long as the worker is used: the worker asks the kernel to kill it when its parent thread
  /// ends (so a hung runtime never outlives oriond).
  bool start(const NpuRuntime& rt, std::string& err, int timeout_ms = 5000);
  /// Load a model. `core_mask`: bit n = NPU core n, 0 = let the runtime choose.
  bool load(const std::string& model_path, uint32_t core_mask, NpuModelInfo& info, std::string& err,
            int timeout_ms = 20000);
  /// Where to write the input image (info.input_bytes bytes, uint8 NHWC) before run().
  uint8_t* input() const { return shm_; }
  /// One inference. On return the output tensors of the last load() hold the results. A timeout or
  /// a dead worker ends the process (running() becomes false); an inference the runtime reports as
  /// failed leaves it running.
  bool run(uint32_t& infer_us, std::string& err, int timeout_ms = 3000);
  void stop();
  bool running() const { return pid_ > 0; }
  const std::string& library() const { return library_; }
  /// What the worker and the runtime wrote to stderr since the last call (at most a few lines).
  std::string take_log();

 private:
  bool transact(const void* req, void* reply, int timeout_ms, std::string& err);
  bool recv_reply(void* reply, int timeout_ms, std::string& err);
  void drain_stderr();
  void kill_worker();

  pid_t pid_ = -1;
  int sock_ = -1, err_fd_ = -1, shm_fd_ = -1;
  uint8_t* shm_ = nullptr;
  uint32_t seq_ = 0;
  size_t input_bytes_ = 0;
  std::string library_;
  std::string log_;
};

}  // namespace orion::objdet
